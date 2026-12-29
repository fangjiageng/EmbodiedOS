"""固定基座六轴规划的纯几何与时间检查。时间均为相对秒，角度 rad。"""
from dataclasses import dataclass
import math

from ament_index_python.packages import get_package_share_path
from embodied_control.manager import ARM, FINGERS, WHEELS
import numpy as np
from rclpy.duration import Duration
from scipy.spatial.transform import Rotation
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

from .kinematics import BASE, FLANGE, TCP, Model, errors, matrix, origin, quaternion
from .system_health_monitor import seconds

CONFIG = get_package_share_path('embodied_moveit_config') / 'config'
VELOCITY_SCALE, ACCELERATION_SCALE = .45, .50
STEP_RAD = .025
START_RAD, GRIP_M, DRIFT_M = .005, .0005, .005
MIN_HEIGHT = .020  # 移动连杆的碰撞盒距地面至少 20 mm，底盘和车轮固定
MAX_DURATION = 15.
MIN_SEGMENT = .25


def ordered(names, values) -> np.ndarray:
    """要求精确集合。重复名字不能靠构造 dict 静默覆盖。"""
    if len(names) != len(ARM) or len(values) != len(ARM) or set(names) != set(ARM):
        raise ValueError('INVALID_JOINTS')
    result = np.array([values[names.index(k)] for k in ARM], float)
    if not np.all(np.isfinite(result)):
        raise ValueError('NONFINITE')
    return result


def goal_matrix(msg, now: float) -> np.ndarray:
    # 只接受固定机械臂基座。零戳表示绑定本次规划快照，不把过期的历史数据当最新值。
    if msg.header.frame_id != BASE:
        raise ValueError('INVALID_FRAME')
    t = seconds(msg.header.stamp)
    if msg.header.stamp.nanosec >= 10**9 or (t and (t <= 0 or not -.05 <= now - t <= .25)):
        raise ValueError('INVALID_STAMP')
    p, o = msg.pose.position, msg.pose.orientation
    xyz, xyzw = [p.x, p.y, p.z], [o.x, o.y, o.z, o.w]
    if not np.all(np.isfinite(xyz + xyzw)) or abs(np.linalg.norm(xyzw) - 1.) > .001:
        raise ValueError('INVALID_POSE')
    return matrix(xyz, Rotation.from_quat(xyzw))


def pose_list(pose) -> list:
    return np.r_[pose[:3, 3], quaternion(pose)].tolist()


def error_pair(goal, actual) -> list[float]:
    distance, angle = errors(goal, actual)
    return [distance * 1000., math.degrees(angle)]


def check_start(planned: dict, actual: dict, first, odom_delta: float) -> None:
    if (not math.isfinite(odom_delta) or odom_delta > DRIFT_M
            or any(not abs(actual[k]-planned[k]) <= GRIP_M for k in FINGERS)):
        raise ValueError('BASE_OR_GRIP_CHANGED')
    # 四轮是连续关节。经过 ±π 时用最短角差，六轴则是有限位的 revolute。
    if any(not abs(math.remainder(actual[k]-planned[k], math.tau)) <= .02 for k in WHEELS):
        raise ValueError('WHEELS_CHANGED')
    for k, value in zip(ARM, first, strict=True):
        if not max(abs(actual[k]-planned[k]), abs(actual[k]-value)) <= START_RAD:
            raise ValueError('START_CHANGED')


@dataclass
class Path:
    message: JointTrajectory
    samples: list
    duration: float
    min_height: float


class Geometry:
    def __init__(self, model: Model):
        self.model = model
        limits = yaml.safe_load((CONFIG / 'joint_limits.yaml').read_text())['joint_limits']
        tags = [model.root.find(f"joint[@name='{k}']/limit") for k in ARM]
        self.low, self.high, speed = (np.array([float(t.get(key)) for t in tags])
                                      for key in ('lower', 'upper', 'velocity'))
        self.speed = speed * VELOCITY_SCALE
        self.acc = np.array([limits[k]['max_acceleration'] for k in ARM]) * ACCELERATION_SCALE
        self.tool = model.pose({}, TCP, FLANGE)
        self.shapes = []
        for link in model.root.findall('link'):
            name = link.get('name')
            if not name.startswith('arm_link_') and name not in (
                    'gripper_link', 'left_finger_link', 'right_finger_link'):
                continue
            for c in link.findall('collision'):
                box = c.find('geometry/box')
                if box is not None:
                    half = np.fromstring(box.get('size'), sep=' ') / 2
                else:
                    cyl = c.find('geometry/cylinder')
                    if cyl is None:
                        raise ValueError('未知碰撞几何 ' + name)
                    half = np.array([float(cyl.get('radius'))]*2 + [float(cyl.get('length'))/2])
                self.shapes.append((name, origin(c), half))

    def check(self, q) -> None:
        if not np.all((self.low <= q) & (q <= self.high)):
            raise ValueError('JOINT_LIMIT')

    def flange(self, tcp) -> np.ndarray:
        # TCP 用法兰轴表示的 77.5 mm 偏移随手腕旋转，只在这里逆变换一次。
        return tcp @ np.linalg.inv(self.tool)

    def height(self, q: dict) -> float:
        minimum = math.inf
        for name, local, half in self.shapes:
            pose = self.model.pose(q, name, 'base_footprint') @ local
            minimum = min(minimum, pose[2, 3] - abs(pose[2, :3]) @ half)
        return float(minimum)

    def retime(self, raw: JointTrajectory, start: dict, target) -> Path:
        """只合并精确共线且同向的插值点，保留每个拐点，随后重新检查整条路径。"""
        knots = []
        for point in raw.points:
            q = ordered(raw.joint_names, point.positions)
            self.check(q)
            if knots and max(abs(q-knots[-1])) < 1.e-12:
                continue
            if len(knots) >= 2:
                a, b = knots[-1]-knots[-2], q-knots[-1]
                if np.linalg.norm(a/np.linalg.norm(a)-b/np.linalg.norm(b)) < 1.e-8:
                    knots.pop()
            knots.append(q)
        if len(knots) < 2 or max(abs(knots[-1]-target)) > 2.e-5:
            raise ValueError('INVALID_PATH')
        initial = np.array([start[k] for k in ARM])
        if max(abs(knots[0]-initial)) > 1.e-6:
            raise ValueError('PLANNER_START_MISMATCH')

        msg = JointTrajectory(joint_names=list(ARM))
        # 第一段为实测起点保持。控制器从接单时的静止状态平滑插到首点。
        elapsed = .25
        samples = []
        for i, end in enumerate(knots):
            if i:
                delta = abs(end-knots[i-1])
                # 端点静止的五次多项式 s=10u³-15u⁴+6u⁵，速度和加速度峰值可解析求得。
                elapsed += max(MIN_SEGMENT, max(1.875*delta/self.speed),
                               math.sqrt(max(10/math.sqrt(3)*delta/self.acc)))
                # 该公式给出五次曲线的连续上界，随后还会验证离散点的时间与导数。
                steps = math.ceil(max(delta)/STEP_RAD)
                samples.extend(np.linspace(knots[i-1], end, steps+1)[1:])
            else:
                samples.append(end)
            msg.points.append(JointTrajectoryPoint(
                positions=end.tolist(), velocities=[0.]*6, accelerations=[0.]*6,
                time_from_start=Duration(seconds=elapsed).to_msg()))
        self.validate(msg)
        if len(samples) > 600:
            raise ValueError('TOO_MANY_SAMPLES')
        # RViz 与控制器接收同一组带导数的点。用同一五次曲线解析采样，
        # 相邻点的 Hermite 五次插值恰好重建原曲线，不在每个采样点刹停。
        dense = JointTrajectory(joint_names=list(ARM), points=msg.points[:1])
        for left, right in zip(msg.points, msg.points[1:]):
            ta, tb = [Duration.from_msg(p.time_from_start).nanoseconds for p in (left, right)]
            dt = (tb-ta)*1.e-9
            delta = np.array(right.positions)-left.positions
            count = math.ceil(dt/.05)
            for i in range(1, count):
                ns = ta+round((tb-ta)*i/count)
                u = (ns-ta)/(tb-ta)
                q = left.positions + delta*(10*u**3-15*u**4+6*u**5)
                v = delta*30*u**2*(1-u)**2/dt
                acc = delta*60*u*(1-u)*(1-2*u)/dt**2
                dense.points.append(JointTrajectoryPoint(
                    positions=q.tolist(), velocities=v.tolist(), accelerations=acc.tolist(),
                    time_from_start=Duration(nanoseconds=ns).to_msg()))
            dense.points.append(right)
        self.validate(dense)
        return Path(dense, samples, seconds(msg.points[-1].time_from_start), math.inf)

    def validate(self, msg: JointTrajectory) -> None:
        if tuple(msg.joint_names) != ARM or len(msg.points) < 2:
            raise ValueError('TRAJECTORY_CONTRACT')
        last = 0.
        previous = last_v = None
        for i, pt in enumerate(msg.points):
            q = ordered(msg.joint_names, pt.positions)
            self.check(q)
            t = seconds(pt.time_from_start)
            if (pt.effort or pt.time_from_start.nanosec >= 10**9 or not last < t <= MAX_DURATION
                    or (not last and t != .25)):
                raise ValueError('INVALID_TIME')
            v = ordered(msg.joint_names, pt.velocities)
            acc = ordered(msg.joint_names, pt.accelerations)
            if np.any(abs(v) > self.speed+1.e-7) or np.any(abs(acc) > self.acc+1.e-7):
                raise ValueError('TRAJECTORY_LIMIT')
            if not i or i == len(msg.points)-1:
                if v.any() or acc.any():
                    raise ValueError('INVALID_BOUNDARY')
            if last and (np.any(abs(q-previous)/(t-last) > self.speed+1.e-7)
                         or np.any(abs(v-last_v)/(t-last) > self.acc+1.e-7)):
                raise ValueError('TRAJECTORY_LIMIT')
            previous, last_v, last = q, v, t
