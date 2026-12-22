"""隔离空场的命令与反馈。Gazebo 位姿只读，不参与轮式里程计。"""

from collections import deque
import math
import os
import signal
import socket
import time

from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from geometry_msgs.msg import TwistStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as Transport
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from .manager import ARM_ACTION, GRIP_ACTION, JOINTS, WHEELS, verify, wait


# 共享 Task 05 停车判据。单位依次为仿真秒、仿真秒、rad/s、m/s 和 rad/s。
STOP_WINDOW, MAX_SAMPLE_GAP = 0.5, 0.16
WHEEL_STOP, LINEAR_STOP, ANGULAR_STOP = 0.1, 0.02, 0.05


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def pose_row(t, p):
    return (t, p.position.x, p.position.y, yaw(p.orientation))


def delta(rows):
    """将平面位移旋回起始朝向，逐帧展开跨越 ±π 的偏航。"""
    _, x, y, a = rows[0]
    dx, dy = rows[-1][1] - x, rows[-1][2] - y
    angle = sum(math.remainder(q[3] - p[3], math.tau) for p, q in zip(rows, rows[1:]))
    return (dx*math.cos(a) + dy*math.sin(a), dy*math.cos(a) - dx*math.sin(a), angle)


class Motion(Node):
    def __init__(self, name: str = 'control_demo') -> None:
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.world = deque(maxlen=2000)
        self.odom = deque(maxlen=1000)
        self.wheels = deque(maxlen=2000)
        self.limited = deque(maxlen=2000)
        self.q = {}
        self.opening = None
        self.fault = ''
        self.interrupted = False
        self.pub = None
        self.gz = None
        self.goal = None
        self.lock = socket.socket(socket.AF_UNIX)
        self.arm = ActionClient(self, FollowJointTrajectory, ARM_ACTION)
        self.grip = ActionClient(self, ParallelGripperCommand, GRIP_ACTION)
        self.create_subscription(JointState, '/joint_states', self.feedback, 10)
        self.create_subscription(Odometry, '/odom', lambda m: self.odom.append(
            pose_row(stamp(m), m.pose.pose)), 10)
        self.create_subscription(TwistStamped, '/base_controller/cmd_vel_out',
                                 lambda m: self.limited.append(
                                     (stamp(m), m.twist.linear.x, m.twist.angular.z)), 10)

    def handle_exit_signals(self) -> None:
        # 不在信号处理器中抛异常。打断 rclpy 的消息转换会导致 pybind11 报错。
        # 由主线程在下次发令或检查反馈时响应，保留上下文以便清零和取消目标。
        def interrupt(signum, frame):
            self.interrupted = True

        signal.signal(signal.SIGINT, interrupt)
        signal.signal(signal.SIGTERM, interrupt)

    def connect(self) -> None:
        """仅允许匹配本地隔离分区的 EmbodiedBotSim；键盘和演示互斥。"""
        domain = int(os.getenv('ROS_DOMAIN_ID', '0'))
        if (not domain or not os.getenv('GZ_PARTITION') or
                os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
            raise RuntimeError('请按 docs/control.md 设置独立 ROS_DOMAIN_ID、LOCALHOST 和 GZ_PARTITION')
        try:
            self.lock.bind(f'\0embodied_control_{domain}')
        except OSError as exc:
            raise RuntimeError('键盘或演示客户端已在运行') from exc
        verify(self)
        self.gz = Transport()
        if not self.gz.subscribe(Pose_V, '/world/empty_world/pose/info', self.poses):
            raise RuntimeError('无法订阅空场真值')
        wait(self, lambda: self.world and self.q and self.odom and self.fresh()
             and self.arm.server_is_ready() and self.grip.server_is_ready(),
             '仅允许 empty_world，检查隔离域、时钟和 Action')
        self.check()
        owners = {i.node_name for i in self.get_subscriptions_info_by_topic('/cmd_vel')}
        if owners != {'base_controller'} or self.count_publishers('/cmd_vel'):
            raise RuntimeError(f'/cmd_vel 存在其他发布者或未知订阅者 {owners}')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 1)
        wait(self, lambda: self.pub.get_subscription_count() == 1, '底盘订阅')
        wait(self, self.fresh, "订阅建立后的当前状态")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def feedback(self, msg: JointState) -> None:
        if (set(msg.name) != set(JOINTS) or len(msg.position) != len(JOINTS)
                or len(msg.velocity) != len(JOINTS)
                or not all(map(math.isfinite, [*msg.position, *msg.velocity]))):
            self.fault = '关节缺失或非有限值'
            return
        self.q = dict(zip(msg.name, msg.position))
        rates = dict(zip(msg.name, msg.velocity))
        self.wheels.append((stamp(msg), *(rates[j] for j in WHEELS)))
        self.last_feedback = time.monotonic()

    def poses(self, msg: Pose_V) -> None:
        # pose/info 中实体在世界系，手指 Link 在模型系。将两中心的差投影到左指局部 +Y。
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        links = {p.name: p for p in msg.pose}
        if 'embodied_bot' not in links:
            return
        p = links['embodied_bot']
        if any(name.startswith('embodied_bot_') for name in links):
            self.fault = '重复仿真实体'
        row = pose_row(t, p)
        if not all(map(math.isfinite, row)) or not -0.005 < p.position.z < 0.01 or (
                p.orientation.x**2 + p.orientation.y**2 > math.sin(math.radians(5)/2)**2):
            self.fault = f'底盘高度、倾角或位姿异常 {row}'
        if self.world and t < self.world[-1][0]:
            self.fault = '检测到仿真重置，终止旧命令'
        if not self.world or t > self.world[-1][0]:
            self.world.append(row)
        if {'left_finger_link', 'right_finger_link', 'arm_link_6'} <= links.keys():
            left, right = links['left_finger_link'], links['right_finger_link']
            a, b, q = left.position, right.position, left.orientation
            axis = (2*(q.x*q.y - q.w*q.z), 1 - 2*(q.x*q.x + q.z*q.z), 2*(q.y*q.z + q.w*q.x))
            # 合并后的掌心与第六轴在 Y 方向无偏移。两指各宽 12 mm。
            palm = links['arm_link_6'].position

            def project(point):
                diff = (point.x-palm.x, point.y-palm.y, point.z-palm.z)
                return sum(x*y for x, y in zip(axis, diff))

            dl, dr = project(a) - 0.006, -project(b) - 0.006
            self.opening = (t, dl + dr, dl, dr)
            if not all(math.isfinite(x) and -0.0001 <= x <= 0.0401 for x in (dl, dr)):
                self.fault = f'手指 Link 超出行程 {dl}, {dr}'

    def fresh(self) -> bool:
        now = self.now()
        streams = (self.wheels, self.world, self.odom)
        return (all(streams) and now > 0 and time.monotonic() - self.last_feedback < 0.45
                and all(abs(now - seq[-1][0]) <= 0.25
                        for seq in streams))

    def check(self) -> None:
        if self.interrupted:
            self.interrupted = False
            raise KeyboardInterrupt('收到退出信号')
        if self.fault:
            raise RuntimeError(self.fault)
        if not self.world or not self.q or not self.fresh():
            last = [seq[-1][0] if seq else None for seq in (self.wheels, self.world, self.odom)]
            raise RuntimeError(f'仿真已暂停或反馈过期 t={self.now():.3f} '
                               f'last={last}')

    def until(self, done, stage, timeout=6.0):
        def guarded():
            self.check()
            return done()
        wait(self, guarded, stage, timeout)

    def duration(self, seconds: float) -> None:
        end = self.now() + seconds
        self.until(lambda: self.now() >= end, '仿真时间推进', seconds*4 + 2)

    def send(self, v: float = 0.0, w: float = 0.0) -> float:
        if v or w:
            self.check()
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.pub.publish(msg)
        return stamp(msg)

    def stopped(self, after: float) -> bool:
        """每次用约 100 ms 的世界位姿差分检查速度，要求连续静止 0.5 s。"""
        rows = list(self.world)
        end = rows[-1][0]
        if end - after < 0.6 or max(map(abs, self.wheels[-1][1:])) > WHEEL_STOP:
            return False
        i = len(rows) - 1
        while i >= 0 and rows[i][0] > end - STOP_WINDOW:
            j = i - 1
            while j >= 0 and rows[i][0] - rows[j][0] < 0.095:
                j -= 1
            if j < 0:
                return False
            dt = rows[i][0] - rows[j][0]
            x, y, a = delta(rows[j:i+1])
            if (dt > MAX_SAMPLE_GAP or math.hypot(x, y)/dt >= LINEAR_STOP
                    or abs(a)/dt >= ANGULAR_STOP):
                return False
            i = j
        return True

    def stop(self) -> None:
        t = self.send()
        self.until(lambda: self.stopped(t), '实际停车', 6)

    def drive(self, v: float, w: float, seconds: float, *, drop=False) -> tuple[float, float]:
        start = self.now()
        last = start
        while self.now() - start < seconds:
            last = self.send(v, w)
            self.duration(0.05)
        if not drop:
            self.send()
        # 断流测试刻意不发零速。停车的依据同时包含轮轴和地面系运动。
        self.until(lambda: self.stopped(last + (0.5 if drop else 0)), '停车超时')
        return start, last

    def close(self) -> None:
        try:
            if self.pub is not None and rclpy.ok():
                self.send()
                if self.goal is not None:
                    self.goal.cancel_goal_async()
        finally:
            if self.gz is not None:
                self.gz.unsubscribe('/world/empty_world/pose/info')
            self.lock.close()
            self.arm.destroy()
            self.grip.destroy()
            self.destroy_node()
