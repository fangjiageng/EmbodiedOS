"""固定俯抓姿态的几何与分段轨迹。全部输入为 m、rad、s，P 为 base_footprint。"""
from dataclasses import dataclass
from itertools import product
import math

from embodied_control.manager import ARM, FINGERS, JOINTS
import numpy as np
from rclpy.duration import Duration
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

from .kinematics import BASE, TCP, Model, errors, grasp_offset, matrix
from .payload import LINK, Payload
from .planned_path import Geometry, Path
from .scene_geometry import FRAME, index, shapes
from .scene_path import Copy, STEP_S, review, spline

STAGES = ('PRE_GRASP', 'APPROACH', 'CLOSE', 'TEST_LIFT', 'TRANSFER',
          'LOWER', 'RELEASE', 'RETREAT', 'VERIFY')
# 规划副本与支撑面留 0.5 mm，避免 FCL 将恰好相切判为穿透。物理模型不变。
SUPPORT_GAP = .0005


def shifted(t: np.ndarray, z: float) -> np.ndarray:
    out = t.copy()
    out[2, 3] += z
    return out


@dataclass
class Recipe:
    frame_id: str
    surface: float
    cube_size: float
    start: list | None
    tray: list
    interior: list
    floor_thickness: float
    rim_height: float
    goal: list
    yaw: float
    pad_offset: float
    open: float
    close: float
    pre: float
    lift: float
    carry: float
    release_gap: float
    hold: float
    contact_window: float
    max_gap: float
    staging: float = 0.
    transfer_speed: float = .085

    def __post_init__(self):
        a = self.cube_size/2
        self.source = None if self.start is None else matrix(self.start, Rotation.identity())
        self.destination = matrix(self.goal, Rotation.identity())
        self.bin = matrix(self.tray, Rotation.identity())
        self.oc = grasp_offset(self.yaw, self.pad_offset)
        limit = .002 if self.staging else 1.e-7
        if (self.frame_id != FRAME or not 0 <= self.staging <= .025
                or not .035 <= self.transfer_speed <= .085
                or (self.start is not None and abs(self.start[2]-self.surface-a) > limit)
                or abs(self.goal[2]-self.tray[2]-self.floor_thickness-a) > 1.e-7
                or not self.cube_size+.004 <= self.open <= .08
                or not self.cube_size-.0008 <= self.close < self.cube_size
                or self.pad_offset+a-.0375 < .004
                or self.carry < self.rim_height+.015 or not .03 < self.lift < self.carry
                or not .001 <= self.release_gap <= .005):
            raise ValueError('BAD_PICK_GEOMETRY')
        offset = abs(np.subtract(self.goal, self.tray)[:2])
        # 夹爪张开时的两个指尖外缘投影到托盘局部 XY。托盘姿态由静态场景核验。
        extents = abs(self.oc[:2, 1:3]) @ [self.open/2+.012, .013]
        if any(offset+np.maximum(a, extents)+.003 >= np.array(self.interior)/2):
            raise ValueError('TRAY_CLEARANCE')

    @classmethod
    def load(cls, path) -> "Recipe":
        recipe = cls(**yaml.safe_load(path.read_text()))
        if recipe.start is None or abs(recipe.start[2]-recipe.surface-recipe.cube_size/2) > 1.e-7:
            raise ValueError('BAD_PICK_GEOMETRY')
        return recipe

    def verify_static(self, objects: dict, *, cube: bool = True) -> None:
        top = shapes(objects['workbench'])[0]
        tray = shapes(objects['tray'])
        if (abs(top[2][2, 3]+top[1][2]/2-self.surface) > .0001 or len(tray) != 5
                or (cube and shapes(objects['cube'])[0][1] != [self.cube_size]*3)):
            raise ValueError('LAYOUT_MISMATCH')
        x, y = self.interior
        t = self.floor_thickness
        h = self.rim_height-t
        expected = [([x+.02, y+.02, t], [0, 0, t/2])]
        for sign in (1, -1):
            expected += [([.01, y+.02, h], [sign*(x+.01)/2, 0, t+h/2]),
                         ([x, .01, h], [0, sign*(y+.01)/2, t+h/2])]
        for dims, center in expected:
            target = self.bin @ matrix(center, Rotation.identity())
            if not any(np.allclose(size, dims) and np.max(abs(pose-target)) < .0001
                       for _, size, pose in tray):
                raise ValueError('TRAY_MISMATCH')

    def targets(self, hold=None) -> dict:
        # hold 是闭合时 TCP 到物体的估计，来源仅为机器人 FK 与已知方块初值。
        if self.source is None:
            raise ValueError('MISSING_OBSERVATION')
        pick = self.source @ self.oc
        place = self.destination @ (self.oc if hold is None else np.linalg.inv(hold))
        return dict(entry=shifted(pick, self.pre+self.staging),
                    pre=shifted(pick, self.pre), pick=pick, lift=shifted(pick, self.lift),
                    up=shifted(pick, self.carry), across=shifted(place, self.carry-self.floor_thickness),
                    place=shifted(place, self.release_gap), away=shifted(place, self.pre))


def corners(size: float) -> np.ndarray:
    return np.array(list(product((-size/2, size/2), repeat=3)))


def down(model: Model, point: np.ndarray, yaw: float) -> np.ndarray:
    """从 URDF 取肩高、上臂和肘至腕长。只选肘上分支，腕横滚抵消基座偏航。"""
    mount = model.pose({}, BASE, FRAME)
    wrist = model.pose(dict.fromkeys(ARM, 0.), TCP, 'arm_link_5')[0, 3]
    a = model.joints['arm_link_3'][3][2, 3]
    b = sum(model.joints['arm_link_'+str(i)][3][0, 3] for i in (4, 5))
    x, y, h = (np.linalg.inv(mount) @ np.r_[point, 1.])[:3]
    h += wrist-model.pose(dict.fromkeys(ARM, 0.), 'arm_link_2')[2, 3]
    r, base = math.hypot(x, y), math.atan2(y, x)
    d = math.hypot(r, h)
    if not abs(a-b) < d < a+b:
        raise ValueError('UNREACHABLE')
    elbow = math.acos((b*b+d*d-a*a)/(2*b*d))-math.atan2(h, r)
    shoulder = math.atan2(r-b*math.cos(elbow), h+b*math.sin(elbow))
    return np.array([base, shoulder, elbow-shoulder, 0., math.pi/2-elbow, base-yaw])


def tcp(model: Model, q: dict) -> np.ndarray:
    return model.pose(q, TCP, FRAME)


def motion(geometry: Geometry, q: dict, name: str, target, yaw: float,
           velocity=None, transfer_speed=.085) -> tuple:
    model = geometry.model
    initial = np.array([q[k] for k in ARM])
    final = np.zeros(6) if name == 'home' else down(model, target[:3, 3], yaw)
    geometry.check(final)
    if name in ('entry', 'pre', 'home'):
        raw = JointTrajectory(joint_names=list(ARM), points=[
            JointTrajectoryPoint(positions=v.tolist()) for v in (initial, final)])
        path = geometry.retime(raw, q, final)
        return path, model.pose(dict(zip(ARM, final))), {}
    # 在直线上以五次时间律取样，首末速度和加速度归零。再次按实际 JTC 样条复算。
    p0 = tcp(model, q)[:3, 3]
    delta = target[:3, 3]-p0
    speed = .032 if name in ('lift', 'place', 'pick') else .085
    if name == 'across':
        speed = transfer_speed
    duration = max(1.4, 1.875*np.linalg.norm(delta)/speed,
                   max(2.1*abs(final-initial)/geometry.speed),
                   math.sqrt(max(8*abs(final-initial)/geometry.acc)))
    t = np.linspace(0., duration, math.ceil(duration/.04)+1)
    u = t/duration
    xyz = p0+np.outer(10*u**3-15*u**4+6*u**5, delta)
    rows = np.array([down(model, x, yaw) for x in xyz])
    # 消除静止跟踪残差，首点严格等于实测。全段保留 FK 直线度与姿态约束。
    rows += np.outer(1-10*u**3+15*u**4-6*u**5, initial-rows[0])
    if np.max(abs(np.diff(rows, axis=0))) > .04:
        raise ValueError('JOINT_JUMP')
    curve = CubicSpline(t, rows, bc_type='clamped')
    v, acc = curve(t, 1), curve(t, 2)
    v[[0, -1]] = acc[[0, -1]] = 0.
    msg = JointTrajectory(joint_names=list(ARM), points=[
        JointTrajectoryPoint(positions=x.tolist(), velocities=vel.tolist(),
                             accelerations=a.tolist(),
                             time_from_start=Duration(seconds=float(s+.25)).to_msg())
        for x, vel, a, s in zip(rows, v, acc, t)])
    geometry.validate(msg)
    ts, dense = spline(msg, q, [0.]*6 if velocity is None else velocity, STEP_S/2)
    f = np.clip((ts-.25)/duration, 0., 1.)
    goals = p0+np.outer(10*f**3-15*f**4+6*f**5, delta)
    residual = []
    for row, goal in zip(dense, goals, strict=True):
        geometry.check(row)
        desired = target.copy()
        desired[:3, 3] = goal
        residual.append(errors(tcp(model, dict(zip(ARM, row))), desired))
    mm, rad = np.max(residual, axis=0)*[1000., 1.]
    if mm > .5 or rad > .002 or max(abs(dense[-1]-final)) > 1.e-6:
        raise ValueError(f'INCOMPLETE_LINE {mm} {rad}')
    return (Path(msg, rows.tolist(), duration+.25, math.inf),
            np.linalg.inv(model.pose({}, BASE, FRAME)) @ target,
            dict(fraction=1., deviation_mm=float(mm), angle_rad=float(rad)))


def sweep(copy: Copy, q: dict, width: float) -> None:
    start = [q[k] for k in JOINTS]
    end = [width/2 if k in FINGERS else q[k] for k in JOINTS]
    rows = np.linspace(start, end, 81)
    result = copy.core.check(JOINTS, rows.tolist(), False)
    if 'index' in result:
        raise ValueError('FINGER_SWEEP '+str(result))


def segment(xml, scene, q, name, targets, yaw, velocity, transfer_speed=.085):
    geometry = Geometry(Model(xml))
    # 侧桌视觉模式先到更高的无挡视位置，再竖直进入原预抓点。
    key = 'pre' if name == 'align' else name
    path, goal, report = motion(geometry, q, name, targets.get(key), yaw, velocity, transfer_speed)
    height, checked = review(xml, scene, path, q, velocity, STEP_S)
    if 'index' in checked:
        raise ValueError(f'{name} PATH_COLLISION {checked}')
    path.min_height = height
    report.update(segment=name, duration=path.duration, collision=checked)
    return path, goal, report


def preview(xml, scene, q, cfg):
    """整轮只在本地副本内推演。返回检查摘要，绝不缓存成可下发计划。"""
    m = Model(xml)
    copy = Copy(xml)
    copy.apply(scene)
    payload = Payload(copy)
    payload.recover(index(scene.world.collision_objects)['cube'])
    reports = []
    targets = cfg.targets()
    approach = ('entry', 'align') if cfg.staging else ('pre',)
    for name in ('open', *approach, 'pick', 'close', 'lift', 'up', 'across', 'place',
                 'release', 'away', 'home'):
        if name in ('open', 'close', 'release'):
            if name == 'close':
                payload.change('allow')
            width = cfg.close if name == 'close' else cfg.open
            sweep(copy, q, width)
            q.update(dict.fromkeys(FINGERS, width/2))
            pl = m.pose(q, LINK, FRAME)
            if name == 'close':
                payload.change('attach', pl)
            if name == 'release':
                payload.change('release', pl)
            continue
        path, _, report = segment(xml, copy.read(), q, name, targets, cfg.yaw, [0.]*6,
                                   cfg.transfer_speed)
        q.update(zip(ARM, path.message.points[-1].positions))
        reports.append(report)
    return reports
