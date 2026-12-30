"""从 JTC 实际接收的带导数轨迹还原样条。在独立的 FCL 场景上批量检查整机。"""
from embodied_control.manager import ARM, JOINTS
from moveit_msgs.msg import PlanningScene
import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from scipy.interpolate import BPoly, CubicHermiteSpline

from .planned_path import CONFIG
from .system_health_monitor import seconds

STEP_S = .01


class Copy:
    def __init__(self, xml: str):
        from embodied_scene import Snapshot
        self.core = Snapshot(xml, (CONFIG / 'embodied_bot.srdf').read_text())

    def apply(self, scene: PlanningScene):
        self.core.apply(serialize_message(scene))

    def read(self) -> PlanningScene:
        return deserialize_message(self.core.read(), PlanningScene)

    def check(self, q: dict, angles, times, distance=True) -> dict:
        rows = np.tile([q[k] for k in JOINTS], (len(angles), 1)).astype(float)
        rows[:, [JOINTS.index(k) for k in ARM]] = angles
        result = self.core.check(JOINTS, rows.tolist(), distance)
        if 'index' in result:
            i = result['index']
            result.update(time_s=float(times[i]), q=list(angles[i]))
        if 'gap_index' in result:
            result['gap_time_s'] = float(times[result['gap_index']])
        return result

    def path(self, msg, q: dict, velocity, step=STEP_S, distance=True) -> dict:
        t, angles = spline(msg, q, velocity, step)
        result = self.check(q, angles, t, distance)
        result.update(count=len(t), step_s=step,
                      max_step_rad=float(np.max(abs(np.diff(angles, axis=0)))))
        return result


def spline(msg, q, velocity, step=STEP_S):
    # 当前状态只有位置和速度，接单至首点按三次 Hermite 估计。后续点提供两阶导数，
    # 每段五次插值。逐段保留端点，并覆盖最后 250 ms 保持段。
    times = [seconds(pt.time_from_start) for pt in msg.points]
    points = [[pt.positions, pt.velocities, pt.accelerations] for pt in msg.points]
    first = [q[k] for k in ARM]
    initial = CubicHermiteSpline([0., times[0]], [first, points[0][0]], [velocity, points[0][1]])
    curve = BPoly.from_derivatives(times, points)
    a = np.linspace(0., times[0], int(np.ceil(times[0]/step))+1)[:-1]
    b = np.concatenate([np.linspace(left, right, int(np.ceil((right-left)/step))+1)[:-1]
                        for left, right in zip(times, times[1:])] + [[times[-1]]])
    c = np.linspace(times[-1], times[-1]+.25, int(np.ceil(.25/step))+1)[1:]
    angles = np.vstack([initial(a), curve(b), np.tile(points[-1][0], (len(c), 1))])
    if not np.isfinite(angles).all() or np.max(abs(np.diff(angles, axis=0))) > .01:
        raise ValueError('SPLINE_RESOLUTION')
    return np.r_[a, b, c], angles


def warmup(xml: str) -> None:
    Copy(xml)


def review(xml, scene, path, q, velocity, step):
    """在工作进程中检查，避免长轨迹使主循环丢失停车窗口。"""
    from .kinematics import Model
    from .planned_path import Geometry, MIN_HEIGHT
    copy = Copy(xml)
    copy.apply(scene)
    geometry = Geometry(Model(xml))
    height = min(geometry.height({**q, **dict(zip(ARM, sample))}) for sample in path.samples)
    if height < MIN_HEIGHT:
        raise ValueError('GROUND_CLEARANCE')
    result = copy.path(path.message, q, velocity, step)
    if step == STEP_S and 'index' not in result:
        dense = copy.path(path.message, q, velocity, step/2, distance=False)
        if 'index' in dense:
            return height, dense
        result['double_check_count'] = dense['count']
    return height, result
