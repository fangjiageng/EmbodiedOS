"""应用只开放已验证的两段关节空间路径，所有角度单位为 rad。"""
import math
from typing import Sequence

from ament_index_python.packages import get_package_share_path
from control_msgs.action import FollowJointTrajectory
from embodied_control.client import MAX_SAMPLE_GAP
from embodied_control.demo import READY, STOWED, trajectory
from embodied_control.manager import ARM
import yaml

PRESETS = {'stowed': STOWED, 'ready': READY}
ZERO = (0.,) * len(ARM)


def tolerances() -> tuple[tuple[float, ...], float]:
    path = get_package_share_path('embodied_control') / 'config/controllers.yaml'
    arm = yaml.safe_load(path.read_text())['arm_controller']['ros__parameters']
    if tuple(arm['joints']) != ARM or len(set(ARM)) != len(ARM):
        raise ValueError('控制器与轨迹关节顺序不一致')
    limits = arm['constraints']
    return tuple(limits[k]['goal'] for k in ARM), limits['stopped_velocity_tolerance']


GOAL, STOP_SPEED = tolerances()


def near_segment(q: Sequence[float], start: tuple, end: tuple) -> bool:
    # 将当前位形投影到两端点的线段，逐轴限制横向偏离。允许中途取消后返回。
    delta = [y - x for x, y in zip(start, end)]
    u = sum((a - b) * d for a, b, d in zip(q, start, delta)) / sum(d * d for d in delta)
    u = max(0., min(1., u))
    return all(abs(a - b - u * d) <= e for a, b, d, e in zip(q, start, delta, GOAL))


def supported(q: Sequence[float]) -> bool:
    return (len(q) == len(ARM) and all(map(math.isfinite, q))
            and (near_segment(q, ZERO, STOWED) or near_segment(q, STOWED, READY)))


def plan(q: Sequence[float], name: str) -> tuple[FollowJointTrajectory.Goal, float]:
    if name not in PRESETS or not supported(q):
        raise ValueError('未知预设或起点超出已验证范围')
    targets = [PRESETS[name]]
    if name == 'ready' and not near_segment(q, STOWED, READY):
        targets.insert(0, STOWED)
    # 沿用 Task 05 限位、速度和五次插值校验。同姿态也发送保持目标并验证。
    return trajectory(tuple(q), targets)


class Window:
    """连续的新源样本才累计稳定时间。断流、回退和超限立即清空。"""

    def __init__(self, duration: float):
        self.duration = duration
        self.clear()

    def clear(self) -> None:
        self.start = self.last = 0.
        self.ready = False

    def update(self, stamp: float, good: bool) -> bool:
        if not good or stamp <= 0:
            self.clear()
        elif stamp != self.last:
            if not self.last or stamp < self.last or stamp - self.last > MAX_SAMPLE_GAP:
                self.start = stamp
            self.last = stamp
            self.ready = stamp - self.start >= self.duration
        return self.ready
