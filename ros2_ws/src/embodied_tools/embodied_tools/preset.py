"""应用只开放已验证的关节空间路径，所有角度单位为 rad。"""
import math
from typing import Sequence

from ament_index_python.packages import get_package_share_path
from control_msgs.action import FollowJointTrajectory
from embodied_control.client import MAX_SAMPLE_GAP
from embodied_control.demo import READY, STOWED, trajectory
from embodied_control.manager import ARM
import yaml

# 经 stowed 分支进入观察位，再沿固定关节线段伸向桌面。单位 rad。
OBSERVE = (0., 0., 0., 0., .61, 0.)
PRE_GRASP = (0., .95, -1.63, 0., 1.25, 0.)
PRESETS = {'stowed': STOWED, 'ready': READY, 'observe': OBSERVE, 'pre_grasp': PRE_GRASP}
ZERO = (0.,) * len(ARM)
SEGMENTS = ((ZERO, STOWED), (STOWED, READY), (STOWED, OBSERVE), (OBSERVE, PRE_GRASP))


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


def route(q: Sequence[float], name: str, lab: bool = False) -> list[tuple]:
    """取消时允许从线段中间退回端点，不直接跨过未经验证的拐角。"""
    if (len(q) != len(ARM) or not all(map(math.isfinite, q)) or name not in PRESETS
            or (lab and name == 'ready')):
        raise ValueError('无效起点或该场景不支持目标')
    target = PRESETS[name]
    for start, end in SEGMENTS:
        if lab and end == READY:
            continue
        if not near_segment(q, start, end):
            continue
        if target in (start, end):
            return [target]
        if end == PRE_GRASP:
            return [OBSERVE, STOWED] + ([READY] if target == READY else [])
        if target == PRE_GRASP:
            return ([STOWED] if end != OBSERVE else []) + [OBSERVE, PRE_GRASP]
        return [STOWED, target]
    raise ValueError('起点超出已验证关节路径')


def supported(q: Sequence[float], lab: bool = False) -> bool:
    try:
        route(q, 'stowed', lab)
        return True
    except ValueError:
        return False


def plan(q: Sequence[float], name: str, lab: bool = False) -> tuple[FollowJointTrajectory.Goal, float]:
    return trajectory(tuple(q), route(q, name, lab))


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
