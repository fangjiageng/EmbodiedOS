"""从同一份 URDF 读取串联链。矩阵 T_A_B 左乘 B 系中的齐次点，结果在 A 系。"""
from collections.abc import Mapping
import math
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from embodied_control.manager import ARM, FINGERS

BASE, FLANGE, TCP = 'arm_base_link', 'tool0', 'grasp_frame'
MAX_AGE = 0.25  # 仿真秒，必须是一条含全部关节的完整观测
LIMIT_EPS = 1.e-5  # 位置伺服端点处的数值容差，rad 或 m


def matrix(xyz, rotation: Rotation) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = rotation.as_matrix()
    result[:3, 3] = xyz
    return result


def grasp_offset(yaw: float, pad_offset: float) -> np.ndarray:
    """物体中心到俯抓 TCP 的设计变换 T_O_G，角度 rad，沿物体上方向偏移 m。"""
    return matrix([0., 0., pad_offset], Rotation.from_euler('ZY', [yaw, math.pi / 2]))


def origin(element: ET.Element) -> np.ndarray:
    tag = element.find('origin')
    if tag is None:
        return np.eye(4)
    xyz, rpy = (np.array(tag.get(k, '0 0 0').split(), float) for k in ('xyz', 'rpy'))
    return matrix(xyz, Rotation.from_euler('xyz', rpy))


def quaternion(pose: np.ndarray) -> np.ndarray:
    return Rotation.from_matrix(pose[:3, :3]).as_quat()


def angle_error(a: np.ndarray, b: np.ndarray) -> float:
    """单位四元数的最短角差，q 和 -q 等价。"""
    dot = abs(a @ b) / (np.linalg.norm(a) * np.linalg.norm(b))
    if not np.isfinite(dot):
        raise ValueError('四元数不可用')
    return 2 * math.acos(min(1., dot))


def errors(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    return float(np.linalg.norm(a[:3, 3] - b[:3, 3])), angle_error(quaternion(a), quaternion(b))


def sample(names, positions, stamp: float, now: float) -> dict[str, float]:
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('重复关节或数组长度错误')
    if not (0 < stamp and -.05 <= now - stamp <= MAX_AGE):
        raise ValueError('采样时间无效或已过期')
    q = dict(zip(names, positions))
    if not all(map(math.isfinite, positions)) or not set(ARM + FINGERS) <= q.keys():
        raise ValueError('关节缺失或非有限')
    return q


class Model:
    def __init__(self, xml: str):
        self.root = ET.fromstring(xml)
        self.joints = {}
        for j in self.root.findall('joint'):
            child = j.find('child').get('link')
            name, kind = j.get('name'), j.get('type')
            if kind not in ('fixed', 'continuous', 'revolute', 'prismatic') or child in self.joints:
                raise ValueError(f'不支持的关节或重复子帧 {name} {kind}')
            limits = None
            axis = None
            if kind != 'fixed':
                axis = np.array(j.find('axis').get('xyz').split(), float)
                if not np.isclose(np.linalg.norm(axis), 1.):
                    raise ValueError(f'关节轴未归一化 {name}')
            if kind in ('revolute', 'prismatic'):
                limits = tuple(float(j.find('limit').get(k)) for k in ('lower', 'upper'))
            self.joints[child] = j.find('parent').get('link'), name, kind, origin(j), axis, limits

    def pose(self, q: Mapping[str, float], target: str = TCP, reference: str = BASE) -> np.ndarray:
        """从末端逐级左乘。固定关节也参与，局部运动发生在 origin 之后。"""
        result = np.eye(4)
        seen = set()
        while target != reference:
            if target not in self.joints or target in seen:
                raise ValueError(f'无法从 {reference} 连到 {target}')
            seen.add(target)
            target, name, kind, mount, axis, limits = self.joints[target]
            if kind != 'fixed':
                value = q.get(name, math.nan)
                if not math.isfinite(value) or (
                        limits and not limits[0] - LIMIT_EPS <= value <= limits[1] + LIMIT_EPS):
                    raise ValueError(f'{name} 缺失、非有限或越界 {value}')
                if kind == 'prismatic':
                    result[:3, 3] += axis * value
                else:
                    result[:3] = Rotation.from_rotvec(axis * value).as_matrix() @ result[:3]
            result = mount @ result
        return result

    def pads(self, q: Mapping[str, float], reference: str = BASE) -> np.ndarray:
        """使用两指实测位置，右指不从左指推算。内表面取碰撞盒沿开合轴的内侧。"""
        points = []
        for side, sign in [('left', 1), ('right', -1)]:
            link = side + '_finger_link'
            box = self.root.find(f"link[@name='{link}']/collision")
            width = float(box.find('geometry/box').get('size').split()[1])
            local = origin(box) @ [0., -sign * width / 2, 0., 1.]
            points.append((self.pose(q, link, reference) @ local)[:3])
        return np.array(points)

    def read(self, q: Mapping[str, float], reference: str = BASE) -> tuple[np.ndarray, float, float]:
        tcp = self.pose(q, TCP, reference)
        left, right = self.pads(q, reference)
        width = float((left - right) @ tcp[:3, 1])
        shift = float(np.linalg.norm((left + right) / 2 - tcp[:3, 3]))
        return tcp, width, shift
