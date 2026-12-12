"""从安装空间展开模型，独立检查运动树、惯性和采样姿态."""

import subprocess
import xml.etree.ElementTree as ET
from collections import Counter
from itertools import combinations
from math import cos, isfinite, pi, sin

from ament_index_python.packages import get_package_share_path

import numpy as np
from numpy.testing import assert_allclose

import pytest


ARM = [f'arm_joint_{n}' for n in range(1, 7)]
DISPLAY = dict(zip(ARM, [0, 0.38, -0.68, 0, 0.58, 0]))
FRAMES = {'base_footprint', 'tool0', 'grasp_frame', 'imu_link', 'camera_optical_frame'}


@pytest.fixture(scope='module')
def model(tmp_path_factory):
    """展开安装后的唯一模型并建立按名称索引的运动树."""
    path = get_package_share_path('embodied_description') / 'urdf' / 'embodied_bot.urdf.xacro'
    output = tmp_path_factory.mktemp('model') / 'robot.urdf'
    subprocess.run(['xacro', str(path), '-o', str(output)], check=True, timeout=8)
    # 先用 urdfdom 验证真实 URDF，再读取 XML 检查容易被解析器合并的重复名称。
    subprocess.run(['check_urdf', str(output)], check=True, timeout=8)
    root = ET.parse(output).getroot()
    assert root.tag == 'robot' and root.get('name') == 'embodied_bot'
    assert '${' not in output.read_text()
    assert all('xacro' not in element.tag for element in root.iter())
    links = {link.get('name'): link for link in root.findall('link')}
    joints = {joint.get('name'): joint for joint in root.findall('joint')}
    assert len(root.findall('link')) == len(links) == 21
    assert len(root.findall('joint')) == len(joints) == 20
    return links, joints


def vector(text: str) -> np.ndarray:
    """读取有限三维向量."""
    values = np.array([float(v) for v in text.split()])
    assert values.shape == (3,) and np.isfinite(values).all()
    return values


def rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    """计算轴角旋转矩阵."""
    # Rodrigues 公式，axis 是当前关节局部坐标系中的单位向量。
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + sin(angle)*skew + (1-cos(angle))*(skew @ skew)


def origin(element: ET.Element) -> np.ndarray:
    """把可选的 origin 标签转换为齐次矩阵."""
    pose = np.eye(4)
    tag = element.find('origin')
    if tag is not None:
        pose[:3, 3] = vector(tag.get('xyz', '0 0 0'))
        # URDF 固定轴 roll、pitch、yaw 等价于 Rz @ Ry @ Rx。
        for axis, angle in zip(np.eye(3), vector(tag.get('rpy', '0 0 0'))):
            pose[:3, :3] = rotation(axis, angle) @ pose[:3, :3]
    return pose


def frames(joints: dict[str, ET.Element], positions: dict[str, float]) -> dict[str, np.ndarray]:
    """按父子关系计算各 Link 的地面位姿."""
    # 每次只扩展父坐标已知的关节。无法继续说明有环或有孤立组件。
    poses = {'base_footprint': np.eye(4)}
    pending = joints.copy()
    while pending:
        before = len(pending)
        for name, joint in list(pending.items()):
            parent = joint.find('parent').get('link')
            if parent not in poses:
                continue
            motion = np.eye(4)
            value = positions.get(name, 0)
            mimic = joint.find('mimic')
            if mimic is not None:
                value = (positions.get(mimic.get('joint'), 0) * float(mimic.get('multiplier'))
                         + float(mimic.get('offset')))
            if joint.get('type') != 'fixed':
                axis = vector(joint.find('axis').get('xyz'))
                if joint.get('type') == 'prismatic':
                    motion[:3, 3] = axis * value
                else:
                    motion[:3, :3] = rotation(axis, value)
            poses[joint.find('child').get('link')] = poses[parent] @ origin(joint) @ motion
            del pending[name]
        assert len(pending) < before, pending
    return poses


def test_tree_and_joint_limits(model):
    """检查树拓扑、独立关节和限位."""
    links, joints = model
    children = [j.find('child').get('link') for j in joints.values()]
    assert all(links) and all(joints)
    assert Counter(children) == Counter(set(links) - {'base_footprint'})
    assert all(j.find('parent').get('link') in links for j in joints.values())
    assert set(frames(joints, {})) == set(links)
    assert Counter(j.get('type') for j in joints.values()) == {
        'continuous': 2, 'revolute': 6, 'prismatic': 2, 'fixed': 10}
    dependent = [name for name, j in joints.items() if j.find('mimic') is not None]
    assert dependent == ['right_finger_joint']
    mimic = joints[dependent[0]].find('mimic')
    assert mimic.get('joint') == 'left_finger_joint'
    assert float(mimic.get('multiplier')) == 1 and float(mimic.get('offset')) == 0
    independent = {n for n, j in joints.items() if j.get('type') != 'fixed'} - set(dependent)
    assert independent == set(ARM) | {'left_finger_joint', 'left_wheel_joint', 'right_wheel_joint'}
    for name, joint in joints.items():
        origin(joint)
        kind = joint.get('type')
        if kind == 'fixed':
            continue
        assert_allclose(np.linalg.norm(vector(joint.find('axis').get('xyz'))), 1)
        limit = joint.find('limit')
        for key in ['velocity', 'effort']:
            value = float(limit.get(key))
            assert isfinite(value) and value > 0
        if kind in ('prismatic', 'revolute'):
            low, high = (float(limit.get(k)) for k in ('lower', 'upper'))
            assert isfinite(low) and isfinite(high) and low < high
            assert low <= DISPLAY.get(name, 0) <= high


def dimensions(shape: ET.Element) -> np.ndarray:
    """返回基本形状在几何局部系中的完整边长."""
    if shape.tag == 'box':
        return vector(shape.get('size'))
    diameter = 2 * float(shape.get('radius'))
    assert shape.tag in ('cylinder', 'sphere')
    height = diameter if shape.tag == 'sphere' else float(shape.get('length'))
    return np.array([diameter, diameter, height])


def test_mass_geometry_and_principal_inertias(model):
    """核对实体形状、质心与主惯量."""
    links, _ = model
    total = 0
    for name, link in links.items():
        if name in FRAMES:
            assert len(link) == 0
            continue
        visual, collision, inertial = (link.find(k) for k in ('visual', 'collision', 'inertial'))
        for item in [*link.findall('visual'), collision]:
            size = dimensions(item.find('geometry')[0])
            assert np.isfinite(size).all() and (size > 0).all(), name
            origin(item)
        shape = collision.find('geometry')[0]
        assert shape.tag == visual.find('geometry')[0].tag
        assert_allclose(dimensions(shape), dimensions(visual.find('geometry')[0]))
        assert_allclose(origin(inertial), origin(collision))
        assert_allclose(origin(visual), origin(collision))
        mass = float(inertial.find('mass').get('value'))
        assert isfinite(mass) and mass > 0
        total += mass
        xx, yy, zz, xy, xz, yz = (float(inertial.find('inertia').get('i' + key))
                                  for key in ('xx', 'yy', 'zz', 'xy', 'xz', 'yz'))
        tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        assert np.isfinite(tensor).all() and np.array_equal(tensor, tensor.T)
        a, b, c = np.linalg.eigvalsh(tensor)
        assert 0 < a and c <= a + b + 1e-12, name

        # 从实际碰撞尺寸独立计算，不依赖 Xacro 宏。覆盖车体、轮、支撑球和全部臂节。
        x, y, z = dimensions(shape)
        if shape.tag == 'box':
            expected = mass / 12 * (x*x + y*y + z*z - np.square([x, y, z]))
        elif shape.tag == 'cylinder':
            radial = mass * (x*x/16 + z*z/12)
            expected = [radial, radial, mass*x*x/8]
        else:
            expected = [mass*x*x/10] * 3
        assert_allclose(tensor, np.diag(expected), atol=1e-12, err_msg=name)
    assert total == pytest.approx(15.75)


def test_base_and_sensors(model):
    """验证车轮滚动轴、地面接触及光学轴方向."""
    links, joints = model
    poses = frames(joints, {})
    assert_allclose(poses['base_link'][:3, 3], [0, 0, 0.135])
    body = dimensions(links['base_link'].find('collision/geometry')[0])
    assert_allclose(body, [0.45, 0.35, 0.15])
    assert poses['base_link'][2, 3] - body[2]/2 == pytest.approx(0.06)
    for side, sign in [('left', 1), ('right', -1)]:
        wheel = side + '_wheel_link'
        joint = joints[side + '_wheel_joint']
        assert joint.get('type') == 'continuous'
        assert joint.find('parent').get('link') == 'base_link'
        assert joint.find('child').get('link') == wheel
        center = poses[wheel][:3, 3]
        assert_allclose(center, [0.07, sign*0.20, 0.075])
        collision = links[wheel].find('collision')
        size = dimensions(collision.find('geometry')[0])
        assert_allclose(size, [0.15, 0.15, 0.035])
        assert abs(center[1]) - size[2]/2 > body[1]/2
        assert center[2] == pytest.approx(size[0]/2)
        axis = vector(joint.find('axis').get('xyz'))
        assert_allclose(poses[wheel][:3, :3] @ axis, [0, 1, 0])
        assert_allclose(origin(collision)[:3, 2], axis, atol=1e-12)
    radius = float(links['caster_link'].find('collision/geometry/sphere').get('radius'))
    assert_allclose(poses['caster_link'][:3, 3], [-0.17, 0, radius])
    assert radius == pytest.approx(0.03)
    assert_allclose(poses['arm_base_link'][:3, 3], [-0.06, 0, 0.21])
    for name, xyz in [('camera_link', [0.24, 0, 0.161]), ('lidar_link', [0.162, 0, 0.25]),
                      ('imu_link', [0, 0, 0.135])]:
        assert_allclose(poses[name][:3, 3], xyz)
        assert_allclose(poses[name][:3, :3], np.eye(3))
    optical = poses['camera_optical_frame']
    assert_allclose(optical[:3, 3], [0.255, 0, 0.161])
    # 矩阵的列是光学系各正轴在机器人坐标中的方向。
    assert_allclose(optical[:3, :3], [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], atol=1e-12)


def test_arm_chain_and_independent_motion(model):
    """在展示姿态检查末端的六个独立运动方向."""
    _, joints = model
    poses = frames(joints, DISPLAY)
    assert joints['tool0_joint'].find('parent').get('link') == 'arm_link_6'
    assert joints['tool0_joint'].find('child').get('link') == 'tool0'
    assert_allclose(frames(joints, {})['tool0'][:3, 3], [0.25, 0, 0.56])
    parent = 'arm_base_link'
    columns = []
    for i, name in enumerate(ARM):
        joint = joints[name]
        assert joint.get('type') == 'revolute'
        assert joint.find('parent').get('link') == parent
        parent = f'arm_link_{i+1}'
        assert joint.find('child').get('link') == parent
        axis = vector(joint.find('axis').get('xyz'))
        assert_allclose(axis, np.eye(3)[[2, 1, 1, 0, 1, 0][i]])
        keys = ('lower', 'upper', 'velocity', 'effort')
        limits = [float(joint.find('limit').get(k)) for k in keys]
        span = [pi, pi/2, 2.2, pi, pi/2, pi][i]
        assert_allclose(limits, [-span, span, [1.5, 1.2, 1.2, 1.5, 1.5, 2.0][i],
                                 [30, 40, 35, 15, 15, 10][i]])
        changed = frames(joints, {**DISPLAY, name: DISPLAY[name] + 0.1})
        assert not np.allclose(poses['tool0'], changed['tool0'])
        # 只检查展示点的局部独立性，不能据此推断整个工作空间无奇异位形。
        direction = poses[parent][:3, :3] @ axis
        offset = poses['tool0'][:3, 3] - poses[parent][:3, 3]
        columns.append(np.r_[np.cross(direction, offset), direction])
    assert np.linalg.matrix_rank(columns) == 6


@pytest.mark.parametrize('travel', [0, 0.02, 0.04])
def test_gripper(model, travel):
    """从手指几何内边界测量实际净开口."""
    links, joints = model
    pose = frames(joints, {**DISPLAY, 'left_finger_joint': travel})
    edges = []
    for side, sign in [('left', 1), ('right', -1)]:
        joint = joints[side + '_finger_joint']
        assert joint.get('type') == 'prismatic'
        assert_allclose([float(joint.find('limit').get(k)) for k in ('lower', 'upper')], [0, 0.04])
        finger = side + '_finger_link'
        body = links[finger].find('collision')
        center = np.linalg.inv(pose['grasp_frame']) @ pose[finger] @ origin(body)
        width = dimensions(body.find('geometry')[0])[1]
        assert_allclose(center[:3, 3], [0, sign*(travel+width/2), 0], atol=1e-12)
        edges.append(center[1, 3] - sign*width/2)
    assert edges[0] - edges[1] == pytest.approx(2*travel)


@pytest.mark.parametrize('angles', [
    {}, DISPLAY, {**DISPLAY, 'arm_joint_1': 0.45, 'arm_joint_4': 0.3},
])
def test_sampled_clearance(model, angles):
    """检查典型姿态的离地情况和部分非相邻碰撞体."""
    # 用包围盒保守检查几个姿态的远端干涉，不把铰接处的预期接触当成穿透。
    links, joints = model
    travel = 0.026 if angles else 0.0
    pose = frames(joints, {**angles, 'left_finger_joint': travel})
    boxes = {}
    for name, link in links.items():
        if name in FRAMES:
            continue
        collision = link.find('collision')
        transform = pose[name] @ origin(collision)
        extent = abs(transform[:3, :3]) @ dimensions(collision.find('geometry')[0]) / 2
        center = transform[:3, 3]
        boxes[name] = (center - extent, center + extent)
        assert center[2] - extent[2] >= -1e-10
    obstacles = ['base_link', 'lidar_link', 'camera_link', 'arm_base_link']
    moving = [f'arm_link_{i}' for i in range(2, 7)]
    moving.extend(['gripper_link', 'left_finger_link', 'right_finger_link'])
    pairs = [(a, b) for a in obstacles for b in moving]
    pairs += list(combinations(obstacles, 2))
    pairs += [('arm_link_2', b) for b in moving[2:]]
    for a, b in pairs:
        overlap = np.minimum(boxes[a][1], boxes[b][1]) - np.maximum(boxes[a][0], boxes[b][0])
        assert np.min(overlap) <= 1e-10, (a, b, overlap)
