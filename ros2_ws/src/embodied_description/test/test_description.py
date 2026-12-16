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
# 从上方看，车身前方为 +X，左侧为 +Y。顺序为左前、右前、左后、右后。
WHEELS = ('front_left', 'front_right', 'rear_left', 'rear_right')
SAMPLES = {
    'display': DISPLAY,
    'stowed': dict(zip(ARM, [0, -0.70, 0.88, 0, 1.10, 0])),
    'forward': dict(zip(ARM, [0, 1.35, -1.35, 0, 0, 0])),
    'left': dict(zip(ARM, [pi/2, 1.35, -1.35, 0, 0, 0])),
}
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
    assert len(root.findall('link')) == len(links) == 22
    assert len(root.findall('joint')) == len(joints) == 21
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
        'continuous': 4, 'revolute': 6, 'prismatic': 2, 'fixed': 9}
    dependent = [name for name, j in joints.items() if j.find('mimic') is not None]
    assert dependent == ['right_finger_joint']
    mimic = joints[dependent[0]].find('mimic')
    assert mimic.get('joint') == 'left_finger_joint'
    assert float(mimic.get('multiplier')) == 1 and float(mimic.get('offset')) == 0
    independent = {n for n, j in joints.items() if j.get('type') != 'fixed'} - set(dependent)
    wheel_joints = {corner + '_wheel_joint' for corner in WHEELS}
    assert independent == set(ARM) | {'left_finger_joint'} | wheel_joints
    assert {n for n, j in joints.items() if j.get('type') == 'continuous'} == wheel_joints
    for old in ('left_wheel', 'right_wheel', 'caster'):
        assert old + '_link' not in links and old + '_joint' not in joints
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
    assert shape.tag == 'cylinder'
    height = float(shape.get('length'))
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

        # 从实际碰撞尺寸独立计算，不依赖 Xacro 宏。覆盖车体、四轮和全部臂节。
        x, y, z = dimensions(shape)
        if shape.tag == 'box':
            expected = mass / 12 * (x*x + y*y + z*z - np.square([x, y, z]))
        else:
            radial = mass * (x*x/16 + z*z/12)
            expected = [radial, radial, mass*x*x/8]
        assert_allclose(tensor, np.diag(expected), atol=1e-12, err_msg=name)
        if name.endswith('_wheel_link'):
            # 将主惯量变换回轮系，轴向惯量必须落在 Y 分量上。
            rot = origin(inertial)[:3, :3]
            assert shape.tag == 'cylinder'
            assert_allclose(rot @ tensor @ rot.T, np.diag([expected[0], expected[2], expected[1]]),
                            atol=1e-12, err_msg=name)
            assert mass == pytest.approx(0.5)
    assert float(links['base_link'].find('inertial/mass').get('value')) == pytest.approx(10)
    assert total == pytest.approx(16.63)


def test_four_wheel_geometry(model):
    """按实测轮心检查轴距、轮距、轮胎间隙与共同接地面."""
    links, joints = model
    pose = frames(joints, {})
    body = links['base_link'].find('collision')
    center = (pose['base_link'] @ origin(body))[:3, 3]
    size = dimensions(body.find('geometry')[0])
    assert_allclose(center, [0, 0, 0.095])
    assert_allclose(size, [0.50, 0.36, 0.12])
    assert center[2] - size[2]/2 == pytest.approx(0.035)
    centers, radii = [], []
    for corner in WHEELS:
        name = corner + '_wheel_link'
        joint = joints[corner + '_wheel_joint']
        assert joint.find('parent').get('link') == 'base_link'
        assert joint.find('child').get('link') == name
        wheel = links[name].find('collision')
        assert wheel.find('geometry/cylinder') is not None
        assert_allclose(origin(wheel)[:3, 3], 0)
        diameter, _, width = dimensions(wheel.find('geometry')[0])
        assert_allclose([diameter, width], [0.15, 0.045])
        xyz = pose[name][:3, 3]
        centers.append(xyz)
        radii.append(diameter/2)
        assert xyz[2] - diameter/2 == pytest.approx(0)
        assert abs(xyz[1]) - width/2 - size[1]/2 == pytest.approx(0.0075)

    fl, fr, rl, rr = centers
    assert_allclose(fl[:2], -rr[:2])
    assert_allclose(fr[:2], -rl[:2])
    for front, rear in [(fl, rl), (fr, rr)]:
        assert_allclose(front - rear, [0.36, 0, 0])
        assert front[0] - rear[0] > 2 * max(radii)
    for left, right in [(fl, fr), (rl, rr)]:
        assert_allclose(left - right, [0, 0.42, 0])


@pytest.mark.parametrize('corner', WHEELS)
def test_independent_wheel_rotation(model, corner):
    """逐轮正转四分之一圈，检查轴向、接地点速度和其余坐标系."""
    links, joints = model
    name = corner + '_wheel_link'
    joint = corner + '_wheel_joint'
    before = frames(joints, DISPLAY)
    after = frames(joints, {**DISPLAY, joint: pi/2})
    axis = before[name][:3, :3] @ vector(joints[joint].find('axis').get('xyz'))
    assert_allclose(axis, [0, 1, 0], atol=1e-12)
    for tag in ('visual', 'collision', 'inertial'):
        for pose in (before, after):
            assert_allclose((pose[name] @ origin(links[name].find(tag)))[:3, 2], axis, atol=1e-12)
    # +Y 角速度叉乘向下的半径，轮底相对轴心朝 -X，故无滑动时车体向 +X。
    radius = float(links[name].find('collision/geometry/cylinder').get('radius'))
    assert_allclose(np.cross(axis, [0, 0, -radius]), [-radius, 0, 0], atol=1e-12)
    assert_allclose(after[name][:3, 3], before[name][:3, 3])
    assert_allclose(after[name][:3, 2], [1, 0, 0], atol=1e-12)
    for other in links.keys() - {name}:
        assert_allclose(after[other], before[other], err_msg=other)


def test_mounts_and_sensors(model):
    """检查甲板、前壁安装面以及相机视轴与车轮的相对关系."""
    links, joints = model
    poses = frames(joints, {})
    assert_allclose(poses['arm_base_link'][:3, 3], [-0.06, 0, 0.155])
    for name, xyz in [('camera_link', [0.265, 0, 0.121]), ('lidar_link', [0.162, 0, 0.195]),
                      ('imu_link', [0, 0, 0.095])]:
        assert_allclose(poses[name][:3, 3], xyz)
        assert_allclose(poses[name][:3, :3], np.eye(3))
    body = dimensions(links['base_link'].find('collision/geometry')[0])
    deck = poses['base_link'][2, 3] + body[2]/2
    for name in ('arm_base_link', 'lidar_link'):
        part = links[name].find('collision')
        center = (poses[name] @ origin(part))[:3, 3]
        size = dimensions(part.find('geometry')[0])
        assert center[2] - size[2]/2 == pytest.approx(deck)
        assert (abs(center[:2]) + size[:2]/2 <= body[:2]/2).all()
    camera = dimensions(links['camera_link'].find('collision/geometry')[0])
    assert poses['camera_link'][0, 3] - camera[0]/2 == pytest.approx(body[0]/2)
    optical = poses['camera_optical_frame']
    assert_allclose(optical[:3, 3], [0.280, 0, 0.121])
    for corner in WHEELS:
        wheel = corner + '_wheel_link'
        radius = float(links[wheel].find('collision/geometry/cylinder').get('radius'))
        assert poses[wheel][0, 3] + radius < optical[0, 3]
    # 矩阵的列是光学系各正轴在机器人坐标中的方向。
    assert_allclose(optical[:3, :3], [[0, 0, 1], [-1, 0, 0], [0, -1, 0]], atol=1e-12)


def test_arm_chain_and_independent_motion(model):
    """在展示姿态检查末端的六个独立运动方向."""
    _, joints = model
    poses = frames(joints, DISPLAY)
    assert joints['tool0_joint'].find('parent').get('link') == 'arm_link_6'
    assert joints['tool0_joint'].find('child').get('link') == 'tool0'
    assert_allclose(frames(joints, {})['tool0'][:3, 3], [0.25, 0, 0.505])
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
    {}, *SAMPLES.values(), {**DISPLAY, 'arm_joint_1': 0.45, 'arm_joint_4': 0.3},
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
        # 半边向量随实体旋转。保留方向，避免把折叠的斜杆当成充满整块空间的箱体。
        edges = transform[:3, :3] * dimensions(collision.find('geometry')[0]) / 2
        center = transform[:3, 3]
        boxes[name] = (center, edges, transform[:3, :3])
        assert center[2] - abs(edges[2]).sum() >= -1e-10
    obstacles = ['base_link', 'lidar_link', 'camera_link', 'arm_base_link']
    obstacles.extend(corner + '_wheel_link' for corner in WHEELS)
    moving = [f'arm_link_{i}' for i in range(2, 7)]
    moving.extend(['gripper_link', 'left_finger_link', 'right_finger_link'])
    pairs = [(a, b) for a in obstacles for b in moving]
    pairs += list(combinations(obstacles, 2))
    pairs += [('arm_link_2', b) for b in moving[2:]]
    for a, b in pairs:
        ca, ea, ra = boxes[a]
        cb, eb, rb = boxes[b]
        # 保留原先的世界轴，再加两物体的局部轴。任一投影区间分离即可排除穿透。
        axes = np.vstack((np.eye(3), ra.T, rb.T))
        gap = abs(axes @ (ca-cb)) - abs(axes @ ea).sum(axis=1) - abs(axes @ eb).sum(axis=1)
        assert gap.max() >= -1e-10, (a, b, gap)


@pytest.mark.parametrize('sample', SAMPLES)
def test_static_support(model, sample):
    """在底盘系计算整机质心，检查水平地面空载的准静态支撑余量."""
    links, joints = model
    positions = {**SAMPLES[sample], 'left_finger_joint': 0.026}
    for name, value in positions.items():
        limit = joints[name].find('limit')
        assert float(limit.get('lower')) <= value <= float(limit.get('upper'))
    poses = frames(joints, positions)
    base_from_ground = np.linalg.inv(poses['base_link'])
    masses, centers = [], []
    for name, link in links.items():
        if name in FRAMES:
            continue
        inertial = link.find('inertial')
        masses.append(float(inertial.find('mass').get('value')))
        # inertial 原点给出各自的局部质心，先统一到 base_link 再按质量加权。
        centers.append((base_from_ground @ poses[name] @ origin(inertial))[:3, 3])
    com_base = np.average(centers, weights=masses, axis=0)
    com = (poses['base_link'] @ np.r_[com_base, 1])[:3]

    # 四个接地点位于轮心正下方，矩形布局已由几何测试验证。
    # 边距取到四条边的最小有符号距离，负数表示投影越界。
    contacts = np.array([poses[c + '_wheel_link'][:2, 3] for c in WHEELS])
    margins = np.minimum(com[:2] - contacts.min(axis=0), contacts.max(axis=0) - com[:2])
    print(f'{sample}: q={list(positions.values())}, CoM(base_link)={com_base} m, '
          f'CoM(base_footprint)={com} m, margin={min(margins):.6f} m')
    assert min(margins) > 0, f'警告：{sample} 的质心 {com} 在支撑边界或外部，余量 {margins}'
