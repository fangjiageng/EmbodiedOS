"""从安装目录检查场景和固定关节折叠后的刚体。"""

from collections import defaultdict
import subprocess
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
import numpy as np
import pytest
import xacro


SIM = get_package_share_path('embodied_simulation')
BOT = get_package_share_path('embodied_description') / 'urdf/embodied_bot.urdf.xacro'


def command(*args):
    result = subprocess.run(args, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr + result.stdout[:400]
    assert not result.stderr.strip(), result.stderr
    return result.stdout


def values(text):
    return np.array([float(v) for v in text.split()])


@pytest.mark.parametrize('name', ['empty_world', 'indoor_room', 'manipulation_lab'])
def test_world(name, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    path = SIM / 'worlds' / f'{name}.sdf'
    for resource in ('launch/simulation.launch.py', 'config/bridge.yaml', 'config/gui.config'):
        assert (SIM / resource).is_file()
    command('gz', 'sdf', '-k', path)
    world = ET.parse(path).find('world')
    assert world.get('name') == name
    assert world.find('.//uri') is None and world.find('light') is not None
    assert world.findtext('gravity') == '0 0 -9.81'
    assert float(world.findtext('physics/max_step_size')) == 0.001
    assert float(world.findtext('physics/real_time_factor')) == 1
    assert {p.get('name').split('::')[-1] for p in world.findall('plugin')} == {
        'Physics', 'UserCommands', 'SceneBroadcaster', 'Contact'}
    links = {link.get('name'): link for link in world.findall('model/link')}
    assert all(link.find('collision/geometry') is not None for link in links.values())

    def box(key):
        link = links[key]
        center = values(link.findtext('pose'))[:3]
        half = values(link.findtext('collision/geometry/box/size')) / 2
        return center - half, center + half

    assert box('floor')[1][2] == 0
    if name == 'indoor_room':
        assert {'west', 'north', 'south', 'top', 'crate', 'cabinet'} <= links.keys()
        gap = box('door_left')[0][1] - box('door_right')[1][1]
        assert gap == pytest.approx(1.2) and gap > 0.42 + 0.045
        for key in links.keys() - {'floor'}:
            low, high = box(key)
            # 原点周围至少留出 0.8 m，覆盖机械臂从安装座伸展的范围。
            assert np.linalg.norm(np.maximum(np.maximum(low, -high), 0)[:2]) > 0.8
    if name == 'manipulation_lab':
        assert box('top')[1][2] == pytest.approx(0.32)
        for obj in ('cube', 'cylinder'):
            model = world.find(f"model[@name='{obj}']")
            assert model.findtext('static', 'false') == 'false'
            assert float(model.findtext('link/inertial/mass')) > 0
            assert all(float(model.findtext('link/inertial/inertia/' + key)) > 0
                       for key in ('ixx', 'iyy', 'izz'))


def vector(node):
    return values(node.get('xyz', '0 0 0')) if node is not None else np.zeros(3)


def rotate(tensor, rpy):
    # URDF 和 SDF 的惯性坐标轴未必相同，先转到 Link 系再比较。
    r, p, y = np.sin(rpy)
    cr, cp, cy = np.cos(rpy)
    rotation = (np.array([[cy, -y, 0], [y, cy, 0], [0, 0, 1]])
                @ np.array([[cp, 0, p], [0, 1, 0], [-p, 0, cp]])
                @ np.array([[1, 0, 0], [0, cr, -r], [0, r, cr]]))
    return rotation @ tensor @ rotation.T


def check_bodies(urdf, sdf, resolve):
    # 固定链中有质量的部件仅平移，光学帧无质量。按平行轴定理独立重算合并惯量。
    groups = defaultdict(list)
    for link in urdf.findall('link'):
        if link.find('inertial') is None:
            assert link.find('collision') is None
            continue
        name, offset = resolve(link.get('name'))
        body = link.find('inertial')
        mass = float(body.find('mass').get('value'))
        center = offset + vector(body.find('origin'))
        inertia = np.diag([float(body.find('inertia').get(k)) for k in ('ixx', 'iyy', 'izz')])
        rpy = values(body.find('origin').get('rpy', '0 0 0'))
        groups[name].append((mass, center, rotate(inertia, rpy)))

        # 转换后的碰撞名含原 Link 名，中心仍应处于同一物理位置。
        target = sdf.find(f"link[@name='{name}']")
        collision = next(c for c in target.findall('collision')
                         if link.get('name') + '_collision' in c.get('name'))
        pose = values(collision.findtext('pose', '0 0 0 0 0 0'))
        np.testing.assert_allclose(pose[:3], center, atol=1e-9)
        shape = link.find('collision/geometry')[0]
        for key, value in shape.attrib.items():
            converted = collision.findtext(f'geometry/{shape.tag}/{key}')
            np.testing.assert_allclose(values(converted), values(value))
        if 'wheel' in name:
            assert pose[3] == pytest.approx(-np.pi / 2)
            assert values(target.findtext('inertial/pose'))[3] == pytest.approx(pose[3])

    assert len(groups) == len(sdf.findall('link')) == 13
    assert len(sdf.findall('link/collision')) == 17
    for name, parts in groups.items():
        total = sum(m for m, _, _ in parts)
        com = sum(m * p for m, p, _ in parts) / total
        tensor = np.zeros((3, 3))
        for mass, center, inertia in parts:
            delta = center - com
            tensor += inertia + mass * (delta @ delta * np.eye(3) - np.outer(delta, delta))
        body = sdf.find(f"link[@name='{name}']/inertial")
        assert float(body.findtext('mass')) == pytest.approx(total)
        np.testing.assert_allclose(values(body.findtext('pose', '0 0 0'))[:3], com, atol=1e-9)
        converted = np.zeros((3, 3))
        for i, a in enumerate('xyz'):
            for j, b in enumerate('xyz'[i:], i):
                converted[i, j] = converted[j, i] = float(body.findtext('inertia/i' + a + b))
        rpy = values(body.findtext('pose', '0 0 0 0 0 0'))[3:]
        np.testing.assert_allclose(rotate(converted, rpy), tensor, atol=1e-10)
        assert min(np.linalg.eigvalsh(tensor)) > 0
    assert sum(float(m.text) for m in sdf.findall('link/inertial/mass')) == pytest.approx(16.63)


def test_conversion(tmp_path):
    assert not ET.fromstring(xacro.process_file(str(BOT)).toxml()).findall('gazebo/plugin')
    path = tmp_path / 'robot.urdf'
    path.write_text(xacro.process_file(str(BOT), mappings={'simulation': 'true'}).toxml())
    command('check_urdf', path)
    urdf = ET.parse(path)
    sdf = ET.fromstring(command('gz', 'sdf', '-p', path)).find('model')
    assert sdf.get('name') == 'embodied_bot'
    assert sdf.findtext('self_collide') == 'true'
    assert sdf.findtext('plugin/topic') == '/model/embodied_bot/joint_state'
    fixed = {j.find('child').get('link'): j for j in urdf.findall("joint[@type='fixed']")}

    def resolve(name):
        offset = np.zeros(3)
        while name in fixed:
            joint = fixed[name]
            offset += vector(joint.find('origin'))
            name = joint.find('parent').get('link')
        return name, offset

    check_bodies(urdf, sdf, resolve)
    moving = {j.get('name'): j for j in urdf.findall('joint') if j.get('type') != 'fixed'}
    assert len(moving) == len(sdf.findall('joint')) == 12
    for name, joint in moving.items():
        actual = sdf.find(f"joint[@name='{name}']")
        parent, offset = resolve(joint.find('parent').get('link'))
        assert actual.findtext('parent') == parent
        assert actual.findtext('child') == joint.find('child').get('link')
        np.testing.assert_allclose(values(actual.findtext('pose'))[:3],
                                   offset + vector(joint.find('origin')), atol=1e-9)
        np.testing.assert_allclose(values(actual.findtext('axis/xyz')), vector(joint.find('axis')))
        for key, value in joint.find('limit').attrib.items():
            assert float(actual.findtext('axis/limit/' + key)) == pytest.approx(float(value))
        if joint.find('dynamics') is not None:
            assert float(actual.findtext('axis/dynamics/damping')) > 0
    mimic = sdf.find("joint[@name='right_finger_joint']/axis/mimic")
    assert mimic.get('joint') == 'left_finger_joint'
    assert float(mimic.findtext('multiplier')) == 1 and float(mimic.findtext('offset')) == 0


def test_sensor_mounts(tmp_path):
    """从安装后的 Xacro 生成 SDF，固定关节合并后光心、雷达和 IMU 仍对齐 TF。"""
    path = tmp_path / 'sensors.urdf'
    model = xacro.process_file(str(BOT), mappings={
        'simulation': 'true', 'sensor_file': str(SIM / 'config/sensors.xacro')})
    path.write_text(model.toxml())
    # gz_frame_id 是 Harmonic 传感器插件扩展，sdformat 会提示并保留。
    result = subprocess.run(['gz', 'sdf', '-p', str(path)], timeout=15,
                            capture_output=True, text=True, check=True)
    assert all('gz_frame_id' in line for line in result.stderr.splitlines() if line.strip())
    sdf = ET.fromstring(result.stdout)
    sensors = {v.get('name'): v for v in sdf.findall("model/link[@name='base_footprint']/sensor")}
    assert len(sdf.findall('.//sensor')) == len(sensors) == 3
    for key, origin, frame, hz in (
            ('rgbd', [.28, 0, .121], 'camera_optical_frame', 15),
            ('planar', [.162, 0, .195], 'lidar_link', 10),
            ('inertial', [0, 0, .095], 'imu_link', 50)):
        sensor = sensors[key]
        np.testing.assert_allclose(values(sensor.findtext('pose')), origin + [0, 0, 0], atol=1e-9)
        assert sensor.findtext('gz_frame_id') == frame
        assert float(sensor.findtext('update_rate')) == hz
    assert sensors['planar'].findtext('lidar/scan/horizontal/samples') == '361'
    assert sensors['rgbd'].findtext('camera/image/width') == '640'
