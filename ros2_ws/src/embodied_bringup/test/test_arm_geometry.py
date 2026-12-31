"""离线离散净空检查，只覆盖默认出生点、已命名的路径和固定场景。"""
from itertools import combinations
import runpy
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path as share
from embodied_control.demo import LIMIT, SPEED, finger_steps, finger_target
from embodied_control.manager import ARM, FINGERS, WHEELS
from embodied_tools.kinematics import BASE, FLANGE, Model, angle_error, errors, origin, sample
from embodied_tools.preset import OBSERVE, PRE_GRASP, SEGMENTS, STOWED, ZERO, plan
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import xacro


def robot():
    path = share('embodied_description') / 'urdf/embodied_bot.urdf.xacro'
    return Model(xacro.process_file(str(path)).toxml())


def test_fk():
    model = robot()
    identity = np.array([0., 0., 0., 1.])
    assert angle_error(identity, -identity) == 0.
    q = dict(zip(ARM, ZERO))
    np.testing.assert_allclose(model.pose(q)[:3, 3], [.3875, 0, .35])
    np.testing.assert_allclose(model.pose(q, FLANGE)[:3, 3], [.31, 0, .35])
    q[ARM[4]] = np.pi / 2
    np.testing.assert_allclose(model.pose(q)[:3, 3], [.225, 0, .1875])
    assert errors(model.pose(q), model.pose(q, FLANGE))[0] == pytest.approx(.0775)
    for name, limit, speed in zip(ARM, LIMIT, SPEED):
        tag = model.root.find(f"joint[@name='{name}']/limit")
        assert (float(tag.get('upper')), float(tag.get('velocity'))) == pytest.approx((limit, speed))
    for width in [0., .001, .03, .08]:
        steps = finger_steps(0., width)
        assert steps[-1] == pytest.approx(width / 2)
        q.update(dict.fromkeys(FINGERS, finger_target(width)))
        _, measured, shift = model.read(q)
        assert measured == pytest.approx(width) and shift < 1.e-9
    q[FINGERS[1]] -= .002
    _, width, shift = model.read(q)
    assert (width, shift) == pytest.approx((.078, .001))
    for v in [-.001, .081, np.nan]:
        with pytest.raises(ValueError):
            finger_target(v)
    assert tuple(plan(PRE_GRASP, 'stowed', True)[0].trajectory.points[-2].positions) == OBSERVE
    with pytest.raises(ValueError):
        plan(STOWED, 'ready', True)


def test_input():
    keys = ARM + FINGERS
    assert sample(keys[::-1], list(range(8)), 1., 1.1)[ARM[0]] == 7
    for names, values, now in [(ARM, ZERO, 1.), (keys, ZERO, 1.), (keys, [np.inf]*8, 1.),
                               (keys + ARM, [0.]*14, 1.), (keys, [0.]*8, 2.)]:
        with pytest.raises(ValueError):
            sample(names, values, 1., now)
    with pytest.raises(ValueError):
        robot().pose(dict.fromkeys(ARM, 7.))


def extents(geometry):
    box = geometry.find('box')
    if box is not None:
        return np.array((box.get('size') or box.findtext('size')).split(), float) / 2
    c = geometry.find('cylinder')
    radius, length = [float(c.get(k) or c.findtext(k)) for k in ('radius', 'length')]
    return np.array([radius, radius, length / 2])


def obstacles():
    lab = share('embodied_simulation') / 'worlds/manipulation_lab.sdf'
    boxes = {}
    for m in ET.parse(lab).findall('world/model'):
        for link in m.findall('link'):
            pos = np.eye(4)
            for part in [m, link, link.find("collision")]:
                xyz = np.array(part.findtext('pose', '0 0 0 0 0 0').split(), float)
                pos[:3, 3] += pos[:3, :3] @ xyz[:3]
                pos[:3, :3] = pos[:3, :3] @ Rotation.from_euler("xyz", xyz[3:]).as_matrix()
            extent = extents(link.find('collision/geometry'))
            if m.get('name') in ('cube', 'cylinder'):
                # 同时包住释放和沉降后的位置，避免只检查物体初始高度。
                top = boxes['top'][0][2, 3] + boxes['top'][1][2]
                fall = pos[2, 3] - extent[2] - top
                assert fall >= 0.
                pos[2, 3] -= fall / 2
                extent[2] += fall / 2
            boxes[link.get('name')] = (pos, extent)
    return boxes


def gap(a, b):
    # 盒子在彼此局部轴上的投影若有正间隔，即得到一条保守的分离下界。
    (pa, ea), (pb, eb) = a, b
    axes = np.vstack((pa[:3, :3].T, pb[:3, :3].T))
    return max(abs(axes @ (pa[:3, 3] - pb[:3, 3]))
               - abs(axes @ pa[:3, :3]) @ ea - abs(axes @ pb[:3, :3]) @ eb)


def test_clearance():
    model = robot()
    scene = obstacles()
    # 同时对标定专用布局的所有靶块取保守包络，保留原实验室的每个障碍物。
    sim = share('embodied_simulation')
    world = ET.parse(sim/'worlds/manipulation_lab.sdf').find('world')
    runpy.run_path(str(sim/'launch/simulation.launch.py'))['calibration_layout'](world)
    for box in world.findall("model[@name='calibration_board']/link/collision"):
        pose = np.eye(4)
        xyz = np.fromstring(box.findtext('pose'), sep=' ')
        pose[:3, 3] = xyz[:3]
        pose[:3, :3] = Rotation.from_euler('xyz', xyz[3:]).as_matrix()
        scene[box.get('name')] = (pose, extents(box.find('geometry')))
    shapes = {link.get('name'): (origin(box), extents(box.find('geometry')))
              for link in model.root.findall('link') for box in link.findall('collision')}
    chain = ['arm_link_' + str(i) for i in range(1, 7)] + ['gripper_link']
    fingers = ['left_finger_link', 'right_finger_link']
    moving = chain + fingers
    pairs = [(a, b) for a, b in combinations(chain, 2) if chain.index(b) > chain.index(a)+1]
    pairs += [(a, b) for a in chain[:-1] for b in fingers]
    pairs += [(a, b) for a in moving for b in shapes if b not in moving
              and (a, b) != ('arm_link_1', BASE)]
    for start, end in SEGMENTS:
        minimum = {}
        for u in np.linspace(0, 1, 101):
            q = dict.fromkeys(WHEELS + FINGERS, 0.)
            q.update(zip(ARM, np.array(start)*(1-u) + np.array(end)*u))
            bodies = {}
            for link, (mount, extent) in shapes.items():
                pose = model.pose(q, link, 'base_footprint') @ mount
                if link in fingers:
                    # 包住从全闭到全开的整个行程，包含从动指。
                    travel = model.joints[link][-1][1]
                    sign = 1 if link == fingers[0] else -1
                    pose[:3, 3] += sign * pose[:3, 1] * travel / 2
                    extent = extent + [0, travel / 2, 0]
                bodies[link] = pose, extent
            checks = {'self': min((gap(bodies[a], bodies[b]), a, b) for a, b in pairs)}
            if end != SEGMENTS[1][1]:  # 原 ready 只限空场
                checks['bench'] = min((gap(bodies[a], body), a, b)
                                      for a in moving for b, body in scene.items())
            for kind, row in checks.items():
                minimum[kind] = min(row, minimum.get(kind, row))
        print('path', end, minimum)
        assert all(value[0] > .005 for value in minimum.values()), minimum


def test_wrist_offset():
    """固定五轴，只动 pitch。第六轴则与工具偏移平行。"""
    model = robot()
    for roll, pitch in [(0., 0.), (.4, 0.), (0., OBSERVE[4])]:
        q = dict(zip(ARM, ZERO))
        q[ARM[4]], q[ARM[5]] = pitch, roll
        flange, tcp = model.pose(q, FLANGE), model.pose(q)
        injected = tcp.copy()
        injected[:3, 3] += tcp[:3, 0] * .010
        delta = (injected[:3, 3] - tcp[:3, 3]) * 1000
        print('q5 q6', pitch, roll, 'F', flange[:3, 3], 'C', tcp[:3, 3], 'bias_mm', delta)
        assert errors(tcp, injected)[0] == pytest.approx(.01)
        if not pitch:
            np.testing.assert_allclose(tcp[:3, 3], [.3875, 0., .35])
        else:
            assert tcp[2, 3] < flange[2, 3] and delta[2] < -5.


def test_virtual_frames():
    path = share('embodied_description') / 'urdf/embodied_bot.urdf.xacro'
    config = share('embodied_simulation') / 'config/sensors.xacro'

    def parse(enabled):
        return Model(xacro.process_file(str(path), mappings={
            'simulation': 'true', 'arm_lab': enabled, 'sensor_file': str(config)}).toxml())

    normal, lab = parse('false'), parse('true')
    for tag in ('inertial', 'collision', 'ros2_control'):
        assert [ET.tostring(v) for v in lab.root.iter(tag)] == [
            ET.tostring(v) for v in normal.root.iter(tag)]
    assert len(lab.root.findall(".//sensor[@type='rgbd_camera']")) == 1
    q = dict(zip(ARM, OBSERVE))
    q.update(dict.fromkeys(FINGERS, .02))
    for point, name in zip(lab.pads(q), ('left_pad', 'right_pad')):
        np.testing.assert_allclose(point, lab.pose(q, name)[:3, 3])
