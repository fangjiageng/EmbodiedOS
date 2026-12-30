"""不启动控制器的几何、坐标与 MoveIt 副本实验。"""
from copy import deepcopy
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path as share
from embodied_control.manager import ARM, FINGERS, JOINTS
from embodied_tools.kinematics import Model, matrix
from embodied_tools.lab_world import check_pose
from embodied_tools.scene_geometry import (BLOCK, FRAME, collision_object, difference, local,
                                           message, obstacle, same, shapes, transform)
from embodied_tools.scene_path import Copy
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import xacro


def models():
    lab = share('embodied_simulation') / 'worlds/manipulation_lab.sdf'
    return {m.get('name'): m for m in ET.parse(lab).findall('world/model')}


def test_lab_geometry():
    lab = models()
    table = shapes(collision_object(lab['workbench']))
    assert len(table) == 5
    assert table[0][1] == [.54, 1.1, .05]
    assert (table[0][2][2, 3]+table[0][1][2]/2)*1000 == pytest.approx(320)
    tray = shapes(collision_object(lab['tray']))
    assert len(tray) == 5
    # 平移加偏航下，独立用三角函数验证边缘和底板上表面。
    east = tray[1][2] @ [.005, .09, .02, 1.]
    c, s = np.cos(.25), np.sin(.25)
    np.testing.assert_allclose(east, [.65+.12*c-.09*s, .32+.12*s+.09*c, .37, 1.])
    for _, size, pose in tray:
        # 在托盘内沿取一个 218×158×38 mm 的空腔，不与任何实体相交。
        centre = (np.linalg.inv(local(lab['tray'])) @ pose)[:3, 3]
        assert np.any(abs(centre-[0, 0, .03]) > np.array(size)/2+[.109, .079, .019])
    for model in lab.values():
        for link in model.findall('link'):
            assert ET.tostring(link.find('collision/geometry')).strip() == ET.tostring(
                link.find('visual/geometry')).strip()
            np.testing.assert_allclose(local(link.find('collision')), local(link.find('visual')))


def test_composition():
    m = ET.fromstring(obstacle('detour')).find('model')
    ET.SubElement(m.find('link/collision'), 'pose').text = '.01 0 0 0 0 .2'
    wp = matrix([.1, -.15, .003], Rotation.from_euler('z', .4))
    a = collision_object(m, np.linalg.inv(wp) @ local(m))
    actual = shapes(a)[0][2]
    assert np.arctan2(actual[1, 0], actual[0, 0]) == pytest.approx(.4)
    x, y = -.16+.3975*np.cos(.6), .15+.3975*np.sin(.6)
    np.testing.assert_allclose(actual[:3, 3], [x*np.cos(.4)+y*np.sin(.4),
                                              y*np.cos(.4)-x*np.sin(.4), .502])
    b = deepcopy(a)
    b.pose, b.primitive_poses = message(actual), [message(np.eye(4))]
    b.pose.orientation.z *= -1
    b.pose.orientation.w *= -1
    assert same(a, b)
    b.primitives[0].dimensions[1] += .01
    assert difference({BLOCK: a}, {BLOCK: b}) == [BLOCK]
    m.find('link/collision/pose').set('relative_to', 'unknown')
    with pytest.raises(ValueError, match='SDF_FRAME'):
        collision_object(m)
    for delta, yaw in [(.002, 0.), (0., .003)]:
        with pytest.raises(ValueError, match='POSE_CHANGED'):
            check_pose('base', matrix([delta, 0, 0], Rotation.from_euler('z', yaw)), np.eye(4))


def test_payload():
    from embodied_tools.payload import LINK, Payload, TOUCH, permissions
    from embodied_tools.scene_geometry import index
    from moveit_msgs.msg import PlanningScene, RobotState

    # 无执行器。用本机 Xacro 和世界中的原方块，在独立副本构造一个离地横梁。
    xml = xacro.process_file(str(share('embodied_description')/'urdf/embodied_bot.urdf.xacro'),
                             mappings={'arm_lab': 'true'}).toxml()
    model = Model(xml)
    q = dict.fromkeys(JOINTS, 0.)
    q.update(dict.fromkeys(FINGERS, .030))
    rows = np.zeros((241, 6))
    rows[:, 0] = np.linspace(0., 1.2, len(rows))
    times = np.linspace(0., 1., len(rows))
    sim = Copy(xml)
    scene = sim.read()
    scene.robot_state.joint_state.position = [q[k] for k in scene.robot_state.joint_state.name]
    beam = collision_object(ET.fromstring(obstacle('detour')).find('model'))
    beam.id = 'beam'
    beam.primitives[0].dimensions = [.08, .04, .010]
    beam.pose.position.z = .47
    scene.world.collision_objects = [beam]
    sim.apply(scene)
    free = sim.check(q, rows, times)
    assert 'index' not in free
    pl = model.pose(q, LINK, FRAME)
    tcp = model.pose(q, 'grasp_frame', FRAME)
    po = tcp @ matrix([.007, 0., -.009], Rotation.from_euler('y', .20))
    cube = collision_object(models()['cube'], po)
    scene.world.collision_objects.append(cube)
    sim.apply(scene)
    job = Payload(sim)
    job.recover(cube)
    initial = permissions(sim.read().allowed_collision_matrix)
    job.change('allow')
    flags = permissions(sim.read().allowed_collision_matrix)
    assert {k for k, v in flags.items() if v and not initial.get(k)} == {
        frozenset(('cube', link)) for link in TOUCH}
    job.change('allow')
    job.change('cancel')
    job.change('allow')
    job.change('attach', pl)
    job.change('attach', pl)
    np.testing.assert_allclose(pl @ transform(job.expected.pose), po, atol=1.e-9)
    loaded = sim.check(q, rows, times)
    print('E5', free, loaded, flush=True)
    assert 0 < loaded['index'] < len(rows)-1
    assert {'cube', 'beam'} in [set(pair) for pair in loaded['pairs']]
    # 失败未知和进程重建都不能通过假设已释放来恢复。
    other = Payload(sim)
    with pytest.raises(ValueError, match='WORLD_OWNER'):
        other.recover(cube)
    with pytest.raises(ValueError, match='LOCKED'):
        other.change('cancel')
    assert len(sim.read().robot_state.attached_collision_objects) == 1
    new = dict(q, **dict(zip(ARM, rows[-1])))
    motion = PlanningScene(is_diff=True, robot_state=RobotState(is_diff=True))
    motion.robot_state.joint_state.name = list(ARM)
    motion.robot_state.joint_state.position = rows[-1].tolist()
    sim.apply(motion)
    end = model.pose(new, LINK, FRAME)
    job.change('release', end)
    job.change('release', end)
    final = sim.read()
    actual = transform(index(final.world.collision_objects)['cube'].pose)
    np.testing.assert_allclose(actual, end @ np.linalg.inv(pl) @ po, atol=1.e-9)
    assert np.linalg.norm(actual[:3, 3]-po[:3, 3]) > .3
    assert {k for k, v in permissions(final.allowed_collision_matrix).items() if v} == {
        k for k, v in initial.items() if v}
    other.recover(index(final.world.collision_objects)['cube'])
    print('release', actual.tolist(), flush=True)


def test_partial_attachment(monkeypatch):
    from embodied_tools.payload import Payload, TOUCH, edit, permissions
    from embodied_tools.scene_geometry import index

    xml = xacro.process_file(str(share('embodied_description')/'urdf/embodied_bot.urdf.xacro')).toxml()
    sim = Copy(xml)
    scene = sim.read()
    cube = collision_object(models()['cube'])
    scene.world.collision_objects = [cube]
    sim.apply(scene)
    job = Payload(sim)
    job.recover(cube)
    job.change('allow')
    # 模拟另一个模块增加不属于搬运者的许可，撤销只恢复自己修改的两对。
    scene = sim.read()
    edit(scene.allowed_collision_matrix, 'fixture', {'base_link': True})
    sim.apply(scene)
    job.change('cancel')
    flags = permissions(sim.read().allowed_collision_matrix)
    assert flags[frozenset(('fixture', 'base_link'))]
    assert all(not flags.get(frozenset(('cube', link)), False) for link in TOUCH)
    job.change('allow')
    original = sim.apply

    def fail_after_apply(diff):
        original(diff)
        raise RuntimeError('lost acknowledgement')

    monkeypatch.setattr(sim, 'apply', fail_after_apply)
    with pytest.raises(RuntimeError, match='acknowledgement'):
        job.change('attach', np.eye(4))
    assert job.phase == 'unknown' and 'acknowledgement' in job.reason
    with pytest.raises(ValueError, match='LOCKED'):
        job.change('release', np.eye(4))
    assert 'cube' not in index(sim.read().world.collision_objects)
    assert len(sim.read().robot_state.attached_collision_objects) == 1
