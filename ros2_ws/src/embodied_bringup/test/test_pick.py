"""只验证几何、接触决策与失效路径，绝不启动物理执行。"""
from dataclasses import replace
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path as share
from embodied_control.manager import ARM, JOINTS
from embodied_tools.kinematics import Model, errors
from embodied_tools.pick_path import Recipe, corners, down, motion, tcp
from embodied_tools.pick_task import evidence
from embodied_tools.planned_path import Geometry
from embodied_tools.scene_geometry import collision_object
import numpy as np
import pytest
import xacro


@pytest.fixture
def recipe():
    return Recipe.load(share('embodied_simulation')/'config/pick.yaml')


@pytest.fixture
def model():
    return Model(xacro.process_file(
        str(share('embodied_description')/'urdf/embodied_bot.urdf.xacro')).toxml())


def test_vertical_and_release(recipe, model):
    cfg = recipe
    goals = cfg.targets()
    np.testing.assert_allclose(goals['pick'][:3, 3], [.04, -.315, .209])
    np.testing.assert_allclose(goals['place'][:3, 3], [-.155, -.325, .222])
    np.testing.assert_allclose(goals['pick'][:3, 0], [0, 0, -1], atol=1.e-12)
    for t in goals.values():
        q = down(model, t[:3, 3], cfg.yaw)
        Geometry(model).check(q)
        distance, angle = errors(t, tcp(model, dict(zip(ARM, q))))
        assert distance < 1.e-8 and angle < 1.e-6
    assert np.max(abs(corners(cfg.cube_size))) == .03
    assert goals['pick'][2, 3]-.0375-cfg.surface == pytest.approx(.0065)
    with pytest.raises(ValueError, match='TRAY_CLEARANCE'):
        replace(cfg, goal=[-.055, -.325, .205])
    with pytest.raises(ValueError, match='UNREACHABLE'):
        down(model, [.48, .1, .350], cfg.yaw)


def test_partial_path(recipe, model, monkeypatch):
    targets = recipe.targets()
    q = dict.fromkeys(JOINTS, 0.)
    q.update(zip(ARM, down(model, targets['pre'][:3, 3], recipe.yaw)))
    from embodied_tools import pick_path
    original = pick_path.spline

    def partial(*args):
        t, values = original(*args)
        return t[:80], values[:80]

    monkeypatch.setattr(pick_path, 'spline', partial)
    with pytest.raises(ValueError, match='INCOMPLETE_LINE'):
        motion(Geometry(model), q, 'pick', targets['pick'], recipe.yaw)


@pytest.mark.parametrize('bits,width,result', [
    (0, .0594, 'EMPTY'), (1, .06, 'ASYMMETRIC_OR_WIDTH'), (2, .06, 'ASYMMETRIC_OR_WIDTH'),
    (3, .060, 'BOTH'), (3, .045, 'ASYMMETRIC_OR_WIDTH'), (16, .06, 'SENSOR_MISSING'),
    (9, .06, 'UNEXPECTED_CONTACT')])
def test_contact(recipe, bits, width, result):
    assert evidence(bits, width, recipe) == result


def test_attached_readback(model):
    from embodied_tools.payload import Payload
    from embodied_tools.scene_path import Copy

    root = ET.parse(share('embodied_simulation')/'worlds/manipulation_lab.sdf')
    cube = collision_object(root.find("world/model[@name='cube']"))
    copy = Copy(ET.tostring(model.root, encoding='unicode'))
    scene = copy.read()
    scene.world.collision_objects = [cube]
    copy.apply(scene)
    obj = Payload(copy)
    obj.recover(cube)
    obj.change('allow')
    obj.change('attach', np.eye(4))
    current = copy.read()
    obj.verify('attached', current)
    assert current.robot_state.attached_collision_objects[0].object.header.frame_id == 'gripper_link'


def test_guards(recipe):
    from collections import deque
    from types import SimpleNamespace
    from embodied_tools.pick_task import Pick
    from embodied_interfaces.srv import ManageScene

    obj = Pick.__new__(Pick)
    faults = []
    obj.cfg = recipe
    inputs = SimpleNamespace(fingers=(.03, .03), q=(0.,)*6, clock=SimpleNamespace(stamp=1.))
    obj.api = SimpleNamespace(inputs=inputs, revoke=faults.append, enabled=True)
    obj.last = obj.both = obj.received = .99
    obj.free = obj.support = 0.
    obj.samples = deque([(1., 1, 10.)])
    obj.status, obj.stage, obj.run_id = 'ACTIVE', 'TEST_LIFT', 'new'
    obj.carrying = obj.running = obj.used = True
    obj.waiter = None
    obj.out = dict(samples=[])
    obj.tick(10.)
    assert faults == ['HOLD_LOST']
    obj.tick(10.3)
    assert 'CONTACT_STALE' in faults
    for op in ('run', 'step', 'next:old:TEST_LIFT', 'cancel:old'):
        assert not obj.command(ManageScene.Request(operation=op), ManageScene.Response()).success
    # 回退时间戳不能刷新健康窗口，过期帧不能作为释放证据。
    obj.samples.append((.5, 4, 10.4))
    obj.tick(10.4)
    assert obj.last == 1. and not obj.fresh(10.4)
    inputs.fingers = (.038, .038)
    obj.free = .5
    assert not obj.released()
    obj.support = .95
    assert not obj.released()
    obj.support = .7
    assert obj.released()
