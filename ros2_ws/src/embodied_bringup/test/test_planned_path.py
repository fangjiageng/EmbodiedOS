"""独立于运行中仿真的模型、计划有效期与轨迹契约测试。"""
from copy import deepcopy
import math
from types import SimpleNamespace
from xml.etree import ElementTree as ET

from embodied_control.manager import ARM, FINGERS, JOINTS, WHEELS
from embodied_tools.kinematics import FLANGE, errors
from embodied_tools.planned_path import CONFIG, Geometry, check_start, goal_matrix, ordered
from embodied_tools.planning import Planner, pose_message
from embodied_tools.preset import OBSERVE, PRESETS, STOWED
import numpy as np
import pytest
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

from test_arm_geometry import robot


def test_semantics():
    root = ET.parse(CONFIG / 'embodied_bot.srdf')
    chain = root.find("group[@name='arm']/chain")
    assert chain.attrib == dict(base_link='arm_base_link', tip_link=FLANGE)
    model = robot()
    active, link = [], FLANGE
    while link != 'arm_base_link':
        link, name, kind, *_ = model.joints[link]
        if kind != 'fixed':
            active.append(name)
    assert tuple(reversed(active)) == ARM
    for name, angles in PRESETS.items():
        joints = root.findall(f"group_state[@name='{name}']/joint")
        assert {j.get('name'): float(j.get('value')) for j in joints} == dict(zip(ARM, angles))
    assert len(root.findall('disable_collisions')) == 13
    for name in ['kinematics', 'joint_limits', 'ompl_planning']:
        assert yaml.safe_load((CONFIG / (name+'.yaml')).read_text())


def test_rotated_offset():
    geo = Geometry(robot())
    q = dict(zip(ARM, OBSERVE))
    tcp = geo.model.pose(q)
    flange = geo.model.pose(q, FLANGE)
    np.testing.assert_allclose(geo.flange(tcp), flange, atol=1.e-12)
    assert errors(geo.flange(flange), flange)[0] > .07
    assert np.linalg.norm(tcp[:3, 3]-geo.tool[:3, 3]-flange[:3, 3]) > .04
    msg = pose_message(tcp)
    msg.pose.orientation.y *= -1
    msg.pose.orientation.w *= -1
    assert errors(goal_matrix(msg, 5.), tcp)[1] < 1.e-6
    msg.header.stamp.sec = 1
    with pytest.raises(ValueError, match='STAMP'):
        goal_matrix(msg, 5.)
    msg.header.stamp.sec = 0
    msg.pose.orientation.y = msg.pose.orientation.w = 0.
    with pytest.raises(ValueError, match='POSE'):
        goal_matrix(msg, 5.)


def test_trajectory():
    geo = Geometry(robot())
    start = dict.fromkeys(JOINTS, 0.)
    names = list(ARM[::-1])
    assert tuple(ordered(names, STOWED[::-1])) == STOWED
    for keys, values in [(names[:-1], STOWED), (names[:5]+names[:1], STOWED),
                         (names[:5]+['other'], STOWED), (names, [math.nan]*6)]:
        with pytest.raises(ValueError):
            ordered(keys, values)
    raw = JointTrajectory(joint_names=names, points=[
        JointTrajectoryPoint(positions=[0.]*6), JointTrajectoryPoint(positions=list(STOWED[::-1]))])
    path = geo.retime(raw, start, np.array(STOWED))
    assert path.min_height == math.inf  # 尚未送往碰撞服务
    assert any(max(abs(x) for x in pt.velocities) > .1 for pt in path.message.points)
    for field, value in [('velocities', []), ('accelerations', [math.inf]*6),
                         ('positions', [9.]*6),
                         ('time_from_start', path.message.points[0].time_from_start)]:
        bad = deepcopy(path.message)
        setattr(bad.points[3], field, value)
        with pytest.raises(ValueError):
            geo.validate(bad)
    first = path.message.points[0].positions
    check_start(start, {**start, WHEELS[0]: math.tau}, first, 0.)
    for name in (ARM[1], FINGERS[0], WHEELS[0]):
        with pytest.raises(ValueError):
            check_start(start, {**start, name: .1}, first, 0.)
    with pytest.raises(ValueError):
        check_start(start, start, STOWED, 0.)


def test_plan_lifetime():
    p = Planner.__new__(Planner)
    p.epoch, p.busy, p.cause, p.pending = 0, False, '', None
    p.api = SimpleNamespace(inputs=SimpleNamespace(obs=None))
    p.preview = SimpleNamespace(uid='first', expires=10.)
    p.tick(10.)
    assert p.discarded == ('first', 'PLAN_EXPIRED')
    assert p.preview is None
    with pytest.raises(ValueError, match='EXPIRED'):
        p.verify(SimpleNamespace(expires=-1.))
    for fault in ('DISABLED', 'CANCELED', 'CLOCK_RESET', 'CONFIG_CHANGED'):
        p.recent, p.tf = [], []
        p.preview, p.busy, p.cause = SimpleNamespace(uid='second'), True, ''
        p.invalidate(fault)
        assert p.discarded == ('second', fault)
        assert p.preview is None and p.cause == fault


@pytest.mark.parametrize('fault', ['DATA_STALE', 'CLOCK_NOT_ADVANCING', 'CLOCK_RESET',
                                   'BASE_MOVING', 'CONTROLLER_UNAVAILABLE'])
def test_fault_with_late_acceptance(fault):
    """在内存中复现撤销与迟到接单竞争，不往仿真域注入关节或时钟。"""
    from unittest.mock import Mock

    from embodied_tools.plan_task import PlanTask
    from embodied_tools.preset import Window
    from rclpy.task import Future

    api = Mock(executor=None, enabled=True, accept_timeout=2., execution_timeout=20., stop_timeout=3.)
    window = api.inputs.arm = Window(.25)
    api.inputs.clock.stamp = 7.
    task = api.task = PlanTask(api, SimpleNamespace(uid='owned'))
    task.parent = Mock(is_cancel_requested=False)
    task.parent.goal_id.uuid = [1]
    task.sent = Future()
    task.started = task.sent_at = task.accepted_at
    state = SimpleNamespace(joints_valid=False)
    assert not task.step(task.started+.1, state, fault)
    assert not api.enabled and not task.terminal
    goal = Mock(accepted=True)
    goal.goal_id.uuid = [2]
    result = goal.get_result_async.return_value = Future()
    goal.cancel_goal_async.return_value = Future()
    task.sent.set_result(goal)
    assert not task.step(task.stop_at+.2, state, 'DISABLED')
    goal.cancel_goal_async.assert_called_once()
    assert task.cause == fault
    result.set_result(SimpleNamespace(status=5, result=SimpleNamespace(error_code=0, error_string='')))
    assert not task.step(task.stop_at+.3, state, 'DISABLED')
    # 终态后只有重复时间戳，3 s 后告知上游未确认，槽位仍然不释放。
    state.joints_valid = True
    api.inputs.q = (0.,)*6
    last = SimpleNamespace(positions=api.inputs.q)
    task.plan.path = SimpleNamespace(message=SimpleNamespace(points=[last]))
    for _ in range(20):
        window.update(7.1, True)
    assert not task.step(task.stop_at+3.1, state, 'DISABLED')
    assert not task.done.result().stop_confirmed and task.cause == fault
    for stamp in (7.2, 7.3, 7.4):
        window.update(stamp, True)
    assert task.step(task.stop_at+3.5, state, 'DISABLED')
    goal.cancel_goal_async.assert_called_once()
    api.arm.send_goal_async.assert_not_called()


def test_missing_tf_and_changed_preview():
    from unittest.mock import Mock

    from embodied_interfaces.msg import RobotState

    state = RobotState()
    state.joints.name = list(JOINTS)
    state.joints.position = state.joints.velocity = [0.]*len(JOINTS)
    state.joints.header.stamp.sec = 1
    planner = Planner.__new__(Planner)
    planner.geometry = Geometry(robot())
    planner.api = Mock()
    planner.api.conditions.return_value = state, ''
    planner.api.inputs.clock.stamp = 1.
    planner.api.count_publishers.return_value = 1
    planner.api.sim.lab = False
    planner.tf = Mock()
    planner.tf.can_transform.return_value = False
    planner.recent = [state.joints]
    with pytest.raises(ValueError, match='TF_UNAVAILABLE'):
        planner.snapshot()

    start = dict.fromkeys(JOINTS, 0.)
    planner.epoch = 5
    planner.snapshot = lambda: (start, np.zeros(3), 1.)
    message = JointTrajectory(joint_names=list(ARM), points=[JointTrajectoryPoint(positions=[0.]*6)])
    plan = SimpleNamespace(expires=math.inf, summary={'epoch': 5}, start=start, base=np.zeros(3),
                           original=deepcopy(message), path=SimpleNamespace(message=message))
    planner.verify(plan)
    message.points[0].time_from_start.nanosec += 1
    with pytest.raises(ValueError, match='PLAN_CHANGED'):
        planner.verify(plan)
    planner.busy = False
    planner.recent = []
    planner.invalidate('CLOCK_RESET')
    with pytest.raises(ValueError, match='PLAN_EXPIRED'):
        planner.verify(plan)


def test_session_commands():
    """会话只解析命令。执行请求始终需要输入具体编号，且不能附带轨迹。"""
    from embodied_interfaces.action import ExecutePlan, PlanArm
    from embodied_tools.arm_plan import parse, request

    for command in ('joint --preset stowed', 'pose .3 0 .2 0 0 0 1', 'inspect'):
        args, delay = parse(command.split())
        action, goal = request(args)
        assert action is PlanArm and goal.operation == command.split()[0] and delay is None
    with pytest.raises(SystemExit):
        parse(['execute'])
    args, delay = parse('execute abc --cancel-after 0.6'.split())
    action, goal = request(args)
    assert action is ExecutePlan and goal.plan_id == 'abc' and delay == .6
    assert set(goal.get_fields_and_field_types()) == {'plan_id'}
