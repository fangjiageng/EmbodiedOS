"""离线故障注入，使用正式守卫与任务协程，不向任何控制器发令。"""
import asyncio
from collections import deque
from types import SimpleNamespace as NS
import time

from embodied_interfaces.action import PickAndPlace
from embodied_tools.pick_task import Pick
from embodied_tools.visual_task import VisualPick
import pytest
from rclpy.action import CancelResponse, GoalResponse
from rclpy.serialization import deserialize_message, serialize_message


def owner():
    task = VisualPick.__new__(VisualPick)
    task.used = False
    task.p = NS(busy=False, cause='')
    task.handle = None
    task.obs = task.plan = ''
    task.stage = 'CHECK'
    task.frames = deque(maxlen=12)
    task.samples = deque()
    task.running, task.status = True, 'ACTIVE'
    task.out = dict(samples=[], timeline=[], commands=[])
    task.lab = NS(revision=1, session='live', require=lambda: None)
    task.session = task.lab.session
    task.bits = 0
    task.carrying = False
    task.both = task.support = task.free = 0.
    task.received = time.monotonic()
    task.last = 1.
    task.cfg = NS(max_gap=.08, contact_window=.18, cube_size=.06, close=.0594)
    task.waiter = None
    inputs = NS(clock=NS(stamp=1.01), fingers=[.03, .03], q=[])

    def revoke(cause):
        task.p.cause = task.p.cause or cause
        task.api.enabled = False

    task.api = NS(enabled=True, task=None, inputs=inputs, closing=False,
                  update=lambda: None, revoke=revoke,
                  get_logger=lambda: NS(warning=lambda text: None))
    return task


def test_native_rejection_and_lock():
    v = owner()
    request = PickAndPlace.Goal(object_id='red_cube', destination_id='right_tray')
    assert deserialize_message(serialize_message(request), PickAndPlace.Goal) == request
    assert v.reserve(PickAndPlace.Goal()) == GoalResponse.REJECT
    v.api.enabled = False
    assert v.reserve(request) == GoalResponse.REJECT
    v.api.enabled, v.p.busy = True, True
    assert v.reserve(request) == GoalResponse.REJECT
    v.p.busy, v.used = False, True
    assert v.reserve(request) == GoalResponse.REJECT
    assert v.cancel(NS(goal_id=1)) == CancelResponse.REJECT


def test_cancel_owned_goal_only():
    v = owner()
    v.handle, v.p.busy, v.used = NS(goal_id=8), True, True
    assert v.cancel(NS(goal_id=9)) == CancelResponse.REJECT
    assert v.api.enabled
    assert v.cancel(v.handle) == CancelResponse.ACCEPT
    assert v.p.cause == 'CANCELED'
    with pytest.raises(ValueError, match='CANCELED'):
        v.check()


@pytest.mark.parametrize('bits,expected', [(0, 'HOLD_LOST'), (1, 'HOLD_LOST'),
                                           (3, ''), (35, 'HOLD_LOST'),
                                           (16, 'UNEXPECTED_CONTACT')])
def test_hold_fault(bits, expected):
    v = owner()
    v.carrying, v.stage = True, 'TEST_LIFT'
    now = time.monotonic()
    v.samples.append((1.01, bits, now))
    Pick.tick(v, now)
    assert v.p.cause.startswith(expected) if expected else not v.p.cause
    assert v.api.enabled == (not expected)


def test_empty_never_attaches():
    v = owner()
    v.stage = 'CLOSE'
    v.free = .2
    changes = []

    async def change(event):
        changes.append(event)

    async def width(value):
        v.api.inputs.fingers = [value/2] * 2

    v.change, v.width = change, width
    with pytest.raises(ValueError, match='EMPTY'):
        asyncio.run(v.perform())
    assert changes == ['allow', 'cancel'] and not v.carrying


def test_stale_contact_and_scene():
    v = owner()
    v.lab.session = 'restarted'
    with pytest.raises(ValueError, match='SESSION_OR_CLOCK_CHANGED'):
        v.check()
    Pick.tick(v, v.received + .25)
    assert v.p.cause == 'CONTACT_STALE'
    assert not v.api.enabled


def test_late_worker_and_clock_reset():
    v = owner()
    v.p.cause = 'CLOCK_RESET'
    v.p.epoch = 5
    with pytest.raises(ValueError, match='CLOCK_RESET'):
        asyncio.run(v.execute(NS(), {}))
    assert v.out['commands'] == [] and not v.api.task


def test_reset_during_post_release_observation():
    v = owner()
    v.stage = 'VERIFY'
    v.frames.extend([dict(live=False, status='TF_UNAVAILABLE')] * 3)

    async def reset():
        v.p.cause = 'CLOCK_RESET'

    v.next_tick = reset
    with pytest.raises(ValueError, match='CLOCK_RESET'):
        asyncio.run(v.observe(placement=True))
    assert not v.obs and not v.out['commands']


@pytest.mark.parametrize('placement,reason', [(False, 'TF_UNAVAILABLE'),
                                              (True, 'PLACE_UNVERIFIED')])
def test_unobservable_target(monkeypatch, placement, reason):
    v = owner()
    v.stage = 'VERIFY' if placement else 'LOCALIZE'
    v.frames.append(dict(live=False, status='TF_UNAVAILABLE'))
    # 只推进取帧超时，单独覆盖仍有健康接触流、图像却缺少同刻 TF 的情况。
    now = [v.received]
    monkeypatch.setattr(time, 'monotonic', lambda: now[0])

    async def tick():
        now[0] += .05
        v.received = now[0]

    v.next_tick = tick
    with pytest.raises(ValueError, match=reason):
        asyncio.run(v.observe(placement=placement))
    assert v.out['timeline'][-1]['reason'] == 'TF_UNAVAILABLE'
    assert not v.obs and not v.out['commands']


def test_frame_duplicates_and_invalid_packets():
    v = owner()
    packet = NS(data='{"stamp_ns":22,"live":true}')
    v.receive_frame(packet)
    v.receive_frame(packet)
    assert len(v.frames) == 1
    v.receive_frame(NS(data='invalid'))
    assert not v.frames


@pytest.mark.parametrize('latest,placement,reason', [
    ('OUTSIDE_WORKSPACE', False, 'OUTSIDE_WORKSPACE'),
    ('GEOMETRY_ONLY', False, 'STALE_FRAME'),
    ('OUTSIDE_TRAY', True, 'OUTSIDE_TRAY'),
])
def test_recent_rejection_does_not_bypass_older_frames(monkeypatch, latest, placement, reason):
    from embodied_tools import visual_task
    from embodied_tools.visual_rules import CALIBRATION, PROFILE

    v = owner()
    v.camera, v.mount, v.placement = 'cam', None, 'UNKNOWN'
    v.api.get_publishers_info_by_topic = lambda _: [NS(node_name='side_observer')]
    now = [v.received]
    monkeypatch.setattr(time, 'monotonic', lambda: now[0])

    def spatial_check(row, *_):
        if row['status'] != 'GEOMETRY_ONLY':
            raise ValueError(row['status'])
        return [0., 0., 0.]

    monkeypatch.setattr(visual_task, 'point', spatial_check)

    async def tick():
        now[0] += .05
        v.received = now[0]
        v.api.inputs.clock.stamp = 1.21
        v.last = 1.21
        v.frames.clear()
        for stamp in [1050000000, 1120000000, 1190000000]:
            v.frames.append(dict(stamp_ns=stamp, frame_key=f'cam-{stamp}', session='cam',
                                 frame_id='arm_base_link', profile=PROFILE, live=True, red=1,
                                 calibration=CALIBRATION, status=latest if stamp == 1190000000
                                 else 'GEOMETRY_ONLY', wall=now[0]-(stamp == 1050000000)))

    v.next_tick = tick
    with pytest.raises(ValueError, match=reason):
        asyncio.run(v.observe(placement=placement))
    if placement:
        assert v.placement == 'FAILED'
    assert not v.obs and not v.out['commands']
