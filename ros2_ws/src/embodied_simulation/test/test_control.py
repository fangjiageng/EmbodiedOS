"""只在本次隔离的 Harmonic 空场发令。其余世界仅验证加载、静止、反馈。"""

import math
import os
import pty
import signal
import subprocess
import termios
import time

from controller_manager_msgs.srv import SwitchController
from embodied_control.client import delta, stamp
from embodied_control.demo import BASE, READY, STOWED, Demo, trajectory
from embodied_control.manager import verify, wait
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as Transport
import numpy as np
import pytest
from rclpy.time import Time
from test_simulation import isolated, launch  # noqa: F401  复用隔离域 fixture

pytestmark = pytest.mark.usefixtures("isolated")


def world_control(node, request):
    cmd = ['gz', 'service', '-s', '/world/empty_world/control', '--reqtype',
           'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean', '--timeout', '4000',
           '--req', request]
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True) as proc:
        try:
            wait(node, lambda: proc.poll() is not None, '世界控制', 8)
            assert proc.returncode == 0 and 'data: true' in proc.stdout.read()
        finally:
            if proc.poll() is None:
                proc.kill()


def ready(node, proc, log):
    def started():
        assert proc.poll() is None, log.read_text()[-1200:]
        return 'ready, initial=True' in log.read_text()
    wait(node, started, '启动控制器', 85)
    assert 'joint_bridge' not in node.get_node_names()


def stationary(node, world):
    gz = Transport()
    rows = []
    topic = f'/world/{world}/pose/info'

    def poses(msg):
        robots = [p for p in msg.pose if p.name.startswith('embodied_bot')]
        rows.append([(r.name, r.position.x, r.position.y, r.position.z,
                      r.orientation.z) for r in robots])

    assert gz.subscribe(Pose_V, topic, poses)
    try:
        verify(node)
        wait(node, lambda: rows and node.q and node.odom, '真值与反馈')
        owners = {topic: sorted(i.node_name for i in node.get_publishers_info_by_topic(topic))
                  for topic in ['/joint_states', '/clock', '/tf', '/tf_static', '/odom']}
        assert owners == {'/joint_states': ['joint_state_broadcaster'], '/clock': ['clock_bridge'],
                          '/tf': ['base_controller', 'robot_state_publisher'],
                          '/tf_static': ['robot_state_publisher'], '/odom': ['base_controller']}
        first = node.now()
        wait(node, lambda: node.now() > first + 1.2, '静止观察')
        assert all(len(row) == 1 and row[0][0] == 'embodied_bot' for row in rows)
        peak = np.max(abs(np.array([row[0][1:] for row in rows])), axis=0)
        assert max(peak) < 0.005 and max(map(abs, node.q.values())) < 0.01
        assert node.tf.can_transform('odom', 'tool0', Time())
        assert node.tf.can_transform('base_footprint', 'base_link', Time())
        rates = [sum(r[0] > first for r in samples)/(node.now()-first)
                 for samples in (node.wheels, node.odom)]
        print(world, 'stationary peak', peak, 'Hz', rates)
        assert 85 < rates[0] < 110 and 40 < rates[1] < 56
    finally:
        gz.unsubscribe(topic)


def run_base(m):
    for v, w in BASE:
        start, last = m.drive(v, w, 3.)
        rows = list(m.world)
        # 选取两路共有的时间区间，在各自起始位姿下比较；最大配对偏差 25 ms。
        odom = [r for r in m.odom if start <= r[0] <= rows[-1][0]]
        rows = [r for r in rows if odom[0][0] <= r[0] <= odom[-1][0]]
        assert max(abs(rows[i][0] - odom[i][0]) for i in (0, -1)) < 0.025
        truth, estimate = delta(rows), delta(odom)
        wheels = np.median([r[1:] for r in m.wheels if start+1 < r[0] < last], axis=0)
        ideal = [(v-w*0.21)/0.075]*2 + [(v+w*0.21)/0.075]*2
        print('base', v, w, 'duration', last-start+0.05, 'truth', truth, 'odom', estimate,
              'error', np.subtract(estimate, truth), 'wheels', wheels)
        np.testing.assert_allclose(wheels, ideal, atol=0.12)
        assert np.isfinite(truth + estimate).all()
        if v:
            assert math.copysign(1, v)*truth[0] > 0.2
        if w:
            assert math.copysign(1, w)*truth[2] > 0.35
        else:
            assert abs(truth[1]) < 0.03
        brake(m, last, False)
    for v, w in [(0.6, 0.), (0., -1.)]:
        start, last = m.drive(v, w, 1.4, drop=True)
        limited = np.array([r[1:] for r in m.limited if start < r[0] <= last])
        np.testing.assert_allclose(np.max(abs(limited), axis=0),
                                   [0.3, 0.] if v else [0., 0.6], atol=0.001)
        brake(m, last, True)


def brake(m, last, drop):
    # 等限速目标与差分窗口的尾部也积满半秒，避免首个静止样本即结束采集。
    m.duration(0.25)
    # 限速后的指令、轮速与车身差分分别找首次持续到末尾的静止窗口。
    limited = [r for r in m.limited if r[0] >= last]
    wheels = [r for r in m.wheels if r[0] >= last]
    rows = [r for r in list(m.world) if r[0] >= last]
    speed = []
    j = 0
    for i, p in enumerate(rows):
        while rows[j][0] + 0.1 < p[0]:
            j += 1
        dt = p[0] - rows[j][0]
        if dt >= 0.08:
            x, y, a = delta(rows[j:i+1])
            speed.append((p[0], math.hypot(x, y)/dt, abs(a)/dt))

    def settled(seq, check):
        bad = [i for i, row in enumerate(seq) if not check(row)]
        t = seq[max(bad, default=-1)+1][0]
        assert seq[-1][0] - t >= 0.5
        return t - last

    zero = settled(limited, lambda r: max(map(abs, r[1:])) < 1e-5)
    stopped = settled(wheels, lambda r: max(map(abs, r[1:])) < 0.1)
    actual = settled(speed, lambda r: r[1] < 0.02 and r[2] < 0.05)
    print('brake', 'drop' if drop else 'normal', 'last', last,
          'limited/wheels/world', zero, stopped, actual)
    assert max(zero, stopped, actual) < (1.5 if drop else 0.9)
    if drop:
        assert min(zero, stopped, actual) > 0.9
        peak = max(map(abs, limited[0][1:]))
        assert peak > 0.2
        onset = next(r[0] for r in limited if max(map(abs, r[1:])) < peak - 1e-4)
        print('timeout to first deceleration', onset - last)
        assert 0.48 <= onset - last <= 0.54


def run_arm(m):
    small = list(m.angles())
    small[0] += 0.15
    m.move(small)
    m.move(STOWED)
    origin = m.tool()
    m.move(READY)
    assert math.dist(m.tool(), origin) > 0.1
    initial = m.angles()
    peak = 0.
    end = m.now() + 2.
    while m.now() < end:
        m.duration(0.05)
        peak = max(peak, math.dist(initial, m.angles()))
    print('arm hold 2s drift rad', peak)
    assert peak < 0.05
    m.move(STOWED, READY, STOWED)
    goal, _ = trajectory(m.angles(), [READY])
    m.begin(m.arm, goal)
    m.duration(0.9)
    m.cancel()
    at_cancel = m.angles()
    m.duration(0.6)
    print('cancel', at_cancel, 'after', m.angles())
    assert math.dist(at_cancel, STOWED) > 0.08
    assert math.dist(m.angles(), READY) > 0.3 and math.dist(at_cancel, m.angles()) < 0.08
    m.move(STOWED)
    # 绕过本地校验，仅在隔离仿真发送一个缺失关节的无效目标。
    goal.trajectory.joint_names[-1] = 'unknown_joint'
    response = m.arm.send_goal_async(goal)
    m.until(response.done, '非法 Goal 响应')
    assert not response.result().accepted
    print('invalid arm goal rejected by controller')


def run_actions(m):
    run_arm(m)
    for i in range(3):
        print('grip cycle', i + 1, [m.fingers(w) for w in (0.06, 0.03, 0., 0.06)])
    m.fingers(0.)
    for i in range(3):
        before = m.world[-1]
        m.run('combined')
        move = delta([before, m.world[-1]])
        print('combined', i+1, m.steps, move, m.angles())
        assert m.steps == ['收纳', '短距离移动并确认停车', '准备', '打开', '闭合', '收回']
        assert 0.15 < move[0] < 0.24 and abs(move[1]) < 0.025
        assert math.dist(m.angles(), STOWED) < 0.05 and abs(m.opening[1]) < 0.003


def test_motion():
    with launch('empty_world', 'use_control:=true',
                expected_error="Incoming joint unknown_joint doesn't match") as (proc, log):
        m = Demo()
        try:
            ready(m, proc, log)
            stationary(m, 'empty_world')
            m.connect()
            m.stop()
            contact_topic = '/world/empty_world/model/ground/link/floor/sensor/floor_contacts/contact'
            touched = set()

            def floor(msg):
                for contact in msg.contact:
                    if contact.collision2.name.startswith('embodied_bot::'):
                        touched.add(contact.collision2.name.split('::')[1])

            assert m.gz.subscribe(Contacts, contact_topic, floor)
            try:
                run_base(m)
                run_actions(m)
                assert touched == {f'{end}_{side}_wheel_link' for end in ('front', 'rear')
                                   for side in ('left', 'right')}
                assert not m.fault
            finally:
                m.gz.unsubscribe(contact_topic)
        finally:
            m.close()


def executable(name):
    from ament_index_python.packages import get_package_prefix
    return get_package_prefix('embodied_control') + '/lib/embodied_control/' + name


def keyboard(m, *, interrupt=False):
    # 伪终端真正执行键盘入口，保留从机终端属性以检查退出后的恢复。
    from geometry_msgs.msg import TwistStamped
    from pathlib import Path
    messages = []
    sub = None
    master, slave = pty.openpty()
    original = termios.tcgetattr(slave)
    log = Path('keyboard.log')
    with log.open('w') as out:
        keys = subprocess.Popen([executable('keyboard')], stdin=slave,
                                stdout=out, stderr=out, start_new_session=True)
        try:
            wait(m, lambda: 'W/S' in log.read_text() or keys.poll() is not None, '键盘连接', 22)
            assert keys.poll() is None, log.read_text()[-900:]
            sub = m.create_subscription(TwistStamped, '/cmd_vel', lambda msg: messages.append(
                (stamp(msg), msg.twist.linear.x, msg.twist.angular.z)), 10)
            wait(m, lambda: sub.get_publisher_count() == 1, '键盘速度发布者')
            duplicate = subprocess.run([executable('control_demo'), '--ros-args',
                                        '-p', 'scenario:=base'], capture_output=True,
                                       text=True, timeout=10)
            assert duplicate.returncode != 0 and '已在运行' in duplicate.stderr
            assert not messages
            for key, index, direction in [(b'w', 1, 1), (b's', 1, -1), (b'a', 2, 1), (b'd', 2, -1)]:
                before = len(messages)
                os.write(master, key)
                wait(m, lambda: len(messages) > before and messages[-1][index]*direction > 0,
                     f'键盘 {key}', 2)
                if key != b's':
                    os.write(master, b' ')
                wait(m, lambda: messages[-1][1:] == (0., 0.), '空格或续租超时', 2)
                assert messages[-1][0] - messages[before][0] < 0.4
            os.write(master, b'w')
            wait(m, lambda: messages[-1][1] > 0, '键盘退出前启动')
            if interrupt:
                keys.send_signal(signal.SIGINT)
            else:
                os.write(master, b'q')
            wait(m, lambda: keys.poll() is not None and messages[-1][1:] == (0., 0.), '退出清零')
            assert keys.returncode == 0 and termios.tcgetattr(slave) == original
            print('PTY keys + lease + exclusive', 'SIGINT' if interrupt else 'Q', messages[-4:])
        finally:
            if keys.poll() is None:
                keys.kill()
                keys.wait(timeout=3)
            if sub is not None:
                m.destroy_subscription(sub)
            os.close(master)
            os.close(slave)


def unavailable(m):
    """在没有其他命令客户端时停用机械臂，组合客户端必须在第一步前退出。"""
    from geometry_msgs.msg import TwistStamped
    client = m.create_client(SwitchController, '/controller_manager/switch_controller')
    wait(m, client.service_is_ready, '切换服务')
    req = SwitchController.Request()
    req.deactivate_controllers = ['arm_controller']
    req.strictness = req.STRICT
    req.timeout.sec = 3
    future = client.call_async(req)
    wait(m, future.done, '停用机械臂控制器')
    assert future.result().ok
    messages = []
    sub = m.create_subscription(TwistStamped, '/cmd_vel', messages.append, 10)
    proc = subprocess.Popen([executable('control_demo'), '--ros-args', '-p', 'scenario:=combined'],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        wait(m, lambda: proc.poll() is not None, '组合失败保护', 18)
        output = proc.stdout.read()
        print('inactive -> combined', proc.returncode, output[-250:])
        assert proc.returncode != 0 and '资源认领异常' in output and '已完成 []' in output
        assert not messages and '开始 ' not in output
        assert max(map(abs, m.wheels[-1][1:])) < 0.1
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=3)
        m.destroy_subscription(sub)
        m.destroy_client(client)


def test_pause_reset():
    with launch('empty_world', 'use_control:=true', 'paused:=true') as (proc, log):
        m = Demo()
        try:
            ready(m, proc, log)
            wait(m, lambda: m.now() > 0, '暂停时钟')
            before = m.now()
            end = time.monotonic() + 0.6
            wait(m, lambda: time.monotonic() > end, '暂停窗口')
            assert m.now() == before and proc.poll() is None
            world_control(m, 'pause: false')
            stationary(m, 'empty_world')
            for interrupt in (False, True):
                keyboard(m, interrupt=interrupt)
                wait(m, lambda: m.count_publishers('/cmd_vel') == 0, '键盘释放')
            m.connect()
            m.stop()
            # 让真实发送端在运动中收到暂停。控制调用在另一个进程中，主线程持续 spin。
            m.send(0.15, 0.)
            m.duration(0.1)
            m.send(0.15, 0.)
            world_control(m, 'pause: true')
            wait(m, lambda: not m.fresh(), '反馈失效', 4)
            halted = m.now()
            m.send()
            world_control(m, 'pause: false')
            wait(m, lambda: m.fresh() and m.now() > halted + 1.2, '恢复')
            assert m.stopped(halted)
            ramp = [abs(r[1]) for r in m.limited if halted + 0.03 <= r[0] < halted+1.]
            assert ramp and max(np.diff(ramp)) < 1e-4
            print('pause/resume braking', halted, ramp[0], ramp[-1])
            m.send(0.15, 0.)
            m.duration(0.12)
            assert m.wheels[-1][1] > 0.1
            world_control(m, 'pause: true, reset: {all: true}')
            wait(m, lambda: proc.poll() is not None, '受控重置退出', 24)
            assert 'Controlled reset' in log.read_text() and proc.returncode == 0
        finally:
            m.close()


@pytest.mark.parametrize('world', ['empty_world', 'indoor_room', 'manipulation_lab'])
def test_controlled_world(world):
    with launch(world, 'use_control:=true') as (proc, log):
        m = Demo()
        try:
            ready(m, proc, log)
            stationary(m, world)
            if world == 'empty_world':
                unavailable(m)
        finally:
            m.close()
