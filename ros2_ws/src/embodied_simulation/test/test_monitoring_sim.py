"""真实 Gazebo 观察实验。手动客户端与四个演示只在本测试创建的空场串行执行。"""

from contextlib import contextmanager
import os
from pathlib import Path
import pty
import signal
import subprocess
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus as D
from embodied_control.client import stamp
from embodied_control.manager import verify, wait
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.parameter_client import AsyncParameterClient
from sensor_msgs.msg import JointState
from test_control import executable, ready, world_control
from test_simulation import isolated, launch  # noqa: F401

pytestmark = pytest.mark.usefixtures('isolated')
MONITOR = ['ros2', 'launch', 'embodied_tools', 'monitoring.launch.py']
RELAY = ['/usr/bin/python3', str(Path(__file__).with_name('odom_relay.py'))]


@contextmanager
def process(name, args, stdin=None):
    path = Path(name + '.log')
    with path.open('w') as log:
        proc = subprocess.Popen(args, stdout=log, stderr=log, stdin=stdin, start_new_session=True)
        try:
            yield proc
        except BaseException:
            print(path.read_text()[-900:])
            raise
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=12)
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                pass
            else:
                pytest.fail(f'{name} 子进程未释放')
            finally:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=3)
        assert proc.returncode == 0 and 'Traceback' not in path.read_text(), path.read_text()[-900:]


class Probe:
    def __init__(self):
        self.node = rclpy.create_node('monitor_probe')
        self.history = []
        self.items = {}
        self.counts = [0, 0, 0]
        self.node.create_subscription(DiagnosticArray, '/diagnostics', self.collect, 10)
        sources = [(JointState, '/joint_states'), (Odometry, '/odom'),
                   (DiagnosticArray, '/embodiedos/monitoring/components')]
        for i, (msg, topic) in enumerate(sources):
            self.node.create_subscription(msg, topic, lambda m, i=i: self.count(i), 10)

    def count(self, i):
        self.counts[i] += 1

    def collect(self, msg):
        current = {s.name.removeprefix('embodiedos/'): s for s in msg.status
                   if s.name.startswith('embodiedos/')}
        if 'system' not in current:
            return
        if current['clock'].message == 'reset':
            print('reset', stamp(msg), current['system'].message, flush=True)
        self.items = current
        self.history.append((time.monotonic(), stamp(msg), current))

    def until(self, condition, label, seconds=12):
        wait(self.node, condition, label, seconds)

    def duration(self, seconds):
        end = time.monotonic() + seconds
        self.until(lambda: time.monotonic() >= end, '采样', seconds + 3)

    def reason(self, key, reason, timeout=12):
        self.until(lambda: key in self.items and self.items[key].message == reason,
                   key + '=' + reason, timeout)
        self.record(key)

    def record(self, key):
        wall, sim, items = self.history[-1]
        print('sample', round(wall - self.history[0][0], 3), round(sim, 4),
              key, items[key].message, 'system', items['system'].message,
              'base', items['base'].message, self.field('base', 'age_s'),
              'wheels', items['wheels'].message, 'tf', items['tf'].message, flush=True)

    def field(self, key, name):
        return values(self.items[key]).get(name, '-')


def values(entry):
    return {p.key: p.value for p in entry.values}


@pytest.fixture
def probe():
    p = Probe()
    try:
        yield p
    finally:
        p.node.destroy_node()


def soak(p):
    start = time.monotonic()
    counts, index = p.counts.copy(), len(p.history)
    p.duration(60.)
    elapsed = time.monotonic() - start
    rows = p.history[index:]
    hz = [(b-a) / elapsed for a, b in zip(counts, p.counts)] + [len(rows) / elapsed]
    faults = [s['system'].message for _, _, s in rows if s['system'].level != D.OK]
    print('soak', elapsed, 'joint odom components summary Hz', hz, 'faults', faults, flush=True)
    assert not faults and 1.8 < hz[-1] < 2.2 and 4.5 < hz[2] < 5.5
    assert hz[0] > 10 and hz[1] > 5
    assert p.field('base', 'motion') == 'stationary'
    assert float(p.field('wheels', 'max_abs_rad_s')) < 0.1
    assert p.node.count_publishers('/cmd_vel') == 0


def keyboard(p):
    master, slave = pty.openpty()
    try:
        with process('keys', [executable('keyboard')], stdin=slave) as keys:
            p.until(lambda: 'W/S' in Path('keys.log').read_text(), '键盘就绪', 22)
            end = time.monotonic() + 1.4
            while time.monotonic() < end:
                os.write(master, b'w')
                p.duration(0.08)
            print('keys moving', p.field('base', 'linear_m_s'),
                  p.field('wheels', 'max_abs_rad_s'), flush=True)
            assert p.field('base', 'motion') == 'moving'
            assert float(p.field('wheels', 'max_abs_rad_s')) > 0.1
            os.write(master, b' ')
            p.until(lambda: p.field('base', 'motion') == 'stationary', '停车')
            assert float(p.field('wheels', 'max_abs_rad_s')) < 0.1
            os.write(master, b'q')
            p.until(lambda: keys.poll() is not None, '键盘退出')
    finally:
        os.close(master)
        os.close(slave)


def demos(p):
    for scenario in ('base', 'arm', 'gripper', 'combined'):
        index = len(p.history) - 1
        with process(scenario, [executable('control_demo'), '--ros-args',
                                '-p', 'scenario:=' + scenario]) as proc:
            p.until(lambda: proc.poll() is not None, scenario, 110)
        rows = [s for _, _, s in p.history[index:]]
        assert all(s['system'].level == D.OK for s in rows)
        speed = max(abs(float(values(s['base'])['linear_m_s'])) for s in rows)
        arm = [float(values(s['arm'])['arm_joint_2.rad']) for s in rows]
        finger = [float(values(s['gripper'])['left_finger_joint.m']) for s in rows]
        tools = {values(s['tf'])['tool0_xyz_m'] for s in rows}
        cameras = {values(s['tf'])['camera_optical_frame_xyz_m'] for s in rows}
        print('demo', scenario, 'peak m/s', speed, 'arm', min(arm), max(arm),
              'finger', min(finger), max(finger), 'tool poses', len(tools), cameras, flush=True)
        assert len(cameras) == 1
        if scenario in ('base', 'combined'):
            assert speed > 0.08
        if scenario in ('arm', 'combined'):
            assert max(arm) - min(arm) > 0.5 and len(tools) > 2
        if scenario in ('gripper', 'combined'):
            assert max(finger) - min(finger) > 0.01


def set_simulation_rate(p, factor: float) -> None:
    # 仅调整本测试空场的墙钟节奏。保持原有 1 ms 物理步长、控制周期和超时保护。
    args = ['gz', 'service', '-s', '/world/empty_world/set_physics',
            '--reqtype', 'gz.msgs.Physics', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '4000', '--req', f'real_time_factor: {factor}, max_step_size: 0.001']
    with subprocess.Popen(args, stdout=subprocess.PIPE, text=True) as proc:
        try:
            p.until(lambda: proc.poll() is not None, '调整测试空场实时因子', 8)
            assert proc.returncode == 0 and 'data: true' in proc.stdout.read()
        finally:
            if proc.poll() is None:
                proc.kill()
    # 服务成功只表示请求已接收。用之后的汇总时间戳核实仿真实际推进速率。
    start = len(p.history)
    p.until(lambda: len(p.history) >= start + 6, '采样仿真推进速率')
    wall, sim, _ = p.history[-5]
    rate = (p.history[-1][1] - sim) / (p.history[-1][0] - wall)
    print('real time factor requested/observed', factor, rate, flush=True)
    assert abs(rate - factor) < 0.1


def test_controlled_monitor(probe):
    p, n = probe, probe.node
    with launch('empty_world', 'use_control:=true') as (sim, log):
        ready(n, sim, log)
        verify(n)
        with process('summary', MONITOR + ['start_core:=false']):
            # 演示和稳态测量走实际部署的直连路径。转发器只参与断流实验，
            # 避免将测试进程自身的排队延迟算在正常的关节与里程计时间差里。
            with process('core', MONITOR + ['start_health:=false']):
                p.reason('system', 'ok', 25)
                assert p.field('base', 'source') == '/odom'
                assert p.field('base', 'motion') == 'stationary'
                keyboard(p)
                # 在负载波动的 WSL 上为三路反馈留出调度时间。自动演示结束后
                # 恢复默认速度，正常采样、断流、暂停与恢复均在原速下验证。
                set_simulation_rate(p, 0.5)
                demos(p)
                set_simulation_rate(p, 1.0)
                soak(p)
            p.reason('arm', 'component_missing', 6)
            assert p.items['system'].level == D.STALE
            args = MONITOR + ['start_health:=false', 'odom_topic:=/test/monitoring/odom']
            with process('core_restart', args):
                with process('relay', RELAY):
                    p.reason('system', 'ok', 18)
                    assert p.field('base', 'source') == '/test/monitoring/odom'
                    assert n.get_node_names().count('controller_manager') == 1
                    assert n.count_publishers('/cmd_vel') == 0
                    last = time.monotonic(), p.history[-1][1]
                p.reason('base', 'stale', 4)
                print('drop latency wall/sim', time.monotonic() - last[0],
                      p.history[-1][1] - last[1], flush=True)
                assert p.items['system'].level == D.STALE
                assert all(p.items[k].level == D.OK for k in
                           ('wheels', 'arm', 'gripper', 'tf', 'controllers'))
                before = time.monotonic(), p.history[-1][1]
                with process('relay_restart', RELAY):
                    p.reason('system', 'ok', 10)
                    print('restore latency wall/sim', time.monotonic() - before[0],
                          p.history[-1][1] - before[1], flush=True)
                    world_control(n, 'pause: true')
                    p.until(lambda: p.items['clock'].message in
                            ('clock_missing', 'clock_not_advancing'), '暂停时钟', 4)
                    p.record('clock')
                    start = len(p.history)
                    p.duration(2.1)
                    print('pause samples in 2.1 wall s', len(p.history) - start, flush=True)
                    assert len(p.history) - start >= 4
                    assert len({r[1] for r in p.history[start:]}) == 1
                    assert all(r[2]['arm'].level != D.ERROR for r in p.history[start:])
                    world_control(n, 'pause: false')
                    p.reason('system', 'ok')


@pytest.mark.parametrize('bridge', ['true', 'false'])
def test_passive_monitor(probe, bridge):
    p, n = probe, probe.node
    with launch('empty_world', 'bridge_joint_states:=' + bridge) as (sim, log):
        p.until(lambda: 'ready, initial=True' in log.read_text(), '被动仿真就绪', 45)
        args = ['mode:=passive', 'bridge_joint_states:=' + bridge, 'max_skew_s:=0.175']
        with process('passive', MONITOR + args):
            p.reason('system', 'ok', 20)
            params = AsyncParameterClient(n, '/robot_state_monitor')
            p.until(params.services_are_ready, '参数服务')
            result = params.get_parameters(['max_skew_s'])
            p.until(result.done, '读取启动覆盖值')
            assert result.result().values[0].double_value == 0.175
            assert p.items['base'].message == p.items['controllers'].message == 'not_applicable'
            assert p.items['wheels'].message == ('ok' if bridge == 'true' else 'disabled')
            if bridge == 'true':
                start = time.monotonic()
                world_control(n, 'pause: true, reset: {all: true}')
                p.until(lambda: any(row['clock'].message == 'reset'
                                    for _, _, row in p.history), '检测时钟回退')
                p.until(lambda: 'ready, initial=False' in log.read_text(), '重建', 35)
                print('rebuilt wall', time.monotonic() - start, flush=True)
                world_control(n, 'pause: false')
                p.reason('system', 'ok', 18)
                print('recovered wall', time.monotonic() - start, flush=True)
