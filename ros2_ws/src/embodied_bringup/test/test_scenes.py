"""仅在测试自行启动的世界内插入静态标靶，独立使用 Gazebo 根位姿做几何判据。"""
from collections import defaultdict
from contextlib import contextmanager
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus as D
from embodied_interfaces.msg import RobotState
from embodied_tools.sensor_checks import STREAMS, depth_view, depth_stats, inspect
from embodied_tools.system_health_monitor import seconds
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node as Transport
import numpy as np
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


@contextmanager
def process(cmd, log, *, planning=False):
    with log.open('w') as out:
        child = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield child
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=25)
                os.killpg(child.pid, 0)
            except ProcessLookupError:
                pass
            else:
                pytest.fail('残留子进程')
            finally:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                child.wait(timeout=3)
    text = log.read_text()
    if planning:
        # Jazzy 只规划模式仍初始化两个空插件。仅允许这两条固定诊断，其他错误照常失败。
        expected = ('No 3D sensor plugin(s) defined for octomap updates',
                    'No controller_names specified.')
        text = '\n'.join(line for line in text.splitlines() if not (
            line.startswith('[move_group-') and line.endswith(expected)))
    assert child.returncode == 0 and '[ERROR]' not in text and 'Traceback' not in text, text[-2000:]


class Probe:
    def __init__(self, world, size):
        self.node = rclpy.create_node('geometry_probe')
        self.size = size
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.gz = Transport()
        self.prefix = '/world/' + world
        self.pose = self.state = None
        self.data = {}
        self.times = defaultdict(list)
        self.health = {}
        assert self.gz.subscribe(Pose_V, self.prefix + '/pose/info', self.poses)
        for k, (topic, kind, _, _) in STREAMS.items():
            self.node.create_subscription(kind, topic, lambda m, key=k: self.read(key, m),
                                          5 if k in ('rgb', 'depth') else qos)
        self.node.create_subscription(RobotState, '/robot/state', self.robot, 5)
        self.node.create_subscription(DiagnosticArray, '/diagnostics', self.diagnostics, 5)

    def poses(self, m):
        for p in m.pose:
            if p.name == 'embodied_bot':
                self.pose = p

    def robot(self, m):
        self.state = m

    def diagnostics(self, m):
        for s in m.status:
            self.health[s.name] = s.message

    def read(self, key, m):
        reason, _ = inspect(key, m, self.size)
        assert not reason, (key, reason)
        self.data[key] = m
        self.times[key].append(seconds(m.header.stamp))

    def wait(self, condition, label, timeout=30):
        end = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < end, (label, self.health, list(self.data))
            rclpy.spin_once(self.node, timeout_sec=.1)

    def ready(self):
        self.wait(lambda: self.pose and self.state and self.health.get('embodiedos/sensors') == 'ok'
                  and len(self.data) == 5 and self.state.joints_valid, '传感器就绪', 90)
        assert not self.state.enabled
        assert self.node.count_publishers('/clock') == 1
        assert self.node.count_publishers('/tf_static') == 1
        for key, (topic, _, frame, _) in STREAMS.items():
            assert self.node.count_publishers(topic) == 1
            self.wait(lambda: self.buffer.can_transform(
                'base_footprint', frame, Time.from_msg(self.data[key].header.stamp)), frame)

    def measure(self, interval=10):
        self.times.clear()
        start = time.monotonic()
        self.wait(lambda: len(self.times) == 5 and all(t[-1] - t[0] >= interval
                  for t in self.times.values()), '测量窗口', 120)
        print('wall', time.monotonic() - start, flush=True)
        for k, t in self.times.items():
            rate = (len(t) - 1) / (t[-1] - t[0])
            print(k, len(t), t[-1] - t[0], rate, max(np.diff(t)), flush=True)
            assert min(np.diff(t)) > 0 and rate >= .9 * STREAMS[k][3]
        a, b, c = [set(self.times[k]) for k in ('rgb', 'depth', 'info')]
        print('exact', len(a & b), len(a - b), len(b - a), len(a & b & c))
        assert len(a & b & c) >= .9 * max(len(a), len(b))
        print('depth', depth_stats(depth_view(self.data['depth'])),
              'scan', inspect('scan', self.data['scan'], self.size)[1], flush=True)

    def request(self, service, msg):
        ok, response = self.gz.request(self.prefix + '/' + service, msg, type(msg), Boolean, 4000)
        assert ok and response.data

    def close(self):
        self.gz.unsubscribe(self.prefix + '/pose/info')
        self.node.destroy_node()


def planes(p):
    # 空场景前向为门洞。左侧 90° 到北墙，右侧 -45° 先交木箱西面。
    # 正面使用测试靶。先限制实际根位姿，保证下式中忽略的微小转角远小于 3 cm。
    pose = p.pose
    assert math.dist([pose.orientation.x, pose.orientation.y, pose.orientation.z], [0] * 3) < .001
    x, y = pose.position.x, pose.position.y
    assert abs(x) + abs(y) < .005
    scan = p.data['scan'].ranges
    for angle, expected in [(90, 2.45 - y), (-45, (1.15 - x - .162) * math.sqrt(2))]:
        print('ray', angle, expected, scan[180 + angle])
        assert abs(scan[180 + angle] - expected) < .03
    assert math.isinf(scan[180])
    for index, center in enumerate((2., 1.2)):
        # 宽 0.50、高 0.44，向左偏 0.1；近面在中心前 5 cm。
        xml = f"""<sdf version="1.10"><model name="panel{index}"><static>true</static>
        <pose>{center} 0.1 0.22 0 0 0</pose><link name="panel"><visual name="red">
        <geometry><box><size>0.1 0.5 0.44</size></box></geometry>
        <material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material>
        </visual></link></model></sdf>"""
        p.request('create', EntityFactory(sdf=xml))
        z = center - .05 - x - .28
        laser = center - .05 - x - .162
        start = p.times['scan'][-1]
        p.wait(lambda: p.times['scan'][-1] > start + 1 and p.times['depth'][-1] > start + 1
               and p.times['rgb'][-1] > start + 1, '新场景采样')
        rgb = np.frombuffer(p.data['rgb'].data, 'u1').reshape(480, 640, 3)
        depth = depth_view(p.data['depth'])
        roi = depth[235:246, 315:326]
        mid = np.median(roi)
        front = p.data['scan'].ranges[180]
        print('surface', z, mid, abs(z - mid), np.isfinite(roi).mean(), 'ray', laser, front,
              'pixel', rgb[240, 320], flush=True)
        assert np.isfinite(roi).mean() > .95 and abs(z - mid) < .03 and abs(front - laser) < .03
        # 左上边界同时验证左右、上下、投影尺度和 RGB/深度配准。
        f = p.data['info'].k[0]
        u, v = 320 - f * (.35 - y) / z, 240 - f * (.44 - .121 - pose.position.z) / z
        red = (rgb[:, :, 0] > 80) & (rgb[:, :, 1] < 30)
        for mask in (red, abs(depth - z) < .01):
            edges = [np.flatnonzero(mask[240])[0], np.flatnonzero(mask[:, 320])[0]]
            print('projected', u, v, edges)
            np.testing.assert_allclose(edges, [u, v], atol=3)


def faults(p):
    """只中断第二个观察者的输入。真实底层和主监控持续接收原始采样。"""
    from sensor_msgs.msg import Image, LaserScan
    reports = {}
    mode = 'ok'
    frozen = None
    scan = p.node.create_publisher(LaserScan, '/test/scan', qos)
    depth = p.node.create_publisher(Image, '/test/depth', 5)

    def forward(msg):
        if mode == 'stale':
            return
        if mode == 'wrong_frame':
            msg.header.frame_id = 'bad'
        scan.publish(frozen if mode == 'duplicate' else msg)

    def forward_depth(msg):
        if mode == 'invalid_depth':
            msg.data = bytes(len(msg.data))
        depth.publish(msg)

    def summary(msg):
        reports.update({s.name.split('/')[-1]: s for s in msg.status})

    p.node.create_subscription(LaserScan, '/scan', forward, qos)
    p.node.create_subscription(Image, '/camera/depth/image_raw', forward_depth, 5)
    p.node.create_subscription(DiagnosticArray, '/test/reports', summary, 5)
    # 直接管理节点进程。对 ros2 run 包装器单发 SIGINT 不会转交给子进程。
    executable = Path(get_package_prefix('embodied_tools')) / 'lib/embodied_tools/sensor_monitor'
    cmd = [str(executable), '--ros-args',
           '-p', 'use_sim_time:=true', '-r', '__node:=private_monitor', '-r', '/scan:=/test/scan',
           '-r', '/camera/depth/image_raw:=/test/depth',
           '-r', '/embodiedos/monitoring/sensors:=/test/reports']
    with process(cmd, Path('fault.log')):
        # DDS 新端点建立时各路首帧不同。先让私有观察者填满五仿真秒的频率窗口。
        p.wait(lambda: 'sensors' in reports and reports['sensors'].level == D.OK, '隔离首帧')
        start = p.times['imu'][-1]
        p.wait(lambda: p.times['imu'][-1] >= start + 5 and reports['sensors'].level == D.OK,
               '隔离监控稳态')
        for fault in ('stale', 'wrong_frame', 'duplicate', 'invalid_depth'):
            key = 'depth' if fault == 'invalid_depth' else 'scan'
            frozen = p.data['scan']
            last = p.times['imu'][-1]
            mode = fault
            p.wait(lambda: reports[key].message == fault, fault, 10)
            assert p.times['imu'][-1] > last and reports['imu'].level == D.OK
            assert reports[key].level == (D.STALE if fault == 'stale' else D.ERROR)
            mode = 'ok'
            p.wait(lambda: reports['sensors'].level == D.OK, '等待多帧恢复', 12)
            fields = {v.key: v.value for v in reports[key].values}
            assert int(fields['streak']) >= 3 and int(fields['recoveries']) > 0
            print('fault recovered', fault, fields['recoveries'], flush=True)


@pytest.mark.parametrize('world', ['indoor_room', 'manipulation_lab'])
def test_scene(world, tmp_path, monkeypatch):
    controlled = world == 'indoor_room'
    size = (640, 480) if controlled else (320, 240)
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('GZ_PARTITION', 'sensors_' + uuid.uuid4().hex)
    monkeypatch.setenv('ROS_DOMAIN_ID', str(150 + os.getpid() % 30))
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    cmd = ['ros2', 'launch', 'embodied_bringup', 'bringup.launch.py', 'world:=' + world,
           'use_control:=' + str(controlled).lower(), 'resolution:=%dx%d' % size]
    with process(cmd, Path('scene.log')):
        rclpy.init()
        p = Probe(world, size)
        try:
            p.ready()
            p.measure()
            assert p.state.odom_valid == controlled
            assert p.node.count_publishers('/odom') == int(controlled)
            assert p.node.count_publishers('/joint_states') == 1
            if controlled:
                # Task 07 严格限定 empty_world。室内应有控制器，但拒绝获得许可。
                p.wait(lambda: p.state.controllers_ready and p.state.health_valid
                       and p.state.reason == 'SIMULATION_UNVERIFIED', '只读室内控制状态')
                stamp = Time.from_msg(p.data['scan'].header.stamp)
                p.wait(lambda: p.buffer.can_transform('odom', 'lidar_link', stamp), '采样时刻 TF')
                planes(p)
                faults(p)
                # 小型 CI 录制也走实际渲染和服务端。退出整个仿真后另起域核对。
                run = ['ros2', 'run', 'embodied_bringup', 'observation_bag']
                with process(run + ['record', 'bags', '--seconds', '12'], Path('record.log')) as child:
                    p.wait(lambda: child.poll() is not None, '自动结束录制', 60)
            else:
                p.request('control', WorldControl(pause=True))
                p.wait(lambda: p.health.get('embodiedos/sensors/scan') in
                       ('clock_missing', 'clock_not_advancing'), '暂停诊断')
                control = WorldControl(pause=True)
                control.reset.all = True
                before = p.times['imu'][-1]
                p.request('control', control)
                p.wait(lambda: p.state and seconds(p.state.header.stamp) < before, '回退')
                p.wait(lambda: 'ready, initial=False' in Path('scene.log').read_text(), '实体重建')
                # reset 会重建 Gazebo 服务，使用新发现的服务端发恢复请求。
                result = subprocess.run(['gz', 'service', '-s', p.prefix + '/control',
                                         '--reqtype', 'gz.msgs.WorldControl', '--reptype',
                                         'gz.msgs.Boolean', '--timeout', '4000',
                                         '--req', 'pause: false'],
                                        check=True, capture_output=True, text=True, timeout=10)
                assert 'data: true' in result.stdout
                p.wait(lambda: p.times['imu'][-1] < before and
                       p.health.get('embodiedos/sensors') == 'ok', '重置后重建')
        finally:
            p.close()
            rclpy.shutdown()

    if controlled:
        monkeypatch.setenv('ROS_DOMAIN_ID', str(180 + os.getpid() % 20))
        bag, = Path('bags').glob('embodied_*')
        with process(run + ['play', str(bag), '--rate', '.5'], Path('play.log')) as child:
            child.wait(timeout=100)
        assert 'PASS' in Path('play.log').read_text()
