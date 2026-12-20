"""串行运行真实 Harmonic 服务端。墙钟只负责超时，验收按仿真时间采样。"""

from contextlib import contextmanager
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_share_path
from google.protobuf import text_format
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.model_pb2 import Model
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node as Transport
import numpy as np
import pytest
import rclpy
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


LAUNCH = ['ros2', 'launch', 'embodied_simulation', 'simulation.launch.py', 'gui:=false']
BOT = 'embodied_bot'
JOINT_TOPIC = '/model/embodied_bot/joint_state'
WHEELS = {f'{end}_{side}_wheel' for end in ('front', 'rear') for side in ('left', 'right')}
LIMITS = {f'arm_joint_{i}': limit for i, limit in enumerate(
    [math.pi, math.pi / 2, 2.2, math.pi, math.pi / 2, math.pi], 1)}
FINGERS = ['left_finger_joint', 'right_finger_joint']
EXPECTED = set(LIMITS) | set(FINGERS) | {wheel + '_joint' for wheel in WHEELS}


@pytest.fixture(scope='module')
def isolated(tmp_path_factory):
    # 同一次测试多次重启保留相同隔离域，残留发布者才会被下一次启动检测到。
    with pytest.MonkeyPatch.context() as patch:
        patch.chdir(tmp_path_factory.mktemp('simulation'))
        patch.setenv('GZ_PARTITION', 'embodied_' + uuid.uuid4().hex)
        patch.setenv('ROS_DOMAIN_ID', str(20 + os.getpid() % 80))
        patch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        for key in ('DISPLAY', 'WAYLAND_DISPLAY', 'ROS_LOCALHOST_ONLY'):
            patch.delenv(key, raising=False)
        rclpy.init()
        yield
        rclpy.try_shutdown()


def cli(*args):
    return subprocess.run(args, capture_output=True, text=True, timeout=10, check=True).stdout


def test_invalid(isolated):
    for arg, diagnostic in [('world:=absent', 'absent'), ('spawn_z:=nan', 'finite')]:
        result = subprocess.run(LAUNCH + [arg], timeout=12, capture_output=True, text=True)
        assert result.returncode != 0 and diagnostic in result.stdout + result.stderr


def test_missing_world(isolated, tmp_path):
    # 临时索引只安装入口，让资源查找真实失败，原安装目录保持不变。
    package = 'embodied_simulation'
    index = tmp_path / 'share/ament_index/resource_index/packages'
    index.mkdir(parents=True)
    (index / package).touch()
    share = tmp_path / 'share' / package
    share.mkdir()
    entry = 'simulation.launch.py'
    (share / entry).symlink_to(get_package_share_path(package) / 'launch' / entry)
    env = dict(os.environ, AMENT_PREFIX_PATH=str(tmp_path) + ':' + os.environ['AMENT_PREFIX_PATH'])
    result = subprocess.run(LAUNCH, env=env, capture_output=True, text=True, timeout=12)
    assert result.returncode != 0 and 'empty_world.sdf' in result.stdout + result.stderr


@contextmanager
def launch(world, *args, expected_error=None):
    log = Path(world + '.log')
    with log.open('w') as stream:
        proc = subprocess.Popen(LAUNCH + [f'world:={world}', *args], stdout=stream,
                                stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield proc, log
        except BaseException:
            print(log.read_text()[-2200:])
            raise
        finally:
            # SIGINT 先交给 launch 关闭子进程。超时只处理本次创建的进程组。
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=12)
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                pass
            else:
                pytest.fail('launch left child processes')
            finally:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=3)
    assert proc.returncode == 0
    errors = [line for line in log.read_text().splitlines()
              if ('[Err]' in line or '[ERROR]' in line or 'Traceback' in line)
              and not ('right_finger_joint' in line and 'mimic constraint' in line)]
    if expected_error is not None:
        # 负测只允许出现预期的单条拒绝日志，其余错误仍使测试失败。
        expected = [line for line in errors if expected_error in line]
        assert len(expected) == 1, errors[:3]
        errors.remove(expected[0])
    assert not errors, errors[:3]


def ros_ms(t):
    return t.sec * 1000 + t.nanosec // 1000000


def gz_ms(t):
    return t.sec * 1000 + t.nsec // 1000000


class Probe:
    """Gazebo 订阅回调运行在 Transport 线程，ROS 回调由 wait 在主线程驱动。"""

    def __init__(self, world, bridge):
        self.world = world
        self.prefix = f'/world/{world}/'
        self.bridge = bridge
        self.gz = Transport()
        self.node = rclpy.create_node('physics_probe')
        self.pose = {}
        self.objects = {}
        self.contacts = {}
        self.raw = {}
        self.states = {}
        self.tf = {}
        self.static = {}
        self.clock = []
        self.stats = []
        self.failures = []
        self.finger_tf = {}
        self.subscriptions = {
            self.prefix + 'pose/info': (Pose_V, self.poses),
            self.prefix + 'stats': (WorldStatistics, self.statistics),
            JOINT_TOPIC: (Model, self.joints),
            self.prefix + 'model/ground/link/floor/sensor/floor_contacts/contact':
                (Contacts, self.floor),
        }
        for topic, (message, callback) in self.subscriptions.items():
            assert self.gz.subscribe(message, topic, callback)
        self.node.create_subscription(Clock, '/clock', lambda m: self.clock.append(ros_ms(m.clock)),
                                      qos_profile_sensor_data)
        self.node.create_subscription(JointState, '/joint_states', self.ros_joints, 50)
        self.node.create_subscription(TFMessage, '/tf', self.transforms, 50)
        self.node.create_subscription(
            TFMessage, '/tf_static', self.transforms,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def close(self):
        self.node.destroy_node()
        for topic in self.subscriptions:
            self.gz.unsubscribe(topic)

    def wait(self, condition, what, seconds=12):
        deadline = time.monotonic() + seconds
        while not condition():
            assert self.proc.poll() is None, f'launch exited during {what}'
            assert time.monotonic() < deadline, f'timeout {what}, stats={self.stats[-1:]}'
            rclpy.spin_once(self.node, timeout_sec=0.03)
        assert not self.failures, self.failures[:3]

    def wait_for_cleanup(self):
        deadline = time.monotonic() + 6
        while (self.node.count_publishers("/clock") or self.node.count_publishers("/joint_states")
               or self.prefix + "control" in self.gz.service_list()):
            assert time.monotonic() < deadline, "stale world or bridge"
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def statistics(self, msg):
        self.stats.append((gz_ms(msg.sim_time), msg.iterations, msg.paused))

    def poses(self, msg):
        t = gz_ms(msg.header.stamp)
        for p in msg.pose:
            if p.name == BOT:
                q = p.orientation
                roll = math.atan2(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y))
                pitch = math.asin(max(-1, min(1, 2*(q.w*q.y - q.z*q.x))))
                # 模型原点在轮底平面。按当前姿态将箱体中心偏移旋到世界系。
                height = p.position.z + 0.095 * (1 - 2*(q.x*q.x + q.y*q.y))
                self.pose[t] = (p.position.x, p.position.y, height,
                                math.degrees(roll), math.degrees(pitch))
            elif p.name in ('cube', 'cylinder'):
                self.objects.setdefault(p.name, {})[t] = (p.position.x, p.position.y, p.position.z)

    def floor(self, msg):
        names = {c.collision2.name.split('::')[1].removesuffix('_link')
                 for c in msg.contact if c.collision2.name.startswith(BOT + '::')}
        self.contacts[gz_ms(msg.header.stamp)] = names

    def joints(self, msg):
        t = gz_ms(msg.header.stamp)
        q = {j.name: j.axis1.position for j in msg.joint}
        if q.keys() != EXPECTED or not all(map(math.isfinite, q.values())):
            self.failures.append(('invalid Gazebo joints', t))
            return
        rates = [abs(j.axis1.velocity) for j in msg.joint]
        speed = max(rates)
        if not all(map(math.isfinite, rates)) or speed > 16:
            self.failures.append(('velocity', t, speed))
        if any(abs(q[key]) > limit + 0.001 for key, limit in LIMITS.items()):
            self.failures.append(('arm limit', t))
        if any(not -1e-5 <= q[key] <= 0.04001 for key in FINGERS):
            self.failures.append(('finger limit', t))
        self.raw[t] = (q['arm_joint_2'], q['arm_joint_3'], q['arm_joint_5'],
                       q[FINGERS[0]], q[FINGERS[1]], speed)

    def ros_joints(self, msg):
        t = ros_ms(msg.header.stamp)
        if set(msg.name) != EXPECTED or any(len(a) != len(EXPECTED) or not all(map(math.isfinite, a))
                                            for a in (msg.position, msg.velocity, msg.effort)):
            self.failures.append(('invalid JointState', t))
            return
        self.states[t] = msg.position[msg.name.index('arm_joint_2')]

    def transforms(self, msg):
        for edge in msg.transforms:
            if edge.header.frame_id in ('odom', 'map', 'world'):
                self.failures.append(('unexpected TF', edge.header.frame_id))
            if edge.child_frame_id in ('left_finger_link', 'right_finger_link'):
                stamp = ros_ms(edge.header.stamp)
                self.finger_tf.setdefault(stamp, {})[edge.child_frame_id] = edge.transform.translation.y
            if edge.child_frame_id == 'arm_link_2':
                # 该关节零位无额外旋转，绕局部 +Y。用同一毫秒的反馈比较。
                q = edge.transform.rotation
                self.tf[ros_ms(edge.header.stamp)] = 2 * math.atan2(q.y, q.w)
            if edge.child_frame_id in ('base_link', 'camera_link', 'camera_optical_frame'):
                self.static[edge.child_frame_id] = edge.transform.translation

    def control(self, request):
        result = cli('gz', 'service', '-s', self.prefix + 'control', '--reqtype',
                     'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
                     '--timeout', '4000', '--req', request)
        assert 'data: true' in result

    def robot(self):
        response = cli('gz', 'service', '-s', self.prefix + 'scene/info', '--reqtype',
                       'gz.msgs.Empty', '--reptype', 'gz.msgs.Scene', '--timeout', '4000',
                       '--req', '')
        models = text_format.Parse(response, Scene()).model
        robots = [m for m in models if m.name.startswith(BOT)]
        assert len(robots) == 1 and robots[0].name == BOT
        assert {link.name for link in robots[0].link} >= {w + '_link' for w in WHEELS}
        print(self.world, 'models', [m.name for m in models], 'robot id', robots[0].id)
        return robots[0]

    def topics(self):
        for topic, kind in [(self.prefix + 'clock', 'gz.msgs.Clock'), (JOINT_TOPIC, 'gz.msgs.Model')]:
            assert kind in cli('gz', 'topic', '-i', '-t', topic)
        # 新 CLI 的 DDS 图可能尚未发现节点。复用已在接收真实数据的探针，
        # 在单调截止时间内等服务与响应，仍检查话题类型、独占发布者及仿真时钟。
        params = AsyncParameterClient(self.node, '/robot_state_publisher')
        self.wait(params.services_are_ready, 'robot_state_publisher parameter services')
        future = params.get_parameters(['use_sim_time'])
        self.wait(future.done, 'use_sim_time response')
        assert future.result().values[0].bool_value
        topics = dict(self.node.get_topic_names_and_types())
        assert topics['/clock'] == ['rosgraph_msgs/msg/Clock']
        assert topics['/joint_states'] == ['sensor_msgs/msg/JointState']
        assert '/odom' not in topics
        for topic, owner in [('/clock', 'clock_bridge'), ('/joint_states', 'joint_bridge'),
                             ('/tf', 'robot_state_publisher'), ('/tf_static', 'robot_state_publisher')]:
            assert [p.node_name for p in self.node.get_publishers_info_by_topic(topic)] == [owner]

    def exercise(self, log, duration):
        self.wait(lambda: 'ready, initial=True' in log.read_text() and self.clock and self.stats,
                  'startup', 35)
        robot = self.robot()
        if not self.bridge:
            assert robot.pose.position.x == pytest.approx(0.4)
            assert robot.pose.orientation.z == pytest.approx(math.sin(0.35))
            self.wait(lambda: self.clock[-1] > 600 and self.raw, 'clock without joint bridge')
            assert not self.states and self.node.count_publishers('/joint_states') == 0
            return

        self.topics()
        self.wait(lambda: self.pose and self.raw and self.states and len(self.static) == 3,
                  'paused data')
        assert self.stats[-1][2] and self.clock[-1] == 0
        assert self.pose[0] == pytest.approx([0, 0, 0.098, 0, 0])
        assert self.static['base_link'].z == pytest.approx(0.095)
        assert self.static['camera_link'].x + self.static['camera_optical_frame'].x == pytest.approx(0.28)

        self.control('pause: false')
        self.wait(lambda: self.stats[-1][1] > 0 and self.clock[-1] > 0, 'start')
        before = self.clock[-1]
        start = time.monotonic()
        self.wait(lambda: self.clock[-1] >= before + duration * 1000
                  and self.stats[-1][1] >= duration * 1000, 'physics', duration * 3 + 8)
        elapsed = time.monotonic() - start
        sim = (self.clock[-1] - before) / 1000
        print(self.world, f'sim={sim:.3f} wall={elapsed:.3f} rtf={sim/elapsed:.3f}')
        self.control('pause: true')
        self.wait(lambda: self.stats[-1][2] and self.stats[-1][0] == self.clock[-1], 'pause')
        paused = self.stats[-1]
        index = len(self.stats)
        end = time.monotonic() + 0.8
        self.wait(lambda: time.monotonic() > end and len(self.stats) > index, 'paused heartbeat')
        assert self.stats[-1] == paused and self.clock[-1] == paused[0]
        self.check_samples(paused[0])
        self.control('pause: false')
        self.wait(lambda: self.stats[-1][1] > paused[1] and self.clock[-1] > paused[0] + 300
                  and next(reversed(self.states)) > paused[0], 'resume')
        self.reset(log, robot.id)

    def reset(self, log, robot_id):
        for samples in self.objects.values():
            samples.pop(0, None)
        self.control('pause: true, reset: {all: true}')
        self.wait(lambda: self.stats[-1] == (0, 0, True) and self.clock[-1] == 0
                  and 'ready, initial=False' in log.read_text(), 'reset and respawn', 32)
        assert self.robot().id != robot_id
        assert log.read_text().count('ready, initial=False') == 1
        self.wait(lambda: all(0 in poses for poses in self.objects.values()), 'restored objects')
        for name, samples in self.objects.items():
            assert samples[0][2] == pytest.approx(0.375 if name == 'cube' else 0.395)
        self.tf.clear()
        self.states.clear()
        self.control('pause: false')
        self.wait(lambda: self.clock[-1] > 500 and self.tf and self.states
                  and 0 < next(reversed(self.tf)) < 2000
                  and 0 < next(reversed(self.states)) < 2000, 'TF after time jump')
        print(self.world, 'reset -> 0, new TF at', next(reversed(self.tf)), 'ms')

    def check_samples(self, stop):
        assert np.all(np.diff(self.clock) >= 0) and np.all(np.diff(list(self.states)) > 0)
        matched = sorted(t for t in self.tf.keys() & self.raw.keys() & self.states.keys()
                         if 10 <= t <= 800 and abs(self.raw[t][0]) > 0.01)
        assert matched
        t = matched[len(matched) // 2]
        angles = [self.raw[t][0], self.states[t], self.tf[t]]
        print('q2', t, 'ms', angles, 'ROS samples/s', round(len(self.states)*1000/stop, 2))
        assert np.ptp(angles) < 1e-6 and len(self.states) > stop * 0.05
        fingers = self.finger_tf[t]
        print('finger TF y', fingers, 'raw', self.raw[t][3:5])
        assert fingers['left_finger_link'] == pytest.approx(0.006 + self.raw[t][3], abs=1e-6)
        assert fingers['right_finger_link'] == pytest.approx(-0.006 - self.raw[t][4], abs=1e-6)
        assert self.raw[0][0] == 0 and self.raw[stop][0] > 0.1
        arm = np.array(list(self.raw.values()))
        print('arm q2/3/5, fingers, speed max', np.max(abs(arm), axis=0))
        print('joint end', self.raw[stop])
        assert self.raw[stop][-1] < 0.02
        print('2s q2/3/5', self.raw[min(self.raw, key=lambda t: abs(t-2000))][:3])
        print('max finger discrepancy', np.max(abs(arm[:, 3] - arm[:, 4])))
        # 仅对落稳后的窗口应用毫米级阈值，另查全程姿态、采样断层及触地。
        stamps = np.array(list(self.pose))
        data = np.array(list(self.pose.values()))
        print('xyz roll pitch: start', data[0], '2s', data[np.argmin(abs(stamps - 2000))],
              'end', data[-1], 'peak', np.max(abs(data), axis=0))
        assert np.isfinite(data).all() and max(np.diff(stamps)) < 150
        assert stamps[-1] >= stop - 100 and np.min(data[:, 2]) > 0.09
        assert np.max(abs(data[:, 3:])) < 5
        window = data[stamps >= stop - (10000 if self.world == 'empty_world' else 5000)]
        drift = np.max(np.linalg.norm(window[:, :2] - window[0, :2], axis=1))
        height = np.ptp(window[:, 2])
        print('max planar m', np.max(np.linalg.norm(data[:, :2], axis=1)))
        print('window drift, dz, tilt', drift, height, np.max(abs(window[:, 3:]), axis=0))
        assert drift < 0.02 and height < 0.005
        assert np.max(abs(window[:, 2] - 0.095)) < 0.002
        assert self.contacts and all(names <= WHEELS for names in self.contacts.values())
        all_four = [t for t, names in self.contacts.items() if names == WHEELS]
        print('four-wheel contacts', len(all_four), '/', len(self.contacts),
              'first/last ms', all_four[0], all_four[-1])
        gaps = np.diff([0, *all_four, stop])
        assert min(gaps) >= 0 and max(gaps) < 200
        if self.world == 'manipulation_lab':
            for name, expected in [('cube', (0.48, 0.1, 0.35)), ('cylinder', (0.51, -0.12, 0.37))]:
                samples = self.objects[name]
                print(name, samples[0], '->', samples[stop])
                assert samples[0][2] == pytest.approx(expected[2] + 0.025)
                stable = np.array([v for t, v in samples.items() if t >= 1000])
                assert np.max(abs(stable - expected)) < 0.002


@pytest.mark.parametrize('world,duration', [
    ('empty_world', 30), ('empty_world', 0), ('indoor_room', 10), ('manipulation_lab', 10),
])
def test_simulation(isolated, world, duration):
    probe = Probe(world, bridge=bool(duration))
    args = (['paused:=true'] if duration else
            ['bridge_joint_states:=false', 'spawn_x:=0.4', 'spawn_yaw:=0.7'])
    try:
        with launch(world, *args) as (proc, log):
            probe.proc = proc
            probe.exercise(log, duration)
        probe.wait_for_cleanup()
    finally:
        probe.close()
