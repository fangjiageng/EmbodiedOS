"""用独立 ROS 域验证已安装的 TF 工具和真实 robot_state_publisher."""

import os
import re
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from collections import defaultdict
from contextlib import ExitStack

from ament_index_python.packages import get_package_prefix, get_package_share_path

from geometry_msgs.msg import PointStamped

import numpy as np
from numpy.testing import assert_allclose

import pytest

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time

from sensor_msgs.msg import JointState

import test_description as fk  # Task 02 独立矩阵算法，不使用 TF2 生成期望值。

from tf2_msgs.msg import TFMessage

from tf2_ros import Buffer, TransformListener


INPUT = '/embodiedos/dev/input_point'
OUTPUT = '/embodiedos/dev/transformed_point'
CAMERA = 'camera_optical_frame'
INSPECTORS = [('embodied_tools', 'tf_inspector'), ('embodied_core', 'tf_inspector_cpp')]
DEMO = ['ros2', 'launch', 'embodied_description', 'tf_demo.launch.py',
        'use_gui:=false', 'use_rviz:=false']


def executable(package, name):
    """定位安装后的可执行文件，直接检查进程退出状态."""
    return str(get_package_prefix(package) + '/lib/' + package + '/' + name)


def stop(process, log):
    """回收测试进程并保留失败诊断."""
    # 只给本测试启动的父进程发送一次中断，由 Launch 转发并回收子节点。
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    try:
        code = process.wait(timeout=8)
    finally:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass  # 正常退出时整个进程组已消失。
        process.wait(timeout=3)
    output = log.read_text()
    assert code in (0, 130, -signal.SIGINT), output
    assert 'Traceback' not in output and 'process has died' not in output, output


@pytest.fixture
def system(monkeypatch, tmp_path, request):
    """为每个场景隔离通信、日志与进程生命周期."""
    # 与旧的展示测试分开，避免多个展示实例在同一域争用一个子坐标系。
    monkeypatch.setenv('ROS_DOMAIN_ID', str(10 + request.session.items.index(request.node) % 9))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    for key in ('ROS_LOCALHOST_ONLY', 'DISPLAY', 'WAYLAND_DISPLAY'):
        monkeypatch.delenv(key, raising=False)
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node('tf_probe')
        stack.callback(node.destroy_node)
        processes = {}

        def start(*args):
            log = tmp_path / f'{len(processes)}.log'
            with log.open('w') as output:
                proc = subprocess.Popen(args, stdout=output, stderr=subprocess.STDOUT,
                                        start_new_session=True)
            processes[proc] = log
            stack.callback(stop, proc, log)
            return log

        def wait(condition, timeout=10):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                for proc, log in processes.items():
                    assert proc.poll() is None, log.read_text()
                if condition():
                    return
                rclpy.spin_once(node, timeout_sec=0.025)
            pytest.fail('等待超时 ' + str([log.read_text()[-700:] for log in processes.values()]))

        yield node, start, wait


@pytest.fixture(scope='module')
def robot(tmp_path_factory):
    """从安装空间展开模型，供发布器和独立运动学计算共用."""
    path = get_package_share_path('embodied_description') / 'urdf/embodied_bot.urdf.xacro'
    output = tmp_path_factory.mktemp('tf') / 'robot.urdf'
    subprocess.run(['xacro', str(path), '-o', str(output)], check=True, timeout=10)
    joints = ET.parse(output).findall('joint')
    return output.read_text(), {j.get('name'): j for j in joints}


def matrix(tf):
    """将 TF 消息转为齐次矩阵."""
    # q 和 -q 代表相同旋转。比较旋转矩阵，同时检查收到的四元数已归一化。
    t, q = tf.transform.translation, tf.transform.rotation
    assert_allclose(np.linalg.norm([q.x, q.y, q.z, q.w]), 1, atol=1e-8)
    skew = np.array([[0, -q.z, q.y], [q.z, 0, -q.x], [-q.y, q.x, 0]])
    result = np.eye(4)
    result[:3, :3] += 2 * (q.w * skew + skew @ skew)
    result[:3, 3] = [t.x, t.y, t.z]
    return result


def sample(source=CAMERA):
    """构造光学系下的测试点，默认零时刻请求最新变换."""
    point = PointStamped()
    point.header.frame_id = source
    point.point.x, point.point.y, point.point.z = 0.10, 0.05, 0.80
    return point


def test_demo(system, robot):
    """核对完整演示树、晚加入订阅和三个目标系的观测时间."""
    node, start, wait = system
    _, joints = robot
    log = start(*DEMO)
    states = []
    node.create_subscription(JointState, '/joint_states', states.append, 10)
    wait(lambda: len(states) >= 3 and 'tool0 -> base_link stamp=' in log.read_text())
    assert node.count_publishers('/joint_states') == 1
    assert node.count_publishers('/odom') == 0

    # 在第一次固定广播之后才接入。Jazzy 的 Python 消息元数据未提供发布端 GID，
    # 分别检查发布端名单、每批子系集合和每条边，不能据此推断单条消息来源。
    buf = Buffer()
    listener = TransformListener(buf, node)
    seen = defaultdict(set)

    batches = set()

    def record(topic):
        def receive(message):
            children = [tf.child_frame_id for tf in message.transforms]
            assert len(children) == len(set(children))
            batches.add((topic, frozenset(children)))
            for tf in message.transforms:
                seen[tf.child_frame_id].add((topic, tf.header.frame_id))
        return receive

    static = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(TFMessage, '/tf_static', record('/tf_static'), static)
    node.create_subscription(TFMessage, '/tf', record('/tf'), 10)
    expected = {j.find('child').get('link'):
                ('/tf_static' if j.get('type') == 'fixed' else '/tf',
                 j.find('parent').get('link'), 'robot_state_publisher') for j in joints.values()}
    expected['base_footprint'] = ('/tf_static', 'odom', 'demo_odom')
    wait(lambda: len(seen) >= len(expected) and
         all(buf.can_transform('odom', child, Time()) for child in expected))
    groups = defaultdict(set)
    for child, (topic, parent, owner) in expected.items():
        groups[topic, owner].add(child)
    assert batches == {(topic, frozenset(children))
                       for (topic, _), children in groups.items()}
    for topic in ('/tf', '/tf_static'):
        actual = [info.node_name for info in node.get_publishers_info_by_topic(topic)]
        assert sorted(actual) == sorted(owner for name, owner in groups if name == topic)
    assert seen == {key: {value[:2]} for key, value in expected.items()}
    assert_allclose(matrix(buf.lookup_transform('odom', 'base_footprint', Time())), np.eye(4))
    for joint in joints.values():
        if joint.get('type') == 'fixed':
            tf = buf.lookup_transform(joint.find('parent').get('link'),
                                      joint.find('child').get('link'), Time())
            assert_allclose(matrix(tf), fk.origin(joint), atol=1e-8)

    # 同一光学点输出到三个目标。两个额外节点用独立输出话题，避免结果串线。
    outputs = defaultdict(list)
    for target in ('base_link', 'arm_base_link', 'tool0'):
        topic = OUTPUT
        if target != 'base_link':
            topic += '/' + target
            start(executable('embodied_tools', 'point_transform'), '--ros-args',
                  '-r', '__node:=point_' + target, '-p', 'target_frame:=' + target,
                  '-p', 'output_topic:=' + topic)
        node.create_subscription(PointStamped, topic, outputs[target].append, 10)
    pub = node.create_publisher(PointStamped, INPUT, 10)
    wait(lambda: pub.get_subscription_count() == 3)
    # DDS 连接不保证三个转换节点各自的 TF 缓存已收到 tool0。
    # 先用最新时刻探测端到端就绪，再单独核验指定时间戳的单次转换。
    probe = node.create_timer(0.25, lambda: pub.publish(sample()))
    try:
        wait(lambda: all(outputs.values()))
    finally:
        node.destroy_timer(probe)
    for messages in outputs.values():
        messages.clear()
    state = states[-1]
    poses = fk.frames(joints, dict(zip(state.name, state.position, strict=True)))
    # 等新监听器收到动态历史，再用真实 JointState 时间作观测时刻。
    count = len(states)
    wait(lambda: len(states) >= count + 6)
    point = sample()
    point.header.stamp = states[-2].header.stamp
    pub.publish(point)
    wait(lambda: all(any(m.header.stamp == point.header.stamp for m in messages)
                     for messages in outputs.values()))
    for target, messages in outputs.items():
        msg = next(m for m in messages if m.header.stamp == point.header.stamp)
        messages.clear()
        assert msg.header.frame_id == target and msg.header.stamp == point.header.stamp
        actual = [msg.point.x, msg.point.y, msg.point.z]
        ref = np.linalg.inv(poses[target]) @ poses[CAMERA] @ [0.1, 0.05, 0.8, 1]
        print(target, msg.header.stamp, actual)
        assert_allclose(actual, ref[:3], atol=1e-8)
    pub.publish(sample())
    wait(lambda: all(outputs.values()))
    for target, messages in outputs.items():
        assert (messages.pop().header.stamp.sec > 0) == (target == 'tool0')
    # 无效点之后发送有效点作为顺序标记，验证单一发布端只收到一次有效输出。
    for bad in ('', '/camera', 'missing'):
        pub.publish(sample(bad))
    bad = sample()
    bad.point.x = float('nan')
    pub.publish(bad)
    pub.publish(sample())
    wait(lambda: all(outputs.values()))
    assert all(len(messages) == 1 and messages[0].header.frame_id == target
               for target, messages in outputs.items())
    assert 'drop' in log.read_text()
    listener.unregister()


def test_demo_offset(system):
    """以非零原点和偏航角检查多级组合."""
    node, start, wait = system
    buf = Buffer()
    listener = TransformListener(buf, node)
    start(*DEMO, 'demo_odom_x:=1', 'demo_odom_y:=2', 'demo_odom_yaw:=1.5707963267948966',
          'use_cpp_inspector:=true')
    wait(lambda: buf.can_transform('odom', CAMERA, Time())
         and {'tf_inspector', 'tf_inspector_cpp'} <= set(node.get_node_names()))
    assert_allclose(matrix(buf.lookup_transform('odom', CAMERA, Time()))[:3, 3],
                    [1, 2.28, 0.121], atol=1e-8)
    listener.unregister()


def test_controlled_motion(system, robot):
    """逐关节驱动实际状态发布器，对照整棵树的独立解."""
    node, start, wait = system
    model, joints = robot
    buf = Buffer()
    listener = TransformListener(buf, node)
    start(executable('robot_state_publisher', 'robot_state_publisher'),
          '--ros-args', '-p', 'robot_description:=' + model)
    pub = node.create_publisher(JointState, '/joint_states', 10)
    wait(lambda: pub.get_subscription_count() == 1 and
         buf.can_transform('base_link', CAMERA, Time()))
    assert node.count_publishers('/joint_states') == 1
    # 只发独立关节，右指必须由发布器根据 URDF mimic 推出。
    positions = {name: 0.0 for name, j in joints.items()
                 if j.get('type') != 'fixed' and j.find('mimic') is None}
    changes = [{}, *[{corner + '_wheel_joint': 0.6} for corner in fk.WHEELS],
               fk.DISPLAY, {'arm_joint_4': 0.4}, fk.SAMPLES['stowed'],
               {'left_finger_joint': 0.04}, {'left_finger_joint': 0.0}]
    previous = None
    for update in changes:
        positions.update(update)
        # 发布频率低于状态发布器的限频，按同一精确时间戳检查整棵树。
        time.sleep(0.08)
        when = node.get_clock().now()
        msg = JointState(name=list(positions), position=list(map(float, positions.values())))
        msg.header.stamp = when.to_msg()
        pub.publish(msg)
        expected = fk.frames(joints, positions)
        wait(lambda: all(buf.can_transform('base_footprint', name, when) for name in expected))
        for name, reference in expected.items():
            actual = buf.lookup_transform('base_footprint', name, when)
            assert_allclose(matrix(actual), reference, atol=1e-8, err_msg=name)
        latest = buf.lookup_transform('base_link', 'tool0', Time())
        assert latest.header.stamp == msg.header.stamp
        if previous:
            assert Time.from_msg(latest.header.stamp) > previous
        previous = when
    listener.unregister()


def test_inspectors_same_stamp(system, robot):
    """在一致的时间戳下比较两种语言的查询结果."""
    node, start, wait = system
    model, _ = robot
    logs = defaultdict(list)
    for source in ('tool0', CAMERA, 'front_left_wheel_link'):
        for package, program in INSPECTORS:
            logs[source].append(start(
                executable(package, program), '--ros-args', '-r', f'__node:={program}_{source}',
                '-p', f'source_frame:={source}', '-p', 'query_frequency:=5.0',
                '-p', 'lookup_timeout:=0.15', '-p', 'max_age:=5.0'))
    # 先让六个真实进程在缺少 TF 时分别超时，再恢复发布，检验回调仍然可用。
    wait(lambda: all('lookup failed' in p.read_text() for pair in logs.values() for p in pair))
    start(executable('robot_state_publisher', 'robot_state_publisher'),
          '--ros-args', '-p', 'robot_description:=' + model)
    pub = node.create_publisher(JointState, '/joint_states', 10)
    wait(lambda: pub.get_subscription_count() == 1 and node.count_subscribers('/tf') >= 6)
    wait(lambda: all('xyz=' in path.read_text() for path in logs[CAMERA]))
    pose = {**fk.DISPLAY, 'front_left_wheel_joint': 0.7}
    msg = JointState(name=list(pose), position=list(map(float, pose.values())))
    # /tf 为易失话题，图中发现订阅端时首条消息仍可能丢失。定姿重复发送，
    # 只接受两个进程都实际观察到的同一批次，不比较相邻帧。
    pattern = re.compile(r'stamp=(\d+\.\d+) xyz=\(([^)]+)\) xyzw=\(([^)]+)\)')
    for _ in range(10):
        stamp = node.get_clock().now().to_msg()
        msg.header.stamp = stamp
        pub.publish(msg)
        time.sleep(0.5)
        results = {}
        for source, pair in logs.items():
            expected = '0.000000000' if source == CAMERA else f'{stamp.sec}.{stamp.nanosec:09d}'
            results[source] = [next((row for row in pattern.findall(path.read_text())
                                     if row[0] == expected), None) for path in pair]
        if all(all(pair) for pair in results.values()):
            break
    for source, (first, second) in results.items():
        assert first and second, (source, first, second)
        assert_allclose(np.fromstring(first[1], sep=','), np.fromstring(second[1], sep=','),
                        atol=1e-8)
        q1, q2 = [np.fromstring(item[2], sep=',') for item in (first, second)]
        assert abs(q1 @ q2) == pytest.approx(1, abs=1e-8)


def test_observation_time_and_recovery(system, robot):
    """区分历史、过期与越界时间，验证超时后恢复."""
    node, start, wait = system
    model, _ = robot
    log = start(executable('embodied_tools', 'point_transform'), '--ros-args',
                '-p', 'target_frame:=tool0', '-p', 'lookup_timeout:=0.2', '-p', 'max_age:=0.5')
    pub = node.create_publisher(PointStamped, INPUT, 10)
    out = []
    node.create_subscription(PointStamped, OUTPUT, out.append, 10)
    wait(lambda: pub.get_subscription_count() == 1 and node.count_publishers(OUTPUT) == 1)
    pub.publish(sample())
    wait(lambda: 'drop' in log.read_text(), timeout=2)
    assert not out

    start(executable('robot_state_publisher', 'robot_state_publisher'),
          '--ros-args', '-p', 'robot_description:=' + model)
    joints = node.create_publisher(JointState, '/joint_states', 10)
    wait(lambda: joints.get_subscription_count() == 1 and node.count_subscribers('/tf') >= 1)
    # 图发现早于端点实际匹配，先确认固定链已收到，再发唯一的动态样本。
    buf = Buffer()
    listener = TransformListener(buf, node)
    wait(lambda: buf.can_transform('base_link', CAMERA, Time()))
    pose = JointState(name=fk.ARM, position=list(map(float, fk.DISPLAY.values())))
    pose.header.stamp = node.get_clock().now().to_msg()
    joints.publish(pose)
    wait(lambda: buf.can_transform('base_link', 'tool0', Time.from_msg(pose.header.stamp)))
    listener.unregister()
    point = sample()
    point.header.stamp = pose.header.stamp
    pub.publish(point)
    wait(lambda: len(out) == 1)
    assert out.pop().header.stamp == point.header.stamp
    # 缓存中仅一个有效时刻。越界请求不得退回最新帧，过期数据也不能当作当前值。
    time.sleep(0.6)
    pub.publish(sample())
    for offset in (-1, 1):
        invalid = sample()
        invalid.header.stamp.sec = pose.header.stamp.sec + offset
        pub.publish(invalid)
    pub.publish(point)
    wait(lambda: len(out) >= 1)
    assert out[0].header.stamp == point.header.stamp
    listener_end = time.monotonic() + 0.4
    wait(lambda: time.monotonic() >= listener_end)
    assert len(out) == 1


@pytest.mark.parametrize('package,program', INSPECTORS)
@pytest.mark.parametrize('argument', ['source_frame:=/bad', 'lookup_timeout:=-1.0',
                                      'query_frequency:=0.0', 'max_age:=.inf'])
def test_invalid_parameter(package, program, argument):
    """检查启动参数错误是否导致明确的非零退出."""
    proc = subprocess.run([executable(package, program), '--ros-args', '-p', argument],
                          capture_output=True, text=True, timeout=6)
    assert proc.returncode == 1 and 'ERROR' in proc.stderr, proc.stderr


def test_demo_without_odom_and_query_now(system):
    """关闭演示边，检验当前时刻查询可等到后续动态样本."""
    node, start, wait = system
    start(*DEMO, 'use_demo_odom:=false', 'use_python_inspector:=false',
          'use_point_transform:=false')
    logs = [start(executable(package, program), '--ros-args', '-p', 'query_latest:=false',
                  '-p', 'query_frequency:=4.0') for package, program in INSPECTORS]
    wait(lambda: all('tool0 -> base_link stamp=' in path.read_text() for path in logs))
    assert not {'demo_odom', 'point_transform'} & set(node.get_node_names())
    assert [info.node_name for info in node.get_publishers_info_by_topic('/tf_static')] == [
        'robot_state_publisher']
