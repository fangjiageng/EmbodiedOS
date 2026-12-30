#!/usr/bin/env python3
"""限时录制和只读播放。白名单同时约束名称与类型，绝不播放历史控制消息。"""
import argparse
from collections import Counter
from datetime import datetime
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import zlib

from ament_index_python.packages import get_package_share_path
from embodied_control.isolation import isolate
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
import rosbag2_py
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

TOPICS = {
    '/clock': 'rosgraph_msgs/msg/Clock', '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage', '/robot_description': 'std_msgs/msg/String',
    '/joint_states': 'sensor_msgs/msg/JointState', '/odom': 'nav_msgs/msg/Odometry',
    '/camera/image_raw': 'sensor_msgs/msg/Image', '/camera/depth/image_raw': 'sensor_msgs/msg/Image',
    '/camera/camera_info': 'sensor_msgs/msg/CameraInfo',
    '/scan': 'sensor_msgs/msg/LaserScan', '/imu/data': 'sensor_msgs/msg/Imu',
}
LATCHED = {'/tf_static', '/robot_description'}
QOS = str(get_package_share_path('embodied_bringup') / 'config/bag_qos.yaml')


def manifest(path: Path) -> tuple[dict, float]:
    meta = rosbag2_py.Info().read_metadata(str(path), 'mcap')
    counts = Counter()
    for entry in meta.topics_with_message_count:
        topic = entry.topic_metadata
        if topic.name in TOPICS:
            if topic.type != TOPICS[topic.name] or topic.name in counts:
                raise ValueError('观测类型冲突 ' + topic.name)
            if entry.message_count:
                counts[topic.name] = entry.message_count
    missing = TOPICS.keys() - counts.keys()
    if missing or meta.storage_identifier != 'mcap':
        raise ValueError(f'需要完整受控 MCAP，缺少 {missing}')
    print('bag', path, counts, flush=True)
    return counts, meta.duration.nanoseconds / 1e9


def finish(child: subprocess.Popen) -> None:
    if child.poll() is None:
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=20)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait(timeout=5)
            raise RuntimeError('rosbag2 未正常退出，请检查索引')
    if child.returncode:
        raise RuntimeError(f'rosbag2 exit {child.returncode}')


def record(node, directory: Path, limit: float) -> None:
    directory.mkdir(exist_ok=True, parents=True)
    path = directory / datetime.now().strftime('embodied_%Y%m%d_%H%M%S_%f')
    if path.exists() or shutil.disk_usage(directory).free < limit * 40e6 + 1e9:
        raise ValueError('目录已存在或可用空间不足')
    stamps = []
    sub = node.create_subscription(Clock, '/clock', lambda m: stamps.append(
        m.clock.sec + m.clock.nanosec * 1e-9), qos_profile_sensor_data)
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        if (stamps and stamps[-1] > stamps[0] and node.count_publishers('/clock') == 1
                and all(node.count_publishers(k) for k in TOPICS)):
            break
    else:
        raise TimeoutError('请检查受控整机、唯一时钟及所有观测发布者')
    node.destroy_subscription(sub)
    print('新录制', path, flush=True)
    cmd = ['ros2', 'bag', 'record', '-o', str(path), '-s', 'mcap', '--use-sim-time',
           '--storage-preset-profile', 'zstd_fast', '--max-cache-size', '64000000',
           '--qos-profile-overrides-path', QOS, '--disable-keyboard-controls', '--topics', *TOPICS]
    child = subprocess.Popen(cmd, start_new_session=True)
    try:
        deadline = time.monotonic() + limit
        while child.poll() is None and time.monotonic() < deadline:
            if sum(f.stat().st_size for f in path.glob('*.mcap')) >= limit * 40e6:
                print('达到容量上限，停止写入', flush=True)
                break
            time.sleep(.25)
    except KeyboardInterrupt:
        print('写入索引', flush=True)
    finally:
        finish(child)
    manifest(path)


def signature(topic: str, msg) -> tuple:
    """按源时间、帧和关键内容对账，排除序列化填充字节的影响。"""
    h = msg.header
    if topic.endswith('image_raw'):
        value = (msg.encoding, msg.width, msg.height, msg.step, zlib.crc32(msg.data))
    elif topic == '/scan':
        value = zlib.crc32(msg.ranges)
    elif topic == '/imu/data':
        value = (msg.angular_velocity.z, msg.linear_acceleration.z)
    elif topic == '/odom':
        value = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
    elif topic == '/joint_states':
        value = zlib.crc32(msg.position)
    else:
        value = tuple(msg.k)
    return h.stamp.sec, h.stamp.nanosec, h.frame_id, value


def references(path: Path) -> Counter:
    # 离线顺序扫描，保存轻量摘要。TF 与 clock 另做连通性和唯一性检查。
    types = {k: get_message(v) for k, v in TOPICS.items()
             if k not in LATCHED | {'/clock', '/tf'}}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    samples = Counter()
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        samples[topic, signature(topic, deserialize_message(raw, types[topic]))] += 1
    return samples


def play(node, path: Path, rate: float) -> None:
    expected, duration = manifest(path)
    samples = references(path)
    counts = Counter()
    stamps = {}
    scan_times = []
    transient = DurabilityPolicy.TRANSIENT_LOCAL

    def receive(topic, msg):
        counts[topic] += 1
        if hasattr(msg, 'header'):
            if topic == '/scan' or ('/scan' not in TOPICS and topic == '/odom'):
                scan_times.append(msg.header.stamp)
            samples[topic, signature(topic, msg)] -= 1
            stamp = msg.header.stamp
            stamps.setdefault(topic, [stamp, stamp])[1] = stamp

    # 先建立真实订阅，再启动播放器。消息计数来自回调，与 metadata 独立。
    for topic, kind in TOPICS.items():
        qos = QoSProfile(depth=1000 if topic == '/clock' else 100)
        if topic in LATCHED:
            qos.durability = transient
        if kind.endswith('/Image'):
            qos.depth = 10
        node.create_subscription(get_message(kind), topic, lambda m, k=topic: receive(k, m), qos)
    # 发现期间拒绝混入实时发布者。回放从不调用任何运动接口。
    end = time.monotonic() + 3
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
        if any(node.count_publishers(k) for k in TOPICS) or any(
                name in node.get_node_names() for name in ('controller_manager', 'robot_api')):
            raise RuntimeError('域内已有观测或控制端，请使用空闲独立域')
    cmd = ['ros2', 'bag', 'play', str(path), '--rate', str(rate), '--delay', '3',
           '--qos-profile-overrides-path', str(Path(QOS).with_name('play_qos.yaml')),
           '--disable-keyboard-controls', '--wait-for-all-acked', '5000',
           '--read-ahead-queue-size', '500', '--topics', *TOPICS]
    child = subprocess.Popen(cmd, start_new_session=True)
    deadline = time.monotonic() + duration / rate + 40
    late = None
    unique = False
    try:
        while child.poll() is None:
            if time.monotonic() > deadline:
                raise TimeoutError('播放器未按时结束')
            rclpy.spin_once(node, timeout_sec=.05)
            if counts['/clock'] and not late:
                # 在静态变换已经发出后再加订阅者，独立检查持久性。
                if counts['/tf_static'] and counts['/odom'] > 10:
                    buffer = Buffer()
                    late = TransformListener(buffer, node)
            if counts['/clock'] % 100 == 1:
                sources = node.count_publishers('/clock')
                if sources > 1:
                    raise RuntimeError('双时钟')
                unique |= sources == 1
        end = time.monotonic() + 3
        while counts != expected and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        finish(child)
    print('received', dict(counts), 'unique_clock', unique)
    for k, pair in stamps.items():
        print(k, [(t.sec, t.nanosec) for t in pair])
    # 查询倒数第三束扫描的实际时刻，给末尾异步到达的 odom TF 留出插值空间。
    if not unique or not late or len(scan_times) < 3 or not buffer.can_transform(
            'odom', 'camera_optical_frame', Time.from_msg(scan_times[-3])):
        raise RuntimeError('时钟或晚加入 TF 验证未通过')
    if counts == expected and any(samples.values()):
        raise RuntimeError('回放源时间、帧名或内容与存储不一致')
    if counts != expected:
        raise RuntimeError(f'接收数量不一致，缺少 {expected - counts}，额外 {counts - expected}，可降低速率复查')

    print("PASS 全部观测计数、白名单摘要与晚加入 TF")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--arm-only', action='store_true', help='仅回放基础机器人观测，无渲染传感器')
    parser.add_argument('operation', choices=['record', 'play'])
    parser.add_argument('path', type=Path)
    parser.add_argument('--seconds', type=float, default=120.)
    parser.add_argument('--rate', type=float, default=.5)
    args = parser.parse_args()
    if args.arm_only:
        for topic in tuple(TOPICS):
            if topic.startswith(('/camera/', '/scan', '/imu/')):
                del TOPICS[topic]
    if not (0 < args.seconds <= 300 and .1 <= args.rate <= 2):
        parser.error('seconds 取 (0,300]，rate 取 [0.1,2]')
    if not os.getenv('ROS_DOMAIN_ID') or int(os.environ['ROS_DOMAIN_ID']) == 0:
        parser.error('请显式指定非零隔离 ROS_DOMAIN_ID')
    isolate()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = rclpy.create_node('observation_bag', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    try:
        if args.operation == 'record':
            record(node, args.path.resolve(), args.seconds)
        else:
            play(node, args.path.resolve(), args.rate)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
