"""按采集时间配对，保留独立的仿真时间和墙钟截止时间。"""
from collections import OrderedDict
from functools import partial
import os
import time
from uuid import uuid4

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from embodied_tools.sensor_checks import STREAMS, inspect
from .geometry import (BASE, CHAIN, OPTICAL, SIDE, SIDE_PROFILE, MAX_AGE_NS, PROFILE, SIZE, Frame, camera_model,
                       depth_meters, transform)


def check_domain() -> None:
    """只读程序也应与真机、其他仿真及默认域隔离，不隐式选择运行环境。"""
    if (int(os.environ.get('ROS_DOMAIN_ID') or '0') <= 0
            or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise ValueError('需要非零 ROS_DOMAIN_ID 与 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST')


class Pairs:
    """严格同戳，最先到达的通道不必是 RGB。重复时间和跨代消息不能推进。"""

    def __init__(self):
        self.now = self.last = self.dropped = 0
        self.pending = OrderedDict()
        self.session = uuid4().hex[:12]
        self.problem = 'NO_CLOCK'

    def clock(self, stamp: int) -> bool:
        reset = stamp < self.now
        if reset:
            self.__init__()
            self.problem = 'CLOCK_RESET'
        if stamp > 0 and self.problem == 'NO_CLOCK':
            self.problem = 'INCOMPLETE_STREAMS'
        self.now = stamp
        return reset

    def add(self, key: str, stamp: int, msg) -> None:
        if self.now <= 0 or stamp <= self.last or abs(stamp - self.now) > MAX_AGE_NS:
            self.dropped += 1
            self.problem = 'STALE_FRAME' if self.now else 'NO_CLOCK'
            return
        self.pending.setdefault(stamp, {})[key] = msg
        if len(self.pending) > 8:
            self.pending.popitem(last=False)
            self.dropped += 1
            self.problem = 'TIME_MISMATCH'

    def ready(self) -> tuple[int, dict] | None:
        for stamp in sorted(self.pending, reverse=True):
            if stamp <= self.now and len(self.pending[stamp]) == 3:
                return stamp, self.pending[stamp]
        return None

    def consume(self, stamp: int) -> None:
        self.last = stamp
        for key in list(self.pending):
            if key <= stamp:
                self.pending.pop(key)
                self.dropped += int(key != stamp)


def lookup(buffer: Buffer, stamp: int, side: bool = False) -> np.ndarray:
    if stamp <= 0:
        raise ValueError('INVALID_STAMP')
    # 不阻塞回调线程，动态 TF 尚未到达时由下一次 spin 再查同一个时间。
    at = Time(nanoseconds=stamp)

    def matrix(msg):
        p, q = msg.translation, msg.rotation
        return transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])

    if side:
        return matrix(buffer.lookup_transform(BASE, SIDE, at).transform)
    mount = buffer.lookup_transform('tool0', OPTICAL, at).transform
    bc = buffer.lookup_transform(BASE, OPTICAL, at).transform
    expected = [[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, .095], [0, 0, 0, 1]]
    if not np.allclose(matrix(mount), expected, atol=1.e-6):
        raise ValueError('UNTRUSTED_MOUNT')
    return matrix(bc)


class ArmTransforms:
    """只让腕部规定的父子边进入 tf2。不同节点可以共享 /tf，不能争用同一子帧。"""

    def __init__(self, side: bool = False):
        self.chain = [BASE, SIDE] if side else CHAIN
        self.buffer = Buffer()
        self.fault = ''

    def receive(self, data: TFMessage, static: bool) -> None:
        for edge in data.transforms:
            child = edge.child_frame_id
            if child not in self.chain[1:]:
                continue
            if (edge.header.frame_id != self.chain[self.chain.index(child) - 1]
                    or static != (child in ('tool0', OPTICAL, SIDE))):
                self.fault = 'TF_CONFLICT'
                continue
            q = edge.transform.rotation
            p = edge.transform.translation
            if (not np.isfinite([p.x, p.y, p.z]).all()
                    or not np.isclose(np.linalg.norm([q.x, q.y, q.z, q.w]), 1., atol=1.e-5)):
                self.fault = 'BAD_TRANSFORM'
                continue
            store = self.buffer.set_transform_static if static else self.buffer.set_transform
            store(edge, 'arm_chain')


class Reader:
    def __init__(self, node: Node, *, side: bool = False):
        self.side = side
        self.node = node
        self.replay = False
        self.pairs = Pairs()
        self.transforms = ArmTransforms(side)
        # /tf_static 使用持久订阅，静态边不以接收年龄过期。下方另查发布端。
        node.create_subscription(TFMessage, '/tf', self.dynamic, 100)
        node.create_subscription(TFMessage, '/tf_static', self.static, QoSProfile(
            depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_tick = 0.
        self.waiting_since = None
        node.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
        for key in ('rgb', 'depth', 'info'):
            topic, kind = STREAMS[key][:2]
            node.create_subscription(kind, topic, partial(self.feed, key),
                                     qos_profile_sensor_data if key == 'info' else 10)

    def dynamic(self, data: TFMessage) -> None:
        self.transforms.receive(data, False)

    def static(self, data: TFMessage) -> None:
        self.transforms.receive(data, True)

    def clock(self, msg: Clock) -> None:
        now = Time.from_msg(msg.clock).nanoseconds
        if now != self.pairs.now:
            self.last_tick = time.monotonic()
        if self.pairs.clock(now):
            self.transforms.buffer.clear()
            self.waiting_since = None

    def feed(self, key: str, msg) -> None:
        self.pairs.add(key, Time.from_msg(msg.header.stamp).nanoseconds, msg)

    def validate_sources(self) -> None:
        # 本机 Jazzy 的 Python 消息元信息不含 publisher_gid，按图中端点核对
        # 已验证的两种来源。底盘也发布 /tf，但其 odom 边不进入腕部 Buffer。
        def publishers(topic):
            return sorted(p.node_name for p in self.node.get_publishers_info_by_topic(topic))

        static = publishers('/tf_static')
        replay = static == ['rosbag2_player']
        self.replay = replay
        authority = 'rosbag2_player' if replay else 'robot_state_publisher'
        images = ['rosbag2_player' if replay else 'sensor_bridge']
        allowed = [[authority]]
        if not replay:
            allowed.append(['base_controller', authority])
        if static != [authority] or publishers('/tf') not in allowed:
            raise ValueError('TF_SOURCE_CONFLICT' if static else 'TF_UNAVAILABLE')
        if self.node.count_publishers('/clock') != 1:
            raise ValueError('CLOCK_NOT_UNIQUE')
        if any(publishers(STREAMS[k][0]) != images for k in ('rgb', 'depth', 'info')):
            raise ValueError('UNREGISTERED_SOURCE')

    def read(self) -> Frame | None:
        pairs = self.pairs
        ready = pairs.ready()
        if not ready:
            return None
        stamp, batch = ready
        if pairs.now - stamp > MAX_AGE_NS or time.monotonic() - self.last_tick > .5:
            pairs.consume(stamp)
            self.waiting_since = None
            raise ValueError('STALE_FRAME')
        self.validate_sources()
        if self.transforms.fault:
            raise ValueError(self.transforms.fault)
        try:
            bc = lookup(self.transforms.buffer, stamp, self.side)
        except TransformException:
            self.waiting_since = self.waiting_since or time.monotonic()
            pairs.problem = 'TF_UNAVAILABLE'
            if time.monotonic() - self.waiting_since > 1.:
                pairs.consume(stamp)
                self.waiting_since = None
                raise ValueError('TF_UNAVAILABLE')
            return None
        self.waiting_since = None
        pairs.consume(stamp)
        msg = batch['rgb']
        problem, _ = inspect('rgb', msg, SIZE, wrist=True, side=self.side)
        if problem:
            raise ValueError(problem.upper())
        rgb = np.ndarray((msg.height, msg.width, 3), dtype=np.uint8, buffer=msg.data,
                         strides=(msg.step, 3, 1))
        stamps = tuple(Time.from_msg(batch[k].header.stamp).nanoseconds
                       for k in ('rgb', 'depth', 'info'))
        return Frame(stamps, rgb.copy(), depth_meters(batch['depth'], side=self.side),
                     camera_model(batch['info'], side=self.side), bc,
                     SIDE_PROFILE if self.side else PROFILE, batch['depth'].encoding,
                     pairs.session)

    def capture(self, timeout: float = 12.) -> Frame:
        if not np.isfinite(timeout) or timeout <= 0:
            raise ValueError('INVALID_TIMEOUT')
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=.02)
            try:
                frame = self.read()
            except ValueError as exc:
                self.pairs.problem = str(exc)
                continue
            if frame:
                return frame
        reason = self.pairs.problem
        if not self.pairs.now:
            reason = 'NO_CLOCK'
        elif time.monotonic() - self.last_tick > .5:
            reason = 'CLOCK_PAUSED'
        elif self.pairs.pending and reason == 'INCOMPLETE_STREAMS':
            reason = 'TIME_MISMATCH'
        if self.pairs.now and not self.node.count_publishers(STREAMS['info'][0]):
            reason = 'MISSING_INTRINSICS'
        raise TimeoutError(f'{reason}, dropped={self.pairs.dropped}')
