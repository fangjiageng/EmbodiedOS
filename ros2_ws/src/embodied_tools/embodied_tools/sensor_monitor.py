"""独立的只读传感器观察者。只缓存时间与数值摘要，不保留图像。"""
from functools import partial
import signal
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus as D
import rclpy
from rclpy.clock import Clock as Timer, ClockType
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener

from .health import ClockWatch, worst
from .sensor_checks import Channel, inspect, STREAMS, MIN_RATE
from .system_health_monitor import seconds, status
from .tf_common import parameter


def alignment(channels: dict) -> D:
    # 同源 RGB-D 精确配对。截到各流都有机会到达的共同时间段，重复帧已被拒绝。
    rows = [channels[k].samples for k in ('rgb', 'depth', 'info')]
    if min(map(len, rows)) < 3:
        return status('sensors/alignment', D.WARN, 'warming_up')
    lo, hi = max(r[0] for r in rows), min(r[-1] for r in rows)
    rgb, depth, info = [{t for t in r if lo <= t <= hi} for r in rows]
    pairs = len(rgb & depth)
    total = max(len(rgb), len(depth), 1)
    ok = len(rgb & depth & info) >= MIN_RATE * total
    return status('sensors/alignment', D.OK if ok else D.WARN, 'ok' if ok else 'unpaired',
                  pairs=pairs, ratio=pairs / total, unmatched_rgb=len(rgb) - pairs,
                  unmatched_depth=len(depth) - pairs, triples=len(rgb & depth & info),
                  median_ms=0 if pairs else None, p95_ms=0 if pairs else None)


class Monitor(Node):
    def __init__(self):
        super().__init__('sensor_monitor')
        resolution = parameter(self, 'resolution', '640x480')
        if resolution not in ('640x480', '320x240'):
            raise ValueError('unsupported resolution')
        self.side = parameter(self, 'side_camera', False)
        self.wrist = parameter(self, 'arm_lab', False)
        self.size = tuple(map(int, resolution.split('x')))
        self.timeout = parameter(self, 'timeout_s', 1.0)
        if not 0 < self.timeout <= 10:
            raise ValueError('timeout_s must be in (0,10]')
        self.clock_watch = ClockWatch(self.timeout)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.clear()
        self.previous = None
        self.pub = self.create_publisher(DiagnosticArray, '/embodiedos/monitoring/sensors', 5)
        self.create_subscription(Clock, '/clock', self.tick, qos_profile_sensor_data)
        for key, (topic, kind, _, _) in STREAMS.items():
            # 本机大图使用可靠小队列，短报文使用传感器 QoS。
            self.create_subscription(kind, topic, partial(self.receive, key),
                                     5 if key in ('rgb', 'depth') else qos_profile_sensor_data)
        self.steady = Timer(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.5, self.report, clock=self.steady)

    def clear(self) -> None:
        self.channels = {key: Channel(key) for key in STREAMS}
        self.start = time.monotonic()
        self.buffer.clear()

    def tick(self, msg: Clock) -> None:
        if self.clock_watch.feed(seconds(msg.clock), time.monotonic()):
            self.clear()
            self.get_logger().warning('clock_reset，清空同步与频率窗口')

    def receive(self, key: str, msg) -> None:
        stamp = seconds(msg.header.stamp)
        now = self.clock_watch.stamp
        if stamp <= 0 or stamp > now + .1 or now - stamp > self.timeout:
            reason, fields = 'invalid_stamp', {}
        else:
            reason, fields = inspect(key, msg, self.size, wrist=self.wrist, side=self.side)
            # 腕部镜头的安装边止于法兰。动态链由 arm_state 等待同戳 TF，不回退 latest。
            root = 'tool0' if self.wrist and not self.side and key in ('rgb', 'depth', 'info') else 'base_footprint'
            if not reason and not self.buffer.can_transform(
                    root, msg.header.frame_id, Time.from_msg(msg.header.stamp)):
                reason = 'missing_tf'
        self.channels[key].feed(stamp, time.monotonic(), reason, fields)

    def report(self) -> None:
        wall = time.monotonic()
        now, clock = self.clock_watch.stamp, self.clock_watch.state(wall)
        items = [c.report(wall, now, clock, self.timeout, wall - self.start < 10.)
                 for c in self.channels.values()]
        items.append(alignment(self.channels))
        reason = ','.join(f'{s.name.split("/")[-1]}={s.message}' for s in items if s.level != D.OK)
        items.append(status('sensors', worst([s.level for s in items]), reason or 'ok'))
        if reason != self.previous:
            self.get_logger().info(reason or 'sensors ready，五路首帧、时间对齐与安装 TF 正常')
            self.previous = reason
        msg = DiagnosticArray(status=items)
        msg.header.stamp = Time(seconds=now).to_msg()
        self.pub.publish(msg)


def main() -> None:
    # 避免大图反序列化中途由信号线程销毁上下文。
    running = True

    def stop(signum, frame):
        nonlocal running
        running = False

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = Monitor()
    try:
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
