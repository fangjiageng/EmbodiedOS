"""仅读取组件诊断、时钟、TF 与控制器列表。汇总看门狗不依赖仿真步进。"""

import math
import signal
import time

from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus as D, KeyValue
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.clock import Clock as TimerClock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, ConnectivityException, LookupException, TransformException
from tf2_ros import TransformListener

from .health import ClockWatch, ControllerWatch, Gate, worst
from .tf_common import parameter

COMPONENTS = ('wheels', 'arm', 'gripper', 'base', 'snapshot')
CONTROLLERS = ['joint_state_broadcaster', 'base_controller', 'arm_controller', 'gripper_controller']
WHEELS = [f'{end}_{side}_wheel_link' for side in ('left', 'right') for end in ('front', 'rear')]
LABEL = {D.OK: '正常', D.WARN: '等待或降级', D.ERROR: '故障', D.STALE: '数据过期'}


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def status(name: str, level: bytes, reason: str, **values) -> D:
    fields = {'reason': reason, **values}
    return D(name='embodiedos/' + name, hardware_id='embodied_bot', level=level,
             message=reason, values=[KeyValue(key=k, value=str(v)) for k, v in fields.items()])


class Listener(TransformListener):
    def callback(self, data) -> None:
        # reset 后晚到的旧 TF 会占据 Buffer 的最新时间，必须在入缓存前隔离。
        now = self.node.source_time()
        for edge in data.transforms:
            if 0 < seconds(edge.header.stamp) <= now + self.node.future:
                self.buffer.set_transform(edge, 'tf')


class Health(Node):
    def __init__(self):
        super().__init__('system_health_monitor')

        def positive(key, default, cap=60.):
            value = parameter(self, key, default)
            if not math.isfinite(value) or not 0 < value <= cap:
                raise ValueError(f'{key} must be in (0, {cap}]')
            return value

        self.mode = parameter(self, 'mode', 'controlled')
        if self.mode not in ('controlled', 'passive'):
            raise ValueError('mode must be controlled or passive')
        self.controlled = self.mode == 'controlled'
        self.joints = parameter(self, 'bridge_joint_states', True) or self.controlled
        self.sim = self.get_parameter('use_sim_time').value
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=not any(p.name == 'use_sim_time' for p in params),
            reason='restart to change the clock'))
        self.warmup = positive('warmup_s', 5.)
        self.timeout = positive('component_timeout_s', 2.)
        self.tf_age = positive('tf_age_s', 0.5)
        self.future = positive('future_s', 0.05, 0.5)
        self.gate = Gate(positive('recovery_samples', 3, 100))
        self.watch = ClockWatch(positive('clock_timeout_s', 0.8))
        self.start = time.monotonic()
        self.reset_pending = False
        self.last_log = 0.
        self.previous = None
        self.cache = {}
        self.steady = TimerClock(clock_type=ClockType.STEADY_TIME)
        if self.sim:
            clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Clock, '/clock', self.clock_cb, clock_qos)
        self.buffer = Buffer()
        self.listener = Listener(self.buffer, self, spin_thread=False)
        self.upstream = self.create_subscription(DiagnosticArray, '/embodiedos/monitoring/components',
                                                 self.components_cb, 5)
        self.pub = self.create_publisher(DiagnosticArray, '/diagnostics', 5)
        self.sensors = parameter(self, 'use_sensors', False)
        self.sensor_data = None
        if self.sensors:
            self.create_subscription(DiagnosticArray, '/embodiedos/monitoring/sensors',
                                     self.sensor_cb, 5)
        self.controllers = None
        self.controller_result = (D.WARN, 'waiting')
        if self.controlled:
            period = 1. / positive('controller_hz', 1., 10.)
            ttl = positive('controller_age_s', 3.)
            if ttl <= period:
                raise ValueError('controller_age_s must exceed controller query period')
            client = self.create_client(ListControllers, '/controller_manager/list_controllers')
            self.controllers = ControllerWatch(client, CONTROLLERS, period,
                                               positive('service_timeout_s', 1.5), ttl)
            # 检查 future 不阻塞；发请求的频率由 ControllerWatch 单独限制。
            self.create_timer(0.05, self.poll, clock=self.steady)
        self.create_timer(1. / positive('summary_hz', 2., 20.), self.summarize,
                          clock=self.steady)

    def source_time(self) -> float:
        if self.sim:
            return self.watch.stamp
        return self.get_clock().now().nanoseconds * 1e-9

    def clock_cb(self, msg: Clock) -> None:
        wall = time.monotonic()
        if not self.watch.feed(seconds(msg.clock), wall):
            return
        self.cache.clear()
        self.sensor_data = None
        self.buffer.clear()  # tf2 清除动态历史，保留静态安装关系。
        self.gate.ready(False, ())
        self.start, self.reset_pending = wall, True
        if self.controllers:
            self.controllers.reset()
            self.controller_result = (D.WARN, 'waiting')

    def sensor_cb(self, msg: DiagnosticArray) -> None:
        if abs(seconds(msg.header.stamp) - self.source_time()) <= self.timeout:
            self.sensor_data = time.monotonic(), [s for s in msg.status if
                                                  s.name.split('/')[:2] == ['embodiedos', 'sensors']]

    def components_cb(self, msg: DiagnosticArray) -> None:
        stamp, wall = seconds(msg.header.stamp), time.monotonic()
        now = self.source_time()
        if stamp > now + self.future or now - stamp > self.timeout:
            return
        for entry in msg.status:
            key = entry.name.removeprefix('embodiedos/')
            if key in COMPONENTS and entry.name == 'embodiedos/' + key:
                self.cache[key] = (wall, stamp, entry)

    def poll(self) -> None:
        self.controller_result = self.controllers.poll(time.monotonic())

    def controller_status(self, wall: float) -> D:
        if not self.controllers:
            return status('controllers', D.OK, 'not_applicable')
        level, reason = self.controller_result
        w = self.controllers
        return status('controllers', level, reason,
                      age_wall_s=round(wall - w.result_at, 3) if w.result_at else 'unavailable',
                      **{name: w.states.get(name, 'unknown') for name in CONTROLLERS})

    def tf_status(self, now: float) -> tuple[D, tuple]:
        root = 'base_footprint'
        pairs = [(root, 'camera_optical_frame', True)]
        if self.joints:
            pairs += [(root, child, False) for child in ['tool0'] + WHEELS]
        if self.controlled:
            pairs.append(('odom', root, False))
        issues, stamps, fields = {}, [], {}
        for target, source, fixed in pairs:
            try:
                # 取最新公共时刻，不等待未来的 TF，也不轮询外部 CLI。
                edge = self.buffer.lookup_transform(target, source, Time())
            except LookupException:
                issues[source] = 'unknown_frame'
                continue
            except ConnectivityException:
                issues[source] = 'disconnected'
                continue
            except TransformException:
                issues[source] = 'no_common_time'
                continue
            if source in ('tool0', 'camera_optical_frame'):
                p = edge.transform.translation
                fields[source + '_xyz_m'] = f'{p.x:.5f},{p.y:.5f},{p.z:.5f}'
            if fixed:
                fields[source] = 'static'
                continue
            stamp = seconds(edge.header.stamp)
            stamps.append(stamp)
            fields[source + '_age_s'] = round(now - stamp, 4)
            if stamp <= 0 or not -self.future <= now - stamp <= self.tf_age:
                issues[source] = 'dynamic_stale'
        reason = next(iter(issues.values()), 'ok')
        return status('tf', D.STALE if issues else D.OK, reason, **issues, **fields), tuple(stamps)

    def summarize(self) -> None:
        wall, now = time.monotonic(), self.source_time()
        warm = wall - self.start < self.warmup
        clock = self.watch.state(wall) if self.sim else 'ok'
        if self.reset_pending:
            clock, self.reset_pending = 'reset', False
        items = [status('clock', D.OK if clock == 'ok' else (
            D.WARN if warm or clock == 'reset' else D.STALE), clock, time_s=round(now, 6))]
        evidence = [now]
        for key in COMPONENTS:
            cached = self.cache.get(key)
            if cached is None or wall - cached[0] > self.timeout:
                items.append(status(key, D.WARN if warm else D.STALE,
                                    'waiting_component' if warm else 'component_missing',
                                    since_rx_wall_s=round(wall - cached[0], 3)
                                    if cached else 'never'))
                continue
            _, stamp, entry = cached
            expected = self.controlled if key in ('base', 'snapshot') else self.joints
            if expected == (entry.message in ('disabled', 'not_applicable')):
                items.append(status(key, D.ERROR, 'mode_mismatch'))
                continue
            items.append(entry)
            if expected:
                values = {v.key: v.value for v in entry.values}
                evidence.append(values.get('last_valid_s', stamp))
        tf, stamps = self.tf_status(now)
        items += [tf, self.controller_status(wall)]
        if self.upstream.get_publisher_count() > 1:
            items.append(status('upstream', D.ERROR, 'multiple_publishers'))
        evidence.extend(stamps)
        if self.controllers:
            evidence.append(self.controllers.result_at)
        # 同一缓存反复读取不能积累恢复次数。慢速服务两次应答之间维持已有结论。
        level = worst([i.level for i in items])
        ready = self.gate.ready(level == D.OK, tuple(evidence))
        faults = ','.join(f'{i.name.split("/")[-1]}={i.message}' for i in items if i.level != D.OK)
        if level == D.OK and not ready:
            level = D.WARN
        reason = faults or ('ok' if ready else 'recovering')
        items.append(status('system', level, reason, mode=self.mode, recovery=self.gate.count))
        # 仅附加观察结果。system 是 Task 07 的运动门槛，不依赖相机或雷达。
        if self.sensors:
            if self.sensor_data and wall - self.sensor_data[0] <= self.timeout:
                items.extend(self.sensor_data[1])
            else:
                items.append(status('sensors', D.STALE, 'monitor_missing'))
        msg = DiagnosticArray(status=items)
        msg.header.stamp = Time(seconds=now).to_msg()
        self.pub.publish(msg)
        if (level, reason) != self.previous or wall - self.last_log >= 10.:
            self.previous, self.last_log = (level, reason), wall
            self.get_logger().info(f'ROS 时间 {now:.3f} 监控{LABEL[level]} {reason}')

    def close(self) -> None:
        for timer in self.timers:
            timer.cancel()
        if self.controllers:
            self.controllers.reset()
        self.listener.unregister()
        self.destroy_node()


def main() -> None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    running = True

    def stop(signum, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        node = Health()
        try:
            while running and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.close()
    finally:
        rclpy.try_shutdown()
