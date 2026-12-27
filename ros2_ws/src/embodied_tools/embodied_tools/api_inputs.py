"""单线程执行器内的只读观测。源时间用 ROS 秒，通信截止时间用本机单调秒。"""
import math
import time

from controller_manager_msgs.srv import ListHardwareComponents
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus as D
from embodied_control.client import ANGULAR_STOP, LINEAR_STOP, STOP_WINDOW, WHEEL_STOP
from embodied_control.manager import ARM, FINGERS, WHEELS
from embodied_interfaces.msg import RobotState
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

from .health import ClockWatch
from .preset import STOP_SPEED, Window, supported
from .system_health_monitor import seconds
from .tf_common import parameter


def positive(node: Node, key: str, default: float, upper: float = 60.) -> float:
    value = parameter(node, key, default)
    if not math.isfinite(value) or not 0 < value <= upper:
        raise ValueError(f'{key} must be in (0, {upper}]')
    return value


class Simulation:
    """异步检查世界和仿真硬件身份，绝不以看见 Action 名称代替。"""

    def __init__(self, node: Node):
        self.profile = parameter(node, 'arm_lab', False)
        self.lab = False
        self.world = node.create_client(GetParameters, '/robot_spawn/get_parameters')
        self.hardware = node.create_client(
            ListHardwareComponents, '/controller_manager/list_hardware_components')
        self.pending = []
        self.reset()

    def reset(self) -> None:
        for client, future in self.pending:
            if not future.done():
                client.remove_pending_request(future)
                future.cancel()
        self.pending = []
        self.sent = self.valid_until = 0.

    def poll(self, wall: float) -> None:
        if not self.world.service_is_ready() or not self.hardware.service_is_ready():
            self.reset()
            return
        if self.pending:
            if wall - self.sent > 1.5:
                self.reset()
                return
            if not all(f.done() for _, f in self.pending):
                return
            a, b = [f for _, f in self.pending]
            self.pending = []
            if a.exception() or b.exception():
                self.reset()
                return
            fields, parts = a.result().values, b.result().component
            identity = len(fields) == 2 and fields[0].string_value == 'empty_world'
            if self.profile:
                # 实验室只接受整机的默认出生点和显式腕部配置，普通入口仍限定空场。
                self.lab = fields[0].string_value == 'manipulation_lab' if fields else False
                identity = (len(fields) == 7 and fields[0].string_value in
                            ('empty_world', 'manipulation_lab') and fields[2].bool_value
                            and [v.double_value for v in fields[3:]] == [0., 0., .003, 0.])
            valid = (identity
                     and fields[1].bool_value and len(parts) == 1
                     and parts[0].name == 'EmbodiedBotSim' and parts[0].state.label == 'active')
            self.valid_until = wall + 2.5 if valid else 0.
        if wall - self.sent >= 1.:
            self.sent = wall
            names = ['world', 'use_control']
            if self.profile:
                names += ['arm_lab', 'spawn_x', 'spawn_y', 'spawn_z', 'spawn_yaw']
            request = GetParameters.Request(names=names)
            self.pending = [(self.world, self.world.call_async(request)),
                            (self.hardware, self.hardware.call_async(ListHardwareComponents.Request()))]


class Inputs:
    def __init__(self, node: Node, reset):
        self.reset_callback = reset
        self.clock = ClockWatch(positive(node, 'clock_timeout_s', 0.8))
        self.obs_timeout = positive(node, 'observation_timeout_s', 0.35)
        self.health_timeout = positive(node, 'health_timeout_s', 1.5)
        self.base = Window(STOP_WINDOW)
        self.arm = Window(positive(node, 'settle_s', 0.25, 2.))
        self.grip = Window(self.arm.duration)
        self.clear()
        node.create_subscription(Clock, '/clock', self.tick,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.source = node.create_subscription(
            RobotState, '/embodiedos/monitoring/observation', self.observe, 3)
        node.create_subscription(DiagnosticArray, '/diagnostics', self.diagnose, 5)

    def clear(self) -> None:
        self.obs = None
        self.system = self.controllers = None
        self.rx = self.health_rx = 0.
        self.health_stamp = Time().to_msg()
        self.base.clear()
        self.arm.clear()
        self.grip.clear()
        self.finger_velocity_valid = False
        self.fingers = ()
        self.q = ()

    def tick(self, msg: Clock) -> None:
        if self.clock.feed(seconds(msg.clock), time.monotonic()):
            self.clear()
            self.reset_callback()

    def diagnose(self, msg: DiagnosticArray) -> None:
        # controller_manager 也发布同一话题。只接收 Task 06 的同一组结论。
        items = {s.name: s for s in msg.status}
        if 'embodiedos/system' not in items:
            return
        stamp = seconds(msg.header.stamp)
        if stamp > self.clock.stamp + 0.05 or stamp < seconds(self.health_stamp):
            return
        self.health_rx, self.health_stamp = time.monotonic(), msg.header.stamp
        self.system = items['embodiedos/system']
        self.controllers = items.get('embodiedos/controllers')

    def observe(self, m: RobotState) -> None:
        t = seconds(m.header.stamp)
        if t > self.clock.stamp + 0.05 or (self.obs and t < seconds(self.obs.header.stamp)):
            return
        self.obs, self.rx = m, time.monotonic()
        j = m.joints
        pos = dict(zip(j.name, j.position))
        vel = dict(zip(j.name, j.velocity))
        required = (*ARM, *WHEELS, 'left_finger_joint')
        if (len(pos) != len(j.name) or len(j.position) != len(j.name)
                or not all(math.isfinite(pos.get(k, math.nan)) for k in required)):
            m.joints_valid = False
        self.q = tuple(pos[k] for k in ARM) if m.joints_valid else ()
        self.fingers = tuple(pos.get(k, math.nan) for k in FINGERS)
        # 双指均需实测，停止阈值 1 mm/s。独立旧版机械臂客户端不要求从动指输入。
        self.finger_velocity_valid = (len(j.velocity) == len(j.name) and all(
            math.isfinite(vel.get(k, math.nan)) for k in FINGERS))
        slow = (m.joints_valid and self.finger_velocity_valid
                and all(abs(vel.get(k, math.inf)) <= .001 for k in FINGERS))
        self.grip.update(seconds(j.header.stamp), self.valid_fingers() and slow)
        # 速度缺失仍可展示位置，但无法证明停止。重复时间戳不能累计窗口。
        arm_slow = all(abs(vel.get(k, math.inf)) <= STOP_SPEED for k in ARM)
        self.arm.update(seconds(j.header.stamp), m.joints_valid and arm_slow)
        twist = m.odometry.twist.twist
        stopped = (m.joints_valid and m.odom_valid and m.time_consistent
                   and all(abs(vel.get(k, math.inf)) <= WHEEL_STOP for k in WHEELS)
                   and math.hypot(twist.linear.x, twist.linear.y) < LINEAR_STOP
                   and abs(twist.angular.z) < ANGULAR_STOP)
        self.base.update(min(seconds(j.header.stamp), seconds(m.odometry.header.stamp)), stopped)

    def read(self, wall: float) -> tuple[RobotState, str]:
        # 每次读前复算截止时间。上次发布的对象不再修改，查询可以复用同一编号。
        t = self.clock.stamp
        out = RobotState()
        out.header.stamp = Time(seconds=t).to_msg()
        clock_ok = self.clock.state(wall) == 'ok'
        m = self.obs
        if m is not None:
            out.joints, out.odometry = m.joints, m.odometry
            out.joints_valid_until, out.odom_valid_until = m.joints_valid_until, m.odom_valid_until
            live = (clock_ok and wall - self.rx <= self.obs_timeout
                    and self.source.get_publisher_count() == 1)
            out.joints_valid = live and m.joints_valid and t <= seconds(m.joints_valid_until)
            out.odom_valid = live and m.odom_valid and t <= seconds(m.odom_valid_until)
            out.time_consistent = out.joints_valid and out.odom_valid and m.time_consistent
            out.base_stopped = out.time_consistent and self.base.ready
        out.health_stamp = self.health_stamp
        out.health_valid = (self.system is not None and wall - self.health_rx <= self.health_timeout
                            and t - seconds(self.health_stamp) <= self.health_timeout)
        if out.health_valid:
            out.health_level = self.system.level[0]
            out.controllers_ready = (self.controllers is not None and self.controllers.level == D.OK
                                     and self.controllers.message == 'ok')
        if not clock_ok:
            self.base.clear()
            self.arm.clear()
            self.grip.clear()
            return out, self.clock.state(wall).upper()
        if not out.joints_valid:
            self.arm.clear()
            self.grip.clear()
        if not out.time_consistent:
            self.base.clear()
            return out, 'UNSYNCED' if out.joints_valid and out.odom_valid else 'DATA_STALE'
        if not out.health_valid:
            return out, 'HEALTH_STALE'
        if not out.controllers_ready:
            return out, 'CONTROLLER_UNAVAILABLE'
        if self.system.level != D.OK or self.system.message != 'ok':
            return out, 'UNHEALTHY:' + self.system.message
        if not out.base_stopped:
            return out, 'BASE_MOVING'
        return out, ''

    def valid_fingers(self) -> bool:
        return (len(self.fingers) == 2 and self.finger_velocity_valid
                and all(-.00001 <= x <= .04001 for x in self.fingers)
                and abs(self.fingers[0] - self.fingers[1]) < .0015)

    def start_error(self, lab: bool = False) -> str:
        if not self.arm.ready:
            return 'ARM_NOT_STABLE'
        return '' if supported(self.q, lab) else 'UNSUPPORTED_START'
