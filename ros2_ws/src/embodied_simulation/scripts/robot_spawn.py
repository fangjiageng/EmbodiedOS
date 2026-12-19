#!/usr/bin/env python3
"""等待首帧并创建机器人，在世界重置后按需恢复动态实体。"""

import math
import signal
import time
from typing import Callable
from xml.etree import ElementTree as ET

from google.protobuf.message import Message
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node as Transport
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String

ROBOT = 'embodied_bot'
TIMEOUT = 25.0


class RobotSpawn(Node):
    def __init__(self) -> None:
        super().__init__('robot_spawn', automatically_declare_parameters_from_overrides=True)
        self.gz = Transport()
        self.prefix = '/world/' + self.get_parameter('world').value + '/'
        self.xml = ''
        self.stopping = False
        self.create_subscription(
            String, '/robot_description', self.description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def description(self, msg: String) -> None:
        self.xml = msg.data
        self.expected = {j.get('name') for j in ET.fromstring(self.xml).findall('joint')
                         if j.get('type') != 'fixed'}

    def clock(self, msg: Clock) -> None:
        self.stamp = (msg.clock.sec, msg.clock.nanosec)

    def joints(self, msg: JointState) -> None:
        if (self.xml and self.expected == set(msg.name)
                and len(msg.position) == len(msg.name)
                and all(map(math.isfinite, msg.position))):
            self.received = True

    def request_stop(self, signum: int, frame) -> None:
        # 信号可能打断 pybind11 取消息，直接抛 KeyboardInterrupt 会破坏类型转换。
        # 只置位，在主线程的 ROS / Gazebo 调用边界退出。
        self.stopping = True

    def check_stop(self) -> None:
        if self.stopping:
            raise ExternalShutdownException()

    def wait(self, predicate: Callable[[], bool], what: str) -> None:
        # 暂停时 ROS 时间可能停在零，所有等待都共享单调墙钟截止时间。
        self.check_stop()
        while not predicate():
            if time.monotonic() >= self.deadline:
                raise TimeoutError(f'{self.prefix} timeout waiting for {what}')
            rclpy.spin_once(self, timeout_sec=0.05)
            self.check_stop()

    def request(self, path: str, req: Message, result: type[Message] = Boolean) -> Message:
        self.check_stop()
        service = self.prefix + path
        ok, reply = self.gz.request(service, req, type(req), result, 3000)
        self.check_stop()
        if not ok or (result == Boolean and not reply.data):
            raise RuntimeError(f'{service} failed or timed out')
        return reply

    def exists(self) -> bool:
        models = self.request('scene/info', Empty(), Scene).model
        names = [m.name for m in models if m.name.startswith(ROBOT)]
        if names and names != [ROBOT]:
            raise RuntimeError(f'Unexpected robot entities {names}')
        return bool(names)

    def spawn(self, initial: bool) -> None:
        self.deadline = time.monotonic() + TIMEOUT
        self.wait(lambda: bool(self.xml), '/robot_description')
        self.wait(lambda: {self.prefix + s for s in ('create', 'scene/info', 'control')}
                  <= set(self.gz.service_list()), 'Gazebo create, scene/info, control')
        if self.exists():
            if initial:
                raise RuntimeError(f'{ROBOT} already exists')
            return

        # 绝对世界位姿，yaw 绕 +Z。创建请求只发一次，服务接受后还需查场景。
        req = EntityFactory(name=ROBOT, sdf=self.xml, allow_renaming=False)
        pos = req.pose.position
        pos.x, pos.y, pos.z = (self.get_parameter('spawn_' + axis).value for axis in 'xyz')
        half = self.get_parameter('spawn_yaw').value / 2
        req.pose.orientation.z = math.sin(half)
        req.pose.orientation.w = math.cos(half)
        self.request('create', req)
        self.wait(self.exists, ROBOT)

        # 在确认新实体后才开始检查首帧，避免误用重置前遗留的消息。
        # 接收后释放临时订阅，稳态不再重复解析每个物理步的全部关节。
        self.stamp = None
        clock_sub = self.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
        self.wait(lambda: self.stamp is not None, '/clock')
        self.destroy_subscription(clock_sub)
        if self.get_parameter('bridge_joint_states').value:
            self.received = False
            joints_sub = self.create_subscription(
                JointState, '/joint_states', self.joints, qos_profile_sensor_data)
            self.wait(lambda: self.received, '/joint_states')
            self.destroy_subscription(joints_sub)
        if self.get_parameter('use_control').value:
            # 控制器切换必须有物理步进。启动阶段只允许零位保持，激活后再兑现暂停。
            from embodied_control.manager import activate
            self.request('control', WorldControl(pause=False))
            activate(self)
            if self.get_parameter('paused').value:
                self.request('control', WorldControl(pause=True))
        elif initial and not self.get_parameter('paused').value:
            self.request('control', WorldControl(pause=False))
        self.get_logger().info(f'{self.prefix}{ROBOT} ready, initial={initial}')

    def run(self) -> None:
        self.spawn(initial=True)
        signal.signal(signal.SIGINT, self.request_stop)
        signal.signal(signal.SIGTERM, self.request_stop)
        # reset.all 会异步移除动态创建的实体。时钟可能先回零，甚至从零重置到零。
        # 用墙钟低频只读查询场景；确认缺失后才补建，绝不重复写入现有模型位姿。
        while rclpy.ok():
            check_at = time.monotonic() + 0.5
            while rclpy.ok() and time.monotonic() < check_at:
                rclpy.spin_once(self, timeout_sec=0.1)
                self.check_stop()
            if rclpy.ok() and not self.exists():
                if self.get_parameter('use_control').value:
                    # reset.all 会先删除动态实体，又可能重新构造插件。禁止给旧管理器补建。
                    # 让 RSP 保持在线直至服务端处理完本次控制请求，随后整组退出。
                    self.get_logger().warning('Controlled reset: restart launch for a clean world')
                    self.request('control', WorldControl(pause=True))
                    self.stamp = None
                    self.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
                    self.deadline = time.monotonic() + 10
                    self.wait(lambda: self.stamp is not None, 'reset clock')
                    return
                self.spawn(initial=False)


def main() -> None:
    # 主线程退出 spin 后再释放订阅，避免时钟回调和信号线程同时销毁上下文。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = RobotSpawn()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
