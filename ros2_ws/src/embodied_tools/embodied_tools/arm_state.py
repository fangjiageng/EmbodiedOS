"""用一条完整关节观测查询 TCP，同一次查询始终保留原始源戳。"""
import argparse
from dataclasses import dataclass
import time
from xml.etree.ElementTree import ParseError

from embodied_control.isolation import isolate
from embodied_control.manager import ARM
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .health import ClockWatch
from .kinematics import BASE, TCP, MAX_AGE, Model, errors, matrix, quaternion, sample
from .system_health_monitor import seconds

TF_WAIT = .12  # 单调秒，等更新的 TF 到达后插值到原始关节观察时刻


def tf_pose(tf) -> np.ndarray:
    p, q = tf.translation, tf.rotation
    return matrix([p.x, p.y, p.z], Rotation.from_quat([q.x, q.y, q.z, q.w]))


@dataclass(frozen=True)
class Snapshot:
    when: Time
    received: float
    q: dict[str, float]
    epoch: int


class Reader(Node):
    """只消费机器人描述、时钟、JointState 和 TF，没有控制客户端。"""

    def __init__(self):
        super().__init__('arm_state')
        self.clock = ClockWatch(MAX_AGE)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.model = self.latest = None
        self.epoch = self.last_ns = 0
        self.problem = 'waiting'
        self.create_subscription(Clock, '/clock', self.tick, qos_profile_sensor_data)
        self.create_subscription(String, '/robot_description', self.description, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.source = self.create_subscription(JointState, '/joint_states', self.receive, 5)

    def tick(self, msg: Clock) -> None:
        if self.clock.feed(seconds(msg.clock), time.monotonic()):
            self.epoch += 1
            self.latest = None
            self.last_ns = 0
            self.problem = 'clock_reset'
            self.tf.clear()

    def description(self, msg: String) -> None:
        self.epoch += 1
        self.latest = None
        self.model = Model(msg.data)

    def receive(self, msg: JointState) -> None:
        try:
            when = Time.from_msg(msg.header.stamp)
            if when.nanoseconds <= self.last_ns:
                raise ValueError('关节戳重复或回退')
            q = sample(msg.name, msg.position, seconds(msg.header.stamp), self.clock.stamp)
            self.last_ns = when.nanoseconds
            self.latest = Snapshot(when, time.monotonic(), q, self.epoch)
        except ValueError as exc:
            self.latest, self.problem = None, str(exc)

    def read_arm_state(self) -> Snapshot:
        now = time.monotonic()
        if self.clock.state(now) != 'ok':
            raise ValueError(self.clock.state(now))
        if not self.model or self.source.get_publisher_count() != 1:
            raise ValueError('缺少模型或关节来源不唯一')
        if not self.latest:
            raise ValueError(self.problem)
        self.age(self.latest)
        return self.latest

    def age(self, row: Snapshot) -> float:
        age = self.clock.stamp - row.when.nanoseconds * 1.e-9
        if (row.epoch != self.epoch or not -.05 <= age <= MAX_AGE
                or time.monotonic() - row.received > MAX_AGE):
            raise ValueError('关节观测过期或时钟回退')
        return age

    def report(self, reference: str) -> bool:
        """仅从命令行主循环调用。等待时继续处理时钟，避免在回调内嵌套 spin。"""
        row = self.read_arm_state()
        pose, width, shift = self.model.read(row.q, reference)
        until = time.monotonic() + TF_WAIT
        while not self.tf.can_transform(reference, TCP, row.when) and time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=.01)
        self.read_arm_state()
        stamp = row.when.nanoseconds * 1.e-9
        angles = {key: round(row.q[key], 6) for key in ARM}
        text = (f'{reference} -> {TCP} stamp={stamp:.9f} age_s={self.age(row):.4f} '
                f'q_rad={angles} xyz_m={pose[:3, 3]} xyzw={quaternion(pose)} '
                f'width_mm={width * 1000:.3f} center_shift_mm={shift * 1000:.3f} '
                'source=/joint_states FK=valid physical=unavailable')
        try:
            match = self.tf.lookup_transform(reference, TCP, row.when)
        except TransformException as exc:
            print(text, 'TF=unavailable', exc, flush=True)
            return False
        dist, angle = errors(pose, tf_pose(match.transform))
        print(text, f'TF=valid dt_s={seconds(match.header.stamp) - stamp:.6f} '
              f'error_mm={1000 * dist:.4f} error_deg={np.degrees(angle):.5f}', flush=True)
        return True


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--reference', choices=[BASE, 'base_link', 'base_footprint'], default=BASE)
    parser.add_argument('--watch', action='store_true')
    args = parser.parse_args(remove_ros_args()[1:])
    isolate()
    rclpy.init()
    node = Reader()
    deadline = time.monotonic() + 8.
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            try:
                matched = node.report(args.reference)
                if not args.watch:
                    return 0 if matched else 2
            except ValueError as exc:
                if time.monotonic() < deadline:
                    continue
                print('FK=invalid TF=unavailable physical=unavailable', exc, flush=True)
                if not args.watch:
                    return 1
            deadline = time.monotonic() + .5
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 0
    except (ParseError, ValueError) as exc:
        print('模型或观测错误', exc)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
