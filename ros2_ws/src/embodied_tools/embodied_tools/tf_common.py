"""两个 TF 消费节点共用的启动参数、时效检查和执行器."""

import math
import re
import signal
from typing import Callable, TypeVar


from geometry_msgs.msg import TransformStamped

from rcl_interfaces.msg import ParameterDescriptor

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time

from tf2_ros import Buffer, TransformListener

T = TypeVar('T', str, float, bool)


def parameter(node: Node, name: str, default: T) -> T:
    """启动参数只读，避免修改参数后与已创建的订阅、定时器不一致."""
    return node.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value


def frame_id(value: str) -> str:
    """采用项目的相对名称约定，每段允许英文、数字和下划线."""
    if not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*(/[A-Za-z_][A-Za-z_0-9]*)*', value):
        raise ValueError(f'invalid frame ID {value!r}')
    return value


class Lookup:
    """监听同一棵树，查询时始终将源系中的数据表达在目标系中."""

    def __init__(self, node: Node) -> None:
        """绑定节点时钟并初始化查询参数."""
        self.node = node
        self.target = frame_id(parameter(node, 'target_frame', 'base_link'))
        seconds = parameter(node, 'lookup_timeout', 0.5)
        if not 0 <= seconds <= 5:
            raise ValueError('lookup_timeout must be in [0, 5] s')
        self.timeout = Duration(seconds=seconds)
        self.max_age = parameter(node, 'max_age', 1.0)
        if not math.isfinite(self.max_age) or self.max_age <= 0:
            raise ValueError('max_age must be positive and finite (s)')
        # Listener 订阅 /tf 和 /tf_static。Buffer 保存动态历史，按观测时刻插值。
        # 绑定节点时钟，ROS 时间倒退时由 TF2 清理旧缓存。
        self.buffer = Buffer(node=node)
        self.listener = TransformListener(self.buffer, node)

    def __call__(self, source: str, when: Time) -> TransformStamped:
        """按给定时间查找变换，拒绝过期的最新动态结果."""
        now = self.node.get_clock().now()
        if now.nanoseconds == 0:
            raise ValueError('waiting for ROS clock')
        # TF2 对相同名称直接返回单位变换，另查存在性以免未知名称误报成功。
        if source == self.target and not self.buffer._frameExists(source):
            raise ValueError(f'unconfirmed identity frame {source}')
        tf = self.buffer.lookup_transform(self.target, source, when, self.timeout)
        stamp = Time.from_msg(tf.header.stamp)
        # 只有最新动态链检查年龄。纯静态链的最新时间为零，历史查询遵守原时间。
        if not when.nanoseconds and stamp.nanoseconds:
            age = (self.node.get_clock().now() - stamp).nanoseconds / 1e9
            if abs(age) > self.max_age:
                raise ValueError(f'invalid latest TF age {age:.3f} s')
        return tf


def run(name: str, configure: Callable[[Node, Lookup], None], args: list[str] | None) -> int:
    """节点只持有一个监听器，先停止执行器再释放订阅和节点."""
    # 仿真 /clock 持续到达时，避免信号线程先销毁工作线程仍在使用的上下文。
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    running = True

    def stop(signum, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    # Buffer(node=...) 会创建查询树服务，使用节点私有名称避免多实例重名。
    node = Node(name, cli_args=['--ros-args', '-r', 'tf2_frames:=~/tf2_frames'])
    # 状态发布器用 TransformBroadcaster 发送活动边，StaticTransformBroadcaster
    # 发送固定边。本节点只监听，避免同一子系有多个变换来源。
    # 默认互斥组内最多一个业务回调等待 TF。Listener 使用独立可重入组，
    # 第二个线程可继续接收 TF，避免查询等待自己所在的执行线程。
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        lookup = Lookup(node)
        configure(node, lookup)
        executor.add_node(node)
        while running and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C 或 Launch 关闭上下文。
    except ValueError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        # 先将持续接收 /clock 的节点移出调度，再让已提交的回调通过取消息阶段。
        # Jazzy shutdown 会先释放执行器的唤醒句柄，最后才等待线程池退出。
        executor.remove_node(node)
        if rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
