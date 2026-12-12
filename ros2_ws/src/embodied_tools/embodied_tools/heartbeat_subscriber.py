"""订阅开发心跳，区分发布端序号与本地接收计数。"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import UInt64


class HeartbeatSubscriber(Node):
    def __init__(self) -> None:
        # 节点在已初始化的 ROS 上下文中注册，持有订阅和日志等资源。
        super().__init__('heartbeat_subscriber')
        self.received_count = 0
        # 深度 10 对应 KEEP_LAST，默认可靠性和持久性与 C++ 发布端兼容。
        # DDS 匹配后，新样本到达会令回调就绪，执行器负责调用它。
        self.subscription = self.create_subscription(
            UInt64, '/embodiedos/dev/heartbeat', self.on_heartbeat, 10
        )
        self.get_logger().info(f'Listening on {self.subscription.topic_name}')

    def on_heartbeat(self, message: UInt64) -> None:
        # 订阅端可能中途加入，首条序号不一定是 1。
        self.received_count += 1
        self.get_logger().info(
            f'Received sequence={message.data} count={self.received_count}'
        )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    try:
        node = HeartbeatSubscriber()
        try:
            # spin 阻塞等待并分派回调，Ctrl+C 可能同时触发上下文关闭。
            rclpy.spin(node)
        finally:
            node.destroy_node()  # 只释放此节点及其订阅。
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # 终端中断和上下文关闭都属于正常退出。
    finally:
        rclpy.try_shutdown()  # 如尚未 shutdown，关闭整个默认 ROS 上下文。
