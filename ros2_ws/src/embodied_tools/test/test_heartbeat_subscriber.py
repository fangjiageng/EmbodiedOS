import rclpy
from std_msgs.msg import UInt64

from embodied_tools.heartbeat_subscriber import HeartbeatSubscriber


def test_count_is_independent_of_sequence() -> None:
    # 模拟晚加入和跳号，确认计数只依赖实际收到的消息条数。
    rclpy.init(args=[])
    try:
        node = HeartbeatSubscriber()
        try:
            assert node.subscription.topic_name == '/embodiedos/dev/heartbeat'
            assert node.received_count == 0
            node.on_heartbeat(UInt64(data=42))
            node.on_heartbeat(UInt64(data=47))
            assert node.received_count == 2
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
