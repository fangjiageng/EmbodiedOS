"""将带有源坐标系和观测时间的三维点转换到目标坐标系."""

from math import isfinite

from embodied_tools.tf_common import Lookup, frame_id, parameter, run

from geometry_msgs.msg import PointStamped

from rclpy.node import Node
from rclpy.time import Time

from tf2_geometry_msgs import do_transform_point

from tf2_ros import TransformException


def configure(node: Node, lookup: Lookup) -> None:
    """创建输入订阅和输出发布端."""
    incoming = parameter(node, 'input_topic', '/embodiedos/dev/input_point')
    outgoing = parameter(node, 'output_topic', '/embodiedos/dev/transformed_point')
    if node.resolve_topic_name(incoming) == node.resolve_topic_name(outgoing):
        raise ValueError('input_topic and output_topic must differ after remapping')
    publisher = node.create_publisher(PointStamped, outgoing, 10)

    def convert(message: PointStamped) -> None:
        header, point = message.header, message.point
        try:
            source = frame_id(header.frame_id)
            if not all(map(isfinite, (point.x, point.y, point.z))):
                raise ValueError('non-finite input point')
            if header.stamp.sec < 0 or header.stamp.nanosec >= 10**9:
                raise ValueError('invalid observation time')
            # 非零时间只查原观测时刻，失败时禁止回退到最新值。
            when = Time.from_msg(header.stamp)
            tf = lookup(source, when)
            # 标准接口执行 R*p+t，改变坐标表达，同一物体在空间中的位置不变。
            result = do_transform_point(message, tf)
            if when.nanoseconds:
                result.header.stamp = header.stamp
            if not all(map(isfinite, (result.point.x, result.point.y, result.point.z))):
                raise ValueError('non-finite transformed point')
        except (TransformException, ValueError) as error:
            node.get_logger().warning(
                f'drop {header.frame_id!r} -> {lookup.target} ({type(error).__name__}) '
                f'timeout={lookup.timeout.nanoseconds/1e9:g}s {error}', throttle_duration_sec=2.0)
            return
        publisher.publish(result)

    node.create_subscription(PointStamped, incoming, convert, 10)


def main(args: list[str] | None = None) -> int:
    """运行节点直到收到退出信号."""
    return run('point_transform', configure, args)
