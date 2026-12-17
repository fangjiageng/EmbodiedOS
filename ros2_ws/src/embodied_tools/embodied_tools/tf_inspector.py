"""周期输出从源坐标系到目标坐标系的 TF."""

from math import asin, atan2

from embodied_tools.tf_common import Lookup, frame_id, parameter, run

from geometry_msgs.msg import Quaternion

from rclpy.node import Node
from rclpy.time import Time

from tf2_ros import TransformException


def rpy(q: Quaternion) -> tuple[float, float, float]:
    """从单位四元数提取固定轴 RPY，仅供调试，俯仰接近直角时表示不唯一."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return (atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)),
            asin(max(-1.0, min(1.0, 2*(w*y - z*x)))),
            atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))


def configure(node: Node, lookup: Lookup) -> None:
    """校验查询选项并注册 ROS 定时器."""
    source = frame_id(parameter(node, 'source_frame', 'tool0'))
    frequency = parameter(node, 'query_frequency', 1.0)
    if not 0.01 <= frequency <= 100:
        raise ValueError('query_frequency must be in [0.01, 100] Hz')
    latest = parameter(node, 'query_latest', True)

    def inspect() -> None:
        # 零表示整条链最新公共时间。查询当前时刻时可能需要等下一帧进入缓存。
        when = Time() if latest else node.get_clock().now()
        try:
            tf = lookup(source, when)
        except (TransformException, ValueError) as error:
            node.get_logger().warning(
                f'{source} -> {lookup.target} lookup failed ({type(error).__name__}) '
                f'timeout={lookup.timeout.nanoseconds/1e9:g}s {error}', throttle_duration_sec=2.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        roll, pitch, yaw = rpy(q)
        stamp = tf.header.stamp
        node.get_logger().info(
            f'{source} -> {lookup.target} stamp={stamp.sec}.{stamp.nanosec:09d} '
            f'xyz=({t.x:.9f},{t.y:.9f},{t.z:.9f}) '
            f'xyzw=({q.x:.9f},{q.y:.9f},{q.z:.9f},{q.w:.9f}) '
            f'rpy=({roll:.6f},{pitch:.6f},{yaw:.6f})')

    node.create_timer(1 / frequency, inspect)


def main(args: list[str] | None = None) -> int:
    """运行节点直到收到退出信号."""
    return run('tf_inspector', configure, args)
