"""手动断流实验专用。只复制本域的真实里程计，绝不写回 /odom。"""

import os
import signal

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions


def main() -> None:
    if not int(os.getenv('ROS_DOMAIN_ID', '0')) or (
            os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise SystemExit('请先配置本机独立仿真域')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('monitoring_test_relay')
    pub = node.create_publisher(Odometry, '/test/monitoring/odom', 5)
    node.create_subscription(Odometry, '/odom', pub.publish, qos_profile_sensor_data)
    running = True

    def stop(signum, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    try:
        while running:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
