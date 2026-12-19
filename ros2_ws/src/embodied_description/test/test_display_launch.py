"""通过 ROS 2 CLI 启动已安装的无图形展示，使用 DDS 和 TF 验收."""

import os
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import pytest

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time

from sensor_msgs.msg import JointState

from std_msgs.msg import String

from tf2_ros import Buffer, TransformListener


def test_headless_display(monkeypatch: pytest.MonkeyPatch) -> None:
    """检查真实模型、关节状态与静态、动态变换."""
    # 独立域避免误收本机手动展示的数据。移除图形环境，验证无显示器也能启动。
    monkeypatch.setenv('ROS_DOMAIN_ID', str(20 + os.getpid() % 80))
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    for key in ('DISPLAY', 'WAYLAND_DISPLAY'):
        monkeypatch.delenv(key, raising=False)
    rclpy.init(args=[])
    node = rclpy.create_node('description_probe')
    process = None
    try:
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        descriptions, states = [], []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/robot_description', descriptions.append, qos)
        node.create_subscription(JointState, '/joint_states', states.append, 10)
        process = subprocess.Popen([
            'ros2', 'launch', 'embodied_description', 'display.launch.py',
            'use_rviz:=false', 'use_gui:=false',
        ], start_new_session=True)

        # 等待两次不同的动态 TF 时间戳，同时检查静态链，避免仅凭进程存活判定成功。
        wheels = ('front_left', 'front_right', 'rear_left', 'rear_right')
        # DDS 可能先送达关节消息，稍后才发现发布节点的名称。两者都就绪才验收。
        required = {'robot_state_publisher', 'joint_state_publisher'}
        stamps = set()
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            assert process.poll() is None, 'launch 提前退出'
            rclpy.spin_once(node, timeout_sec=0.2)
            if buffer.can_transform('base_footprint', 'tool0', Time()):
                tool = buffer.lookup_transform('base_footprint', 'tool0', Time())
                stamps.add(tool.header.stamp.sec * 10**9 + tool.header.stamp.nanosec)
            if (descriptions and len(states) >= 2 and len(stamps) >= 2
                    and required <= set(node.get_node_names())
                    and all(buffer.can_transform('base_link', c + '_wheel_link', Time())
                            for c in wheels)
                    and buffer.can_transform('base_link', 'camera_optical_frame', Time())
                    and buffer.can_transform('gripper_link', 'right_finger_link', Time())):
                break
        else:
            pytest.fail(f'等待模型超时，节点 {node.get_node_names()}，关节消息 {len(states)}，TF {stamps}')

        names = node.get_node_names()
        assert required <= set(names)
        assert not {'rviz', 'rviz2'} & set(names)
        assert not {'demo_odom', 'tf_inspector', 'tf_inspector_cpp', 'point_transform'} & set(names)
        assert not buffer.can_transform('odom', 'base_footprint', Time())
        assert node.count_publishers('/joint_states') == 1
        robot = ET.fromstring(descriptions[-1].data)
        assert robot.get('name') == 'embodied_bot' and len(robot.findall('link')) == 22
        state = dict(zip(states[-1].name, states[-1].position, strict=True))
        movable = {j.get('name') for j in robot.findall('joint') if j.get('type') != 'fixed'}
        assert state.keys() == movable and len(state) == len(states[-1].name) == 12
        # 逐个核对实际 JointState 和地面系下的轮心，防止遗漏或前后左右交换。
        for corner in wheels:
            assert state[corner + '_wheel_joint'] == pytest.approx(0)
            wheel = buffer.lookup_transform('base_footprint', corner + '_wheel_link', Time())
            xyz = wheel.transform.translation
            x = 0.18 if corner.startswith('front') else -0.18
            y = 0.21 if corner.endswith('left') else -0.21
            assert [xyz.x, xyz.y, xyz.z] == pytest.approx([x, y, 0.075])
        angles = [state[f'arm_joint_{n}'] for n in range(1, 7)]
        assert angles == pytest.approx([0, .38, -.68, 0, .58, 0])
        for side, sign in [('left', 1), ('right', -1)]:
            assert state[side + '_finger_joint'] == pytest.approx(.026)
            finger = buffer.lookup_transform('gripper_link', side + '_finger_link', Time())
            assert finger.transform.translation.y == pytest.approx(sign * .032)
        camera = buffer.lookup_transform('base_link', 'camera_optical_frame', Time())
        assert camera.transform.translation.x == pytest.approx(.280)
        tip = tool.transform.translation
        assert [tip.x, tip.y, tip.z] == pytest.approx([.31082452, 0, .53373474], abs=1e-6)
        listener.unregister()
    finally:
        # 启动器和子节点属于单独的进程组，失败时同样清理，不影响外部 ROS 程序。
        try:
            if process is not None:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                finally:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass  # 进程组已正常退出。
                    process.wait(timeout=3)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
