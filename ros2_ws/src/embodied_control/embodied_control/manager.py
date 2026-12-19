"""Gazebo 内置控制管理器的启动与只读诊断。"""

from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_path
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .isolation import isolate

WHEELS = tuple(f'{end}_{side}_wheel_joint' for side in ('left', 'right')
               for end in ('front', 'rear'))
ARM = tuple(f'arm_joint_{i}' for i in range(1, 7))
FINGERS = ('left_finger_joint', 'right_finger_joint')
JOINTS = WHEELS + ARM + FINGERS
CLAIMS = {
    'joint_state_broadcaster': set(),
    'base_controller': {j + '/velocity' for j in WHEELS},
    'arm_controller': {j + '/position' for j in ARM},
    'gripper_controller': {FINGERS[0] + '/position'},
}
ARM_ACTION = '/arm_controller/follow_joint_trajectory'
GRIP_ACTION = '/gripper_controller/gripper_cmd'


def wait(node, predicate, stage, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError(f'等待 {stage} 超时')
        rclpy.spin_once(node, timeout_sec=0.04)


def query(node, srv, name):
    client = node.create_client(srv, '/controller_manager/' + name)
    try:
        wait(node, client.service_is_ready, name)
        future = client.call_async(srv.Request())
        wait(node, future.done, name + ' reply')
        return future.result()
    finally:
        node.destroy_client(client)


def hardware(node):
    parts = query(node, ListHardwareComponents, 'list_hardware_components').component
    if len(parts) != 1 or parts[0].name != 'EmbodiedBotSim' or parts[0].state.label != 'active':
        raise RuntimeError(f'仿真硬件未激活 {[(p.name, p.state.label) for p in parts]}')
    part = parts[0]
    expected = set().union(*CLAIMS.values())
    available = {i.name for i in part.command_interfaces if i.is_available}
    states = {i.name for i in part.state_interfaces if i.is_available}
    expected_states = {f'{j}/{k}' for j in JOINTS for k in ('position', 'velocity')}
    if available != expected or states != expected_states:
        raise RuntimeError(f'接口不匹配 commands={available ^ expected} states={states}')
    return part


def verify(node: Node) -> None:
    part = hardware(node)
    wait(node, lambda: 'controller_manager' in node.get_node_names(), 'ROS 图发现管理器')
    managers = node.get_node_names().count('controller_manager')
    if managers != 1:
        raise RuntimeError(f'期望唯一 controller_manager，发现 {managers}')
    node.get_logger().info(f'managers={managers} hardware={part.name} {part.state.label}')
    components = query(node, ListControllers, 'list_controllers').controller
    actual = {c.name: set(c.claimed_interfaces) for c in components if c.state == 'active'}
    for c in components:
        node.get_logger().info(f'{c.name} {c.type} {c.state} {list(c.claimed_interfaces)}')
    missing = [i.name for i in part.command_interfaces if not i.is_claimed]
    if missing:
        raise RuntimeError(f"资源认领异常，未认领命令接口 {missing}")
    if actual != CLAIMS or len(components) != len(CLAIMS):
        raise RuntimeError(f'控制器或资源认领异常，实际 active={actual}')
    arm = ActionClient(node, FollowJointTrajectory, ARM_ACTION)
    grip = ActionClient(node, ParallelGripperCommand, GRIP_ACTION)
    stamps = {}
    subs = [
        node.create_subscription(JointState, '/joint_states', lambda m: stamps.update(
            joints=m.header.stamp) if set(m.name) == set(JOINTS) and len(m.position) == 12 else None, 5),
        node.create_subscription(Odometry, '/odom', lambda m: stamps.update(odom=m.header.stamp), 5),
    ]
    try:
        wait(node, lambda: arm.server_is_ready() and grip.server_is_ready(), '两路 Action')
        wait(node, lambda: len(stamps) == 2, '有效 /joint_states 和 /odom，请确认仿真运行中')
        node.get_logger().info(f'feedback={stamps}')
    finally:
        arm.destroy()
        grip.destroy()
        for sub in subs:
            node.destroy_subscription(sub)


def activate(node: Node) -> None:
    """先验证硬件，再顺序激活广播器和执行器。spawner 退出后核对实际认领。"""
    hardware(node)
    spawner = Path(get_package_prefix('controller_manager')) / 'lib/controller_manager/spawner'
    config = get_package_share_path('embodied_control') / 'config/controllers.yaml'
    actuators = ['base_controller', 'arm_controller', 'gripper_controller']
    for names in (['joint_state_broadcaster'], actuators):
        args = [str(spawner), *names, '-p', str(config), '--controller-manager-timeout', '10',
                '--switch-timeout', '8', '--service-call-timeout', '8']
        if 'base_controller' in names:
            args.extend(['--activate-as-group', '--controller-ros-args',
                         '-r /base_controller/cmd_vel:=/cmd_vel -r /base_controller/odom:=/odom'])
        subprocess.run(args, check=True, timeout=30)
    verify(node)


def main() -> None:
    isolate()
    rclpy.init()
    node = Node('control_check', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    try:
        verify(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
