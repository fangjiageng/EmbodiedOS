"""开发演示专用。真实里程计接入后必须关闭固定 odom."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """复用展示入口，按开关附加演示节点."""
    # 原展示入口声明 use_gui、use_rviz 和 use_sim_time，所有节点共用时钟选择。
    display = Path(__file__).with_name('display.launch.py')
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    demo = IfCondition(LaunchConfiguration('use_demo_odom'))
    actions = [
        DeclareLaunchArgument('use_demo_odom', default_value='true'),
        DeclareLaunchArgument('demo_odom_x', default_value='0.0', description='测试原点 X (m)'),
        DeclareLaunchArgument('demo_odom_y', default_value='0.0', description='测试原点 Y (m)'),
        DeclareLaunchArgument('demo_odom_yaw', default_value='0.0', description='测试偏航 (rad)'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(display))),
        LogInfo(condition=demo, msg='DEMO ONLY: fixed odom -> base_footprint, no odometry'),
        # 仅给整棵树补一条外部固定边。内部静态和动态边都归 robot_state_publisher。
        Node(package='tf2_ros', executable='static_transform_publisher', name='demo_odom',
             condition=demo, parameters=[clock], arguments=[
                 '--frame-id', 'odom', '--child-frame-id', 'base_footprint',
                 '--x', LaunchConfiguration('demo_odom_x'),
                 '--y', LaunchConfiguration('demo_odom_y'),
                 '--yaw', LaunchConfiguration('demo_odom_yaw')]),
    ]
    for option, default, package, executable in [
        ('use_python_inspector', 'true', 'embodied_tools', 'tf_inspector'),
        ('use_cpp_inspector', 'false', 'embodied_core', 'tf_inspector_cpp'),
        ('use_point_transform', 'true', 'embodied_tools', 'point_transform'),
    ]:
        actions.append(DeclareLaunchArgument(option, default_value=default))
        actions.append(Node(package=package, executable=executable, parameters=[clock],
                            condition=IfCondition(LaunchConfiguration(option)), output='screen'))
    return LaunchDescription(actions)
