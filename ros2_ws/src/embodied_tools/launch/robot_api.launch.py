"""只运行一个应用节点。仿真与监控沿用已有独立入口。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    values = {'state_hz': '10.0', 'observation_timeout_s': '0.35',
              'health_timeout_s': '1.5', 'clock_timeout_s': '0.8', 'settle_s': '0.25',
              'discovery_timeout_s': '2.0', 'accept_timeout_s': '2.0',
              'execution_timeout_s': '20.0', 'stop_timeout_s': '3.0'}
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in values.items()]
    params = {k: ParameterValue(LaunchConfiguration(k), value_type=float) for k in values}
    params.update(pick_config=ParameterValue(LaunchConfiguration('pick_config'), value_type=str),
                  scene_lab=ParameterValue(LaunchConfiguration('scene_lab'), value_type=bool),
                  use_moveit=ParameterValue(LaunchConfiguration('use_moveit'), value_type=bool),
                  arm_lab=ParameterValue(LaunchConfiguration('arm_lab'), value_type=bool),
                  mode=LaunchConfiguration('mode'), use_sim_time=LaunchConfiguration('use_sim_time'))
    return LaunchDescription([
        DeclareLaunchArgument('pick_config', default_value=''),
        DeclareLaunchArgument('scene_lab', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_moveit', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('arm_lab', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('mode', default_value='controlled', choices=['controlled', 'passive']),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true']),
        *args,
        Node(package='embodied_tools', executable='robot_api', parameters=[params],
             output='screen', sigterm_timeout='17'),
    ])
