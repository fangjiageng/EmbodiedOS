"""只启动两个观察者。可以单独停止一侧来验证失联与恢复。"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.actions import UnsetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context) -> list:
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    config = get_package_share_path('embodied_tools') / 'config/monitoring.yaml'
    common = {'mode': arg('mode'), 'use_sim_time': arg('use_sim_time') == 'true',
              'bridge_joint_states': arg('bridge_joint_states') == 'true'}
    # 与 Task 05 的默认 ROS 域一致，显式传入的隔离域优先。监控不接入 Gazebo Transport。
    domain = os.environ.get('ROS_DOMAIN_ID') or '97'
    if int(domain) == 0:
        raise ValueError('请在非零独立 ROS_DOMAIN_ID 中运行监控')
    actions = [UnsetEnvironmentVariable('ROS_LOCALHOST_ONLY'),
               SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
               SetEnvironmentVariable('ROS_DOMAIN_ID', domain)]
    if arg('start_core') == 'true':
        # 显式名称和命名空间让 launch_ros 把覆盖值写入和 YAML 相同的节点键。
        # 未指定时生成的通配键优先级低于 /robot_state_monitor 的专属配置。
        overrides = dict(common)
        if arg('max_skew_s'):
            overrides['max_skew_s'] = float(arg('max_skew_s'))
        actions.append(Node(package='embodied_core', executable='robot_state_monitor',
                            name='robot_state_monitor', namespace='/',
                            parameters=[str(config), overrides], output='screen',
                            remappings=[('/odom', arg('odom_topic'))]))
    if arg('start_health') == 'true':
        health = dict(common, use_sensors=arg('use_sensors') == 'true')
        actions.append(Node(package='embodied_tools', executable='system_health_monitor',
                            name='system_health_monitor', namespace='/',
                            parameters=[str(config), health], output='screen'))
    return actions


def generate_launch_description() -> LaunchDescription:
    flags = ['use_sim_time', 'bridge_joint_states', 'start_core', 'start_health']
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='controlled', choices=['controlled', 'passive']),
        DeclareLaunchArgument('use_sensors', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('max_skew_s', default_value=''),
        *(DeclareLaunchArgument(k, default_value='true', choices=['true', 'false']) for k in flags),
        OpaqueFunction(function=start),
    ])
