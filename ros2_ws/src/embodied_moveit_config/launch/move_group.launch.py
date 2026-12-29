"""只加载规划能力。机器人描述由已有 RSP 持久发布，避免多份 Xacro 参数漂移。"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def generate_launch_description():
    config = get_package_share_path('embodied_moveit_config') / 'config'

    def load(name):
        return yaml.safe_load((config / (name + '.yaml')).read_text())

    # 除关闭轨迹执行开关，再移除直接执行与写场景的能力。客户端只调用规划服务。
    disabled = ['MoveGroupExecuteTrajectoryAction', 'MoveGroupExecuteService',
                'MoveGroupMoveAction', 'ApplyPlanningSceneService', 'LoadGeometryFromFileService']
    params = {
        'use_sim_time': True,
        'robot_description_semantic': ParameterValue(
            (config / 'embodied_bot.srdf').read_text(), value_type=str),
        'robot_description_kinematics': load('kinematics'),
        'robot_description_planning': load('joint_limits'),
        'publish_robot_description_semantic': True,
        'allow_trajectory_execution': False,
        'disable_capabilities': ' '.join('move_group/' + item for item in disabled),
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': load('ompl_planning'),
    }
    # Jazzy 2.12.4 在销毁 CallbackGroup 前卸载能力库会引发 SIGSEGV。
    # 仅给此子进程保留库引用到退出，不改变其他节点或宿主的加载环境。
    prefix = get_package_prefix('moveit_ros_move_group')
    library = prefix + '/lib/libmoveit_move_group_default_capabilities.so'
    env = {'LD_PRELOAD': library + ' ' + os.environ.get('LD_PRELOAD', '')}
    return LaunchDescription([Node(
        package='moveit_ros_move_group', executable='move_group', additional_env=env, output='screen',
        parameters=[params], on_exit=[Shutdown(reason='move_group exited')])])
