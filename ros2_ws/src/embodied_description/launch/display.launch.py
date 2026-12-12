"""展示 EmbodiedBot 模型，关节状态只用于可视化."""

from ament_index_python.packages import get_package_share_path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import xacro


def generate_launch_description() -> LaunchDescription:
    """装配互斥的关节状态来源、模型发布和可选的 RViz2."""
    # 通过安装空间索引定位模型。直接调用 Xacro API，路径中的空格无需 Shell 转义。
    share = get_package_share_path('embodied_description')
    model = share / 'urdf' / 'embodied_bot.urdf.xacro'
    urdf = xacro.process_file(str(model)).toxml()
    use_gui = LaunchConfiguration('use_gui')
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}

    # zeros 是关节状态发布器的展示初值，避开零位腕部共轴，手指初始净开口 52 mm。
    # 参数只影响显示，不修改 URDF 关节坐标或定义控制系统 Home Pose。
    pose = {'zeros.arm_joint_2': 0.38, 'zeros.arm_joint_3': -0.68,
            'zeros.arm_joint_5': 0.58, 'zeros.left_finger_joint': 0.026}

    # LaunchDescription 收集命令行参数和各节点动作。两个条件互斥，确保
    # /joint_states 只有一个来源。状态发布器将模型和关节值转换为内部 TF。
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true', description='打开 RViz2'),
        DeclareLaunchArgument('use_gui', default_value='true', description='使用关节滑块'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='使用 /clock'),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[clock, {'robot_description': ParameterValue(urdf, value_type=str)}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
            condition=IfCondition(use_gui), parameters=[clock, pose],
        ),
        Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            condition=UnlessCondition(use_gui), parameters=[clock, pose],
        ),
        Node(
            package='rviz2', executable='rviz2',
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            arguments=['-d', str(share / 'rviz' / 'robot_description.rviz')], parameters=[clock],
        ),
    ])
