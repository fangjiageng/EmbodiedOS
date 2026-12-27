"""单个 Harmonic 世界，复用 EmbodiedBot 描述和内部 TF。"""

import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
from launch.actions import SetEnvironmentVariable, UnsetEnvironmentVariable
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


WORLDS = ['empty_world', 'indoor_room', 'manipulation_lab']
POSE = {'spawn_x': '0', 'spawn_y': '0', 'spawn_z': '0.003', 'spawn_yaw': '0'}


def on_exit(event, context):
    """服务端、桥或监视节点异常退出时让整个 launch 非零结束。"""
    if context.is_shutdown:
        return
    if event.returncode != 0:
        raise RuntimeError(f'{event.process_name} exited with code {event.returncode}')
    return [Shutdown(reason=f'{event.process_name} closed')]


def start(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    share = get_package_share_path('embodied_simulation')
    description = get_package_share_path('embodied_description')
    world = arg('world')
    path = share / 'worlds' / f'{world}.sdf'
    scene = ET.parse(path).find('world')
    if scene is None or scene.get('name') != world:
        raise ValueError(f'Invalid world in {path}, expected {world}')
    for key in POSE:
        if not math.isfinite(float(arg(key))):
            raise ValueError(f'{key} must be finite')

    # 只展开一次。生成节点订阅 RSP 持久发布的同一份 robot_description。
    model = description / 'urdf' / 'embodied_bot.urdf.xacro'
    controlled = arg('use_control') == 'true'
    mappings = {'simulation': 'true', 'arm_lab': arg('arm_lab')}
    server_env = {}
    if controlled:
        control = get_package_share_path('embodied_control')
        mappings.update(control_file=str(control / 'urdf/ros2_control.xacro'),
                        controllers_file=str(control / 'config/controllers.yaml'))
        # 支持独立的 vendor 安装前缀，只修改本次服务端的插件搜索路径。
        plugin = get_package_prefix('gz_ros2_control') + '/lib'
        server_env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(
            [plugin, os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')])
    sensors = arg('use_sensors') == 'true'
    extra = []
    options = []
    if sensors:
        # 在选中的世界副本里各加载一次系统。关闭时保持原世界和无渲染开销。
        for name in ('Sensors', 'Imu'):
            plugin = ET.SubElement(scene, 'plugin', name='gz::sim::systems::' + name,
                                   filename=f'gz-sim-{name.lower()}-system')
            if name == 'Sensors':
                ET.SubElement(plugin, 'render_engine').text = 'ogre2'
        tmp = TemporaryDirectory(prefix='embodied_world_')
        path = Path(tmp.name) / path.name
        root = ET.Element('sdf', version='1.11')
        root.append(scene)
        ET.ElementTree(root).write(path)
        extra.append(RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: tmp.cleanup())])))
        if arg('headless_rendering') == 'true':
            options.append('--headless-rendering')
        width, height = arg('resolution').split('x')
        mappings.update(sensor_file=str(share / 'config/sensors.xacro'),
                        image_width=width, image_height=height)
    urdf = xacro.process_file(str(model), mappings=mappings).toxml()
    clock = f'/world/{world}/clock'
    bridge = {}
    if not controlled and arg('bridge_joint_states') == 'true':
        bridge['config_file'] = str(share / 'config' / 'bridge.yaml')

    # 分开管理两个前台进程，服务端默认暂停，等创建和桥接就绪再决定是否运行。
    common = dict(output='screen', on_exit=on_exit, sigterm_timeout='5', sigkill_timeout='3')
    timed = {'use_sim_time': True}
    actions = [
        *extra,
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-v', '3', *options, str(path)],
                       additional_env=server_env, **common),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[timed, {'robot_description': ParameterValue(urdf, value_type=str)}],
             **common),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=[clock + '@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
             remappings=[(clock, '/clock')], name='clock_bridge', **common),
        Node(package='embodied_simulation', executable='robot_spawn.py',
             parameters=[timed, {'world': world, 'arm_lab': arg('arm_lab') == 'true',
                                 'paused': arg('paused') == 'true',
                                 'bridge_joint_states': bool(bridge), 'use_control': controlled,
                                 **{key: float(arg(key)) for key in POSE}}], **common),
    ]
    if controlled and arg('bridge_joint_states') == 'true':
        actions.insert(0, LogInfo(msg='use_control=true overrides bridge_joint_states=true; '
                                  'joint_state_broadcaster owns /joint_states'))
    if sensors:
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
                            name='sensor_bridge', parameters=[timed, {
                                'config_file': str(share / 'config/sensors.yaml')}], **common))
    if bridge:
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
                            name='joint_bridge', parameters=[bridge], **common))
    if arg('gui') == 'true':
        actions.append(ExecuteProcess(
            cmd=['gz', 'sim', '-g', '--gui-config', str(share / 'config/gui.config')],
            **common))
    if arg('use_rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', parameters=[timed],
                            arguments=['-d', str(description / 'rviz/robot_description.rviz')],
                            **common))
    if controlled:
        from embodied_control.isolation import local_environment
        actions = [UnsetEnvironmentVariable('ROS_LOCALHOST_ONLY'),
                   *(SetEnvironmentVariable(k, v) for k, v in local_environment().items()),
                   *actions]
    return actions


def generate_launch_description() -> LaunchDescription:
    flags = {'arm_lab': 'false', 'use_sensors': 'false', 'headless_rendering': 'true',
             'use_control': 'false', 'gui': 'true', 'paused': 'false', 'use_rviz': 'false',
             'bridge_joint_states': 'true'}
    return LaunchDescription([
        DeclareLaunchArgument('resolution', default_value='640x480',
                              choices=['640x480', '320x240']),
        DeclareLaunchArgument('world', default_value=WORLDS[0], choices=WORLDS),
        *(DeclareLaunchArgument(key, default_value=value, choices=['true', 'false'])
          for key, value in flags.items()),
        *(DeclareLaunchArgument(key, default_value=value) for key, value in POSE.items()),
        OpaqueFunction(function=start),
    ])
