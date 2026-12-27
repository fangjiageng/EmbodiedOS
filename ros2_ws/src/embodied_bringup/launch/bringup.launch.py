"""组合原入口，各子 Launch 的 mode、use_rviz 等参数只在各自作用域生效。"""
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_path as share
from embodied_control.isolation import local_environment
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            Shutdown, UnsetEnvironmentVariable)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def include(package: str, entry: str, **args) -> GroupAction:
    source = PythonLaunchDescriptionSource(str(share(package) / 'launch' / (entry + '.launch.py')))
    return GroupAction(actions=[IncludeLaunchDescription(source, launch_arguments=args.items())])


def view(controlled: bool, sensors: bool, lab: bool) -> list:
    # 复用原 RobotModel、TF 和交互视角，只替换展示话题和参考系。
    config = yaml.safe_load((share('embodied_description') / 'rviz/robot_description.rviz').read_text())
    manager = config['Visualization Manager']
    extra = yaml.safe_load((share('embodied_bringup') / 'config/displays.yaml').read_text())
    displays = [d for d in manager['Displays'] if not d['Class'].endswith('/PointStamped')]
    manager['Displays'] = displays
    tf = next(d for d in displays if d['Class'].endswith('/TF'))
    tf['Marker Scale'] = 0.9
    for frame in ('lidar_link', 'imu_link', 'camera_optical_frame'):
        tf['Frames'][frame] = {'Value': True}
    if lab:
        tf['Marker Scale'] = 0.45
        for frame in ('arm_base_link', 'tool0', 'left_pad', 'right_pad',
                      'grasp_frame', 'wrist_optical_frame'):
            tf['Frames'][frame] = {'Value': frame != 'wrist_optical_frame' or sensors}
        manager['Views']['Current']['Focal Point'] = {'X': .15, 'Y': 0., 'Z': .4}
    if sensors:
        displays.extend(extra['sensors'])
    if controlled:
        manager['Global Options']['Fixed Frame'] = 'odom'
        displays.extend(extra['controlled'])
    manager['Views']['Current']['Distance'] = 1.55 if lab else 4.5
    tmp = TemporaryDirectory(prefix='embodied_view_')
    path = Path(tmp.name) / 'robot.rviz'
    path.write_text(yaml.safe_dump(config))
    cleanup = OpaqueFunction(function=lambda context: tmp.cleanup())
    return [RegisterEventHandler(OnShutdown(on_shutdown=[cleanup])),
            Node(package='rviz2', executable='rviz2', parameters=[{'use_sim_time': True}],
                 arguments=['-d', str(path)], output='screen')]


def fail_fast(event, context):
    # 子 Launch 中的监控和 API 也必须受整机入口监督，防止启动失败后留下半套服务。
    if not context.is_shutdown and event.returncode != 0:
        raise RuntimeError(f'{event.process_name} exited with code {event.returncode}')


def start(context) -> list:
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    if arg('arm_lab') == 'true' and arg('world') == 'indoor_room':
        raise ValueError('arm_lab 只适用于默认空场或实验室')
    controlled = arg('use_control') == 'true'
    sensors = arg('use_sensors') == 'true'
    replay = arg('mode') == 'replay'
    mode = 'controlled' if controlled else 'passive'
    actions = [RegisterEventHandler(OnProcessExit(on_exit=fail_fast)),
               UnsetEnvironmentVariable('ROS_LOCALHOST_ONLY'),
               *(SetEnvironmentVariable(k, v) for k, v in local_environment().items()),
               LogInfo(msg=f"{arg('mode')} {arg('world')} {mode}, sensors={sensors}")]
    if not replay:
        args = {k: arg(k) for k in ('world', 'arm_lab', 'gui', 'use_control', 'use_sensors',
                                    'resolution', 'headless_rendering', 'paused')}
        actions += [include('embodied_simulation', 'simulation', use_rviz='false', **args),
                    include('embodied_tools', 'monitoring', mode=mode, use_sensors=arg('use_sensors')),
                    include('embodied_tools', 'robot_api', mode=mode, arm_lab=arg('arm_lab'))]
    if sensors:
        actions.append(Node(package='embodied_tools', executable='sensor_monitor',
                            parameters=[{'use_sim_time': True, 'resolution': arg('resolution'),
                                         'arm_lab': arg('arm_lab') == 'true'}],
                            output='screen', on_exit=[Shutdown(reason='sensor_monitor exited')]))
    if arg('use_rviz') == 'true':
        actions.extend(view(controlled, sensors, arg('arm_lab') == 'true'))
    return actions


def generate_launch_description() -> LaunchDescription:
    flags = dict(arm_lab='false', use_control='true', use_sensors='true', gui='false', use_rviz='false',
                 paused='false', headless_rendering='true')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim', choices=['sim', 'replay']),
        DeclareLaunchArgument('world', default_value='empty_world',
                              choices=['empty_world', 'indoor_room', 'manipulation_lab']),
        DeclareLaunchArgument('resolution', default_value='640x480', choices=['640x480', '320x240']),
        *(DeclareLaunchArgument(k, default_value=v, choices=['true', 'false'])
          for k, v in flags.items()),
        OpaqueFunction(function=start),
    ])
