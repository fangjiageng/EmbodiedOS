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


def view(controlled: bool, sensors: bool, lab: bool, moveit: bool) -> list:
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
    if moveit:
        displays.append({'Class': 'moveit_rviz_plugin/PlanningScene', 'Name': 'Lab scene',
                         'Enabled': True, 'Planning Scene Topic': '/monitored_planning_scene',
                         'Scene Robot': {'Show Robot Visual': False}})
        # 仅显示经复验的轨迹和 TCP 目标。真实 RobotModel 始终跟随 /joint_states。
        displays.extend([
            {'Class': 'moveit_rviz_plugin/Trajectory', 'Name': 'Preview only', 'Enabled': True,
             'Trajectory Topic': '/robot/preview', 'Robot Alpha': .45, 'Color Enabled': True,
             'Use Sim Time': True, 'State Display Time': '0.05 s', 'Loop Animation': True,
             'Interrupt Display': True},
            {'Class': 'rviz_default_plugins/Pose', 'Name': 'TCP goal', 'Enabled': True,
             'Shape': 'Axes', 'Axes Length': .11, 'Axes Radius': .005,
             'Topic': {'Value': '/robot/tcp_goal', 'Durability Policy': 'Transient Local'}}])
    if sensors:
        displays.extend(extra['sensors'])
        if lab:
            displays.append({'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
                             'Name': 'RGB-D measurements',
                             'Topic': {'Value': '/camera/measurements'}})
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
    moveit = arg('use_moveit') == 'true'
    if moveit and (arg('world') not in ('empty_world', 'manipulation_lab') or not controlled or replay):
        raise ValueError('MoveIt 入口仅支持受控空场或实验室')
    managed = 'true' if moveit and arg('world') == 'manipulation_lab' else 'false'
    pick = arg('pick_layout') != 'off'
    visual = arg('pick_layout') == 'visual'
    config = 'visual_pick.yaml' if visual else 'pick.yaml'
    if pick and managed != 'true':
        raise ValueError('pick_layout 仅用于受管 manipulation_lab')
    camera_lab = arg('calibration') == 'true' or arg('vision_lab') == 'true'
    if camera_lab and (moveit or replay or not sensors or not controlled
                       or arg('world') != 'manipulation_lab'):
        raise ValueError('相机实验仅支持独立的受控实验室和 RGB-D')
    lab = 'true' if moveit or camera_lab else arg('arm_lab')
    mode = 'controlled' if controlled else 'passive'
    actions = [RegisterEventHandler(OnProcessExit(on_exit=fail_fast)),
               UnsetEnvironmentVariable('ROS_LOCALHOST_ONLY'),
               *(SetEnvironmentVariable(k, v) for k, v in local_environment().items()),
               LogInfo(msg=f"{arg('mode')} {arg('world')} {mode}, sensors={sensors}")]
    if not replay:
        args = {k: arg(k) for k in ('world', 'arm_lab', 'gui', 'use_control', 'use_sensors',
                                    'resolution', 'headless_rendering', 'paused')}
        args['arm_lab'] = lab
        args['pick_layout'] = arg('pick_layout')
        args['calibration'] = arg('calibration')
        args['vision_lab'] = arg('vision_lab')
        actions += [include('embodied_simulation', 'simulation', use_rviz='false', **args),
                    include('embodied_tools', 'monitoring', mode=mode, use_sensors=arg('use_sensors')),
                    include('embodied_tools', 'robot_api', mode=mode, arm_lab=lab,
                            use_moveit=arg('use_moveit'), scene_lab=managed,
                            pick_config=str(share('embodied_simulation')/'config'/config)
                            if pick else '')]
        if moveit:
            actions.append(include('embodied_moveit_config', 'move_group', scene_lab=managed))
    if visual:
        actions.append(Node(package='embodied_perception', executable='side_observer',
                            parameters=[{'use_sim_time': True, 'capture_dir': arg('capture_dir')}], output='screen',
                            on_exit=[Shutdown(reason='side_observer exited')]))
    if sensors:
        actions.append(Node(package='embodied_tools', executable='sensor_monitor',
                            parameters=[{'use_sim_time': True, 'resolution': arg('resolution'),
                                         'arm_lab': lab == 'true', 'side_camera': visual}],
                            output='screen', on_exit=[Shutdown(reason='sensor_monitor exited')]))
    if arg('use_rviz') == 'true':
        actions.extend(view(controlled, sensors, lab == 'true', moveit))
    return actions


def generate_launch_description() -> LaunchDescription:
    flags = dict(vision_lab='false', calibration='false',
                 use_moveit='false', arm_lab='false', use_control='true',
                 use_sensors='true', gui='false', use_rviz='false',
                 paused='false', headless_rendering='true')
    return LaunchDescription([
        DeclareLaunchArgument('capture_dir', default_value=''),
        DeclareLaunchArgument('pick_layout', default_value='off', choices=['off', 'cube', 'empty', 'visual']),
        DeclareLaunchArgument('mode', default_value='sim', choices=['sim', 'replay']),
        DeclareLaunchArgument('world', default_value='empty_world',
                              choices=['empty_world', 'indoor_room', 'manipulation_lab']),
        DeclareLaunchArgument('resolution', default_value='640x480', choices=['640x480', '320x240']),
        *(DeclareLaunchArgument(k, default_value=v, choices=['true', 'false'])
          for k, v in flags.items()),
        OpaqueFunction(function=start),
    ])
