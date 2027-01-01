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
import yaml


WORLDS = ['empty_world', 'indoor_room', 'manipulation_lab']
POSE = {'spawn_x': '0', 'spawn_y': '0', 'spawn_z': '0.003', 'spawn_yaw': '0'}


def on_exit(event, context):
    """服务端、桥或监视节点异常退出时让整个 launch 非零结束。"""
    if context.is_shutdown:
        return
    if event.returncode != 0:
        raise RuntimeError(f'{event.process_name} exited with code {event.returncode}')
    return [Shutdown(reason=f'{event.process_name} closed')]


def calibration_layout(scene):
    """只改启动前的副本。18 个靶面的中心由最终 SDF 的碰撞盒独立读回。"""
    for name in ('tray', 'cube', 'cylinder'):
        scene.remove(scene.find(f"model[@name='{name}']"))
    board = ET.SubElement(scene, 'model', name='calibration_board')
    ET.SubElement(board, 'static').text = 'true'
    link = ET.SubElement(board, 'link', name='board')

    def box(name, xyz, size, color):
        for tag in ('collision', 'visual'):
            shape = ET.SubElement(link, tag, name=name)
            ET.SubElement(shape, 'pose').text = ' '.join(map(str, xyz)) + ' 0 0 0'
            geom = ET.SubElement(ET.SubElement(shape, 'geometry'), 'box')
            ET.SubElement(geom, 'size').text = ' '.join(map(str, size))
        material = ET.SubElement(shape, 'material')
        for key in ('ambient', 'diffuse'):
            ET.SubElement(material, key).text = color + ' 1'

    # 每行按图像从左到右编号。高位靶取朝向机器人的前表面，其他靶取顶面。
    for row, x, pitch in [('N', .445, .055), ('M', .56, .08), ('F', .72, .11)]:
        for col in range(5):
            box(row + str(col), (x, (2-col)*pitch, .325), (.026, .026, .010), '1 0 1')
    for col in range(3):
        y = (1-col)*.20
        box('post'+str(col), (.855, y, .3445), (.03, .022, .049), '.05 .05 .05')
        box('H'+str(col), (.855, y, .385), (.03, .032, .032), '0 1 1')


def pick_layout(scene, config, empty):
    """在创建世界前重排原有模型。空抓仅省去物理方块，控制端使用同一名义输入。"""
    def model(name):
        return scene.find(f"model[@name='{name}']")

    def pose(tag, xyz):
        tag.find('pose').text = ' '.join(map(str, xyz)) + ' 0 0 0'

    height = config['surface']
    for link in model('workbench').findall('link'):
        # 将桌子长边转到机器人右侧，桌板边缘 y=-0.245，轮胎外缘 y=-0.2325。
        x, y = map(float, link.findtext('pose').split()[:2])
        top = link.get('name') == 'top'
        pose(link, [y, -0.515+x-.65, height-.025 if top else (height-.05)/2])
        for size in link.findall('*/geometry/box/size'):
            size.text = '1.10 0.54 0.05' if top else f'0.06 0.06 {height-.05}'
    pose(model('tray'), config['tray'])
    pose(model('cylinder'), [.35, -.58, height+.075])
    if not empty:
        start = config['start']
        pose(model('cube'), [*start[:2], start[2]+.005])
    # 接触反馈仅描述物体对，任务节点不读取接触点世界坐标。
    for name in ('tray', 'workbench', 'cube'):
        for link in model(name).findall('link'):
            if name == 'workbench' and link.get('name') != 'top':
                continue
            sensor = ET.SubElement(link, 'sensor', name='touch', type='contact')
            ET.SubElement(ET.SubElement(sensor, 'contact'), 'collision').text = (
                link.find('collision').get('name'))
    if empty:
        scene.remove(model('cube'))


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
    pick = arg('pick_layout')
    vision = arg('vision_lab') == 'true'
    if vision and arg('calibration') == 'true':
        raise ValueError('视觉实验和标定布局互斥')
    if vision or arg('calibration') == 'true':
        if (world != 'manipulation_lab' or not controlled or not sensors
                or arg('arm_lab') != 'true' or pick != 'off' or arg('resolution') != '640x480'):
            raise ValueError('相机实验需要独立腕部相机实验室及 640x480 原图')
        if vision:
            # 观察姿态就绪前保持空桌。专用模型名用于夹具核对隔离世界。
            for name in ('cube', 'cylinder'):
                scene.remove(scene.find(f"model[@name='{name}']"))
            scene.find("model[@name='workbench']").set('name', 'vision_workbench')
        else:
            calibration_layout(scene)
    if pick != 'off':
        if world != 'manipulation_lab' or not controlled or arg('arm_lab') != 'true':
            raise ValueError('pick_layout 需要受控实验室')
        if pick == 'visual' and (not sensors or arg('resolution') != '640x480'):
            raise ValueError('visual 需要 640x480 RGB-D')
        file = 'visual_pick.yaml' if pick == 'visual' else 'pick.yaml'
        pick_layout(scene, yaml.safe_load((share/'config'/file).read_text()), pick != 'cube')
        ET.SubElement(scene, "plugin", name="embodied::PickContacts",
                      filename=get_package_prefix("embodied_simulation")+"/lib/libpick_contacts.so")
    if sensors:
        # 在选中的世界副本里各加载一次系统。关闭时保持原世界和无渲染开销。
        for name in ('Sensors', 'Imu'):
            plugin = ET.SubElement(scene, 'plugin', name='gz::sim::systems::' + name,
                                   filename=f'gz-sim-{name.lower()}-system')
            if name == 'Sensors':
                ET.SubElement(plugin, 'render_engine').text = 'ogre2'
    if sensors or pick != 'off':
        tmp = TemporaryDirectory(prefix='embodied_world_')
        path = Path(tmp.name) / path.name
        root = ET.Element('sdf', version='1.11')
        root.append(scene)
        ET.ElementTree(root).write(path)
        extra.append(RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: tmp.cleanup())])))
    if sensors:
        if arg('headless_rendering') == 'true':
            options.append('--headless-rendering')
        width, height = arg('resolution').split('x')
        mappings.update(sensor_file=str(share / 'config/sensors.xacro'),
                        image_width=width, image_height=height)
    urdf = xacro.process_file(str(model), mappings=mappings).toxml()
    if pick != 'off':
        robot = ET.fromstring(urdf)
        if pick == 'visual':
            # 实验室的唯一 RGB-D 改为基座固定斜视。光心与光学轴共享同一外参。
            camera = robot.find("gazebo[@reference='tool0'][sensor]")
            camera.set('reference', 'arm_base_link')
            xyz = '0.06 -0.8 0.51'
            camera.find('sensor/pose').text = xyz + ' 0 0.8 1.5707963267948966'
            camera.find('sensor/gz_frame_id').text = 'side_optical_frame'
            joint = robot.find("joint[@name='wrist_optical_joint']")
            joint.set('name', 'side_optical_joint')
            joint.find('parent').set('link', 'arm_base_link')
            joint.find('origin').attrib.update(xyz=xyz, rpy='-2.3707963267948966 0 0')
            joint.find('child').set('link', 'side_optical_frame')
            robot.find("link[@name='wrist_optical_frame']").set('name', 'side_optical_frame')
        for side in ('left', 'right'):
            link = side + '_finger_link'
            gazebo = ET.SubElement(robot, 'gazebo', reference=link)
            sensor = ET.SubElement(gazebo, 'sensor', type='contact', name='touch')
            ET.SubElement(ET.SubElement(sensor, 'contact'), 'collision').text = link + '_collision'
        urdf = ET.tostring(robot, encoding='unicode')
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
    flags = {'vision_lab': 'false', 'calibration': 'false', 'arm_lab': 'false',
             'use_sensors': 'false',
             'headless_rendering': 'true', 'use_control': 'false', 'gui': 'true', 'paused': 'false',
             'use_rviz': 'false', 'bridge_joint_states': 'true'}
    return LaunchDescription([
        DeclareLaunchArgument('resolution', default_value='640x480',
                              choices=['640x480', '320x240']),
        DeclareLaunchArgument('pick_layout', default_value='off', choices=['off', 'cube', 'empty', 'visual']),
        DeclareLaunchArgument('world', default_value=WORLDS[0], choices=WORLDS),
        *(DeclareLaunchArgument(key, default_value=value, choices=['true', 'false'])
          for key, value in flags.items()),
        *(DeclareLaunchArgument(key, default_value=value) for key, value in POSE.items()),
        OpaqueFunction(function=start),
    ])
