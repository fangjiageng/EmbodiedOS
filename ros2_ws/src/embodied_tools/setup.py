"""安装 EmbodiedOS Python 工具并注册 ROS 2 可执行入口."""

from setuptools import setup

package_name = 'embodied_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/monitoring.yaml']),
        ('share/' + package_name + '/launch',
         ['launch/monitoring.launch.py', 'launch/robot_api.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EmbodiedOS',
    maintainer_email='maintainer@example.org',
    description='EmbodiedOS diagnostics, application API, heartbeat and TF tools.',
    license='All rights reserved',
    tests_require=['pytest'],
    # setuptools 将命令映射到模块的 main，setup.cfg 指定 ros2 run 的搜索目录。
    entry_points={
        'console_scripts': [
            'sensor_monitor = embodied_tools.sensor_monitor:main',
            'preset_client = embodied_tools.preset_client:main',
            'arm_state = embodied_tools.arm_state:main',
            'arm_plan = embodied_tools.arm_plan:main',
            'pick = embodied_tools.pick:main',
            'visual_pick = embodied_tools.visual_client:main',
            'gripper_client = embodied_tools.preset_client:gripper_main',
            'robot_api = embodied_tools.robot_api:main',
            'system_health_monitor = embodied_tools.system_health_monitor:main',
            'heartbeat_subscriber = embodied_tools.heartbeat_subscriber:main',
            'tf_inspector = embodied_tools.tf_inspector:main',
            'point_transform = embodied_tools.point_transform:main',
        ],
    },
)
