from setuptools import setup

name = 'embodied_control'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', ['config/controllers.yaml']),
        ('share/' + name + '/urdf', ['urdf/ros2_control.xacro']),
    ],
    install_requires=['setuptools'],
    tests_require=["pytest"],
    maintainer='EmbodiedOS', maintainer_email='maintainer@example.org',
    description='Gazebo ros2_control bringup and supervised simulation exercises.',
    license='All rights reserved',
    entry_points={'console_scripts': [
        'control_check = embodied_control.manager:main',
        'control_demo = embodied_control.demo:main',
        'keyboard = embodied_control.keyboard:main',
    ]},
)
