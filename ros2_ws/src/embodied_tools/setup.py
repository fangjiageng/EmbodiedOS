from setuptools import setup

package_name = 'embodied_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EmbodiedOS',
    maintainer_email='maintainer@example.org',
    description='Python tools for checking EmbodiedOS ROS 2 communication.',
    license='All rights reserved',
    tests_require=['pytest'],
    # setuptools 将命令映射到模块的 main，setup.cfg 指定 ros2 run 的搜索目录。
    entry_points={
        'console_scripts': [
            'heartbeat_subscriber = embodied_tools.heartbeat_subscriber:main',
        ],
    },
)
