from setuptools import setup

name = 'embodied_perception'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                ('share/' + name, ['package.xml'])],
    install_requires=['setuptools'], tests_require=['pytest'],
    entry_points={'console_scripts': [
        'side_observer = embodied_perception.side:main',
        'camera = embodied_perception.camera:main',
        'objects = embodied_perception.objects:main',
    ]},
)
