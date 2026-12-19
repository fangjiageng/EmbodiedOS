"""接口声明、限位、时间和峰值速度的本地检查，无需控制器上线。"""

import math
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
from embodied_control.demo import READY, STOWED, trajectory, validate
from embodied_control.manager import ARM, CLAIMS, FINGERS, JOINTS
import pytest
import xacro
import yaml


def test_interfaces():
    share = get_package_share_path('embodied_control')
    config = share / 'config/controllers.yaml'
    doc = xacro.process_file(str(share / 'urdf/ros2_control.xacro'),
                             mappings={'controllers_file': str(config)})
    robot = ET.fromstring(doc.toxml())
    joints = robot.findall('ros2_control/joint')
    assert [j.get('name') for j in joints] == list(JOINTS)
    for j in joints:
        assert {s.get('name') for s in j.findall('state_interface')} == {'position', 'velocity'}
    commands = {j.get('name') + '/' + cmd.get('name') for j in joints
                for cmd in j.findall('command_interface')}
    assert commands == set().union(*CLAIMS.values())
    assert len(commands) == 11 and not joints[-1].findall('command_interface')
    assert robot.findtext('gazebo/plugin/parameters') == str(config)
    params = yaml.safe_load(config.read_text())
    assert params['arm_controller']['ros__parameters']['joints'] == list(ARM)
    assert params['gripper_controller']['ros__parameters']['joint'] == FINGERS[0]
    for name in CLAIMS:
        assert params[name]['ros__parameters']['use_sim_time']


def test_interpolation():
    goal, end = trajectory((0.,)*6, [STOWED, READY, STOWED])
    assert end > 0 and len(goal.trajectory.points) == 4
    for point in goal.trajectory.points:
        assert list(point.velocities) == list(point.accelerations) == [0.]*6


def test_client_validation():
    for names, points in [
        (ARM[:-1] + ARM[:1], [(1., READY), (6., STOWED)]),
        (ARM, [(1., READY), (6., (math.nan,) + READY[1:])]),
        (ARM, [(1., READY), (6., (4.,) + READY[1:])]),
        (ARM, [(1., READY), (0.9, STOWED)]),
        (ARM, [(1., READY), (1.1, STOWED)]),
        (ARM, [(1., READY[:-1]), (6., STOWED)]),
    ]:
        with pytest.raises(ValueError):
            validate(names, points)


