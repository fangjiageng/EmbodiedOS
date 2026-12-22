"""在安装空间验证嵌套消息及两种请求的生成类型。"""
from importlib.util import find_spec


def test_generated_contract():
    assert find_spec('embodied_interfaces'), '未生成接口'
    from embodied_interfaces.action import MoveToPreset
    from embodied_interfaces.msg import RobotState
    from embodied_interfaces.srv import GetRobotStatus
    from rclpy.serialization import deserialize_message, serialize_message

    state = RobotState(snapshot_id=42)
    assert not state.enabled and not state.ready_for_preset and not state.health_valid
    response = GetRobotStatus.Response(has_snapshot=True, state=state)
    copy = deserialize_message(serialize_message(response), type(response))
    assert copy.state.snapshot_id == 42
    assert MoveToPreset.Goal(preset_name='ready').preset_name == 'ready'
    assert not MoveToPreset.Result().stop_confirmed
