"""路径范围、时间连续性和预设生成器。"""
import pytest


def test_preset_route_and_limits():
    from embodied_control.demo import READY, STOWED
    from embodied_control.manager import ARM
    from embodied_tools.preset import plan, supported

    assert supported([0.] * 6)
    assert supported([(x + y) / 2 for x, y in zip(READY, STOWED)])
    assert not supported([0., 0., 0., 0., 0., 1.])
    assert not supported([float('nan')] * 6)
    assert not supported([0.] * 5)
    goal, _ = plan([0.] * 6, 'ready')
    assert goal.trajectory.joint_names == list(ARM)
    assert tuple(goal.trajectory.points[-2].positions) == STOWED
    assert tuple(goal.trajectory.points[-1].positions) == READY
    with pytest.raises(ValueError):
        plan([0.] * 6, '../ready')


def test_stop_requires_advancing_evidence():
    from embodied_tools.preset import Window

    w = Window(0.5)
    for _ in range(20):
        assert not w.update(1., True)
    assert not w.update(2., True)
    for t in (2.1, 2.2, 2.3, 2.4):
        assert not w.update(t, True)
    assert w.update(2.5, True)
    assert not w.update(2.5, False)
    assert not w.update(2.6, True)
    assert not w.update(0.1, True)
