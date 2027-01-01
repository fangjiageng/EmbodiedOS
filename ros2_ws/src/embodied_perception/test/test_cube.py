"""真实未压缩像素的回归与受控故障注入，不建立 ROS 节点。"""
from dataclasses import replace
from pathlib import Path
import time

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from visualization_msgs.msg import Marker

from embodied_perception.cube import (CFG, base_points, center_from_top, detect, grasp, segment)
from embodied_perception.geometry import Frame, locate_pixel
from embodied_perception.object_view import markers
from embodied_perception.objects import Observations
from embodied_tools.kinematics import matrix

EXAMPLES = Path(__file__).resolve().parents[4] / 'data/examples/task14'


def sample(name):
    return Frame.load(next((EXAMPLES / name).glob('*.npz')))


def test_hue_and_morphology():
    hsv = np.zeros((64, 96, 3), np.uint8)
    hsv[4:24, 4:20] = [1, 233, 92]
    hsv[36:56, 4:20] = [175, 242, 96]
    hsv[18, 10] = 0
    hsv[30, 44] = [0, 255, 255]
    rgb = cv2.cvtColor(hsv, cv2.COLOR_HSV2RGB)
    masks = segment(rgb)
    assert masks['low'][5, 5] and masks['high'][40, 6]
    assert not masks['clean'][30, 44] and masks['clean'][18, 10]
    assert not segment(rgb[:, :, ::-1])['clean'].any()
    assert cv2.connectedComponents(masks['clean'])[0] == 3


def test_center_and_gripper():
    normal = np.array([.6, 0., .8])
    assert center_from_top(normal, normal, .06) == pytest.approx(.97 * normal)
    with pytest.raises(ValueError):
        center_from_top(normal, normal * 2, .06)
    obj = matrix([.65, .02, .195], Rotation.from_euler('z', np.pi / 2))
    out = grasp(obj)
    c = out['candidate']
    assert c['pre']['xyz'] == pytest.approx([.65, .02, .269])
    assert c['grasp']['xyz'] == pytest.approx([.65, .02, .209])
    assert c['closure'] == pytest.approx([0, 1, 0])
    assert c['approach'] == pytest.approx([0, 0, -1])
    assert out['checks']['tip'] == pytest.approx(.0065)
    for width in [.06, .072]:
        cfg = replace(CFG, opening=width, max_yaw_deg=0.)
        assert 'candidate' not in grasp(obj, cfg)


@pytest.mark.parametrize('case,reason', [
    ('P01', 'GEOMETRY_ONLY'), ('P02', 'GEOMETRY_ONLY'), ('mixed', 'GEOMETRY_ONLY'),
    ('pair', 'AMBIGUOUS'), ('empty', 'NO_RED'), ('outside', 'OUTSIDE_WORKSPACE'),
    ('rotated', 'UNSUPPORTED_ORIENTATION'), ('touching', 'SIZE_MERGED_OR_OCCLUDED')])
def test_rendered(case, reason):
    f = sample(case)
    result, images = detect(f)
    assert result['status'] == reason and not result['executable']
    assert (reason == 'GEOMETRY_ONLY') == ('candidate' in result)
    if case == 'pair':
        assert result['count'] == 2
    if case == 'mixed':
        assert {c['reason'] for c in result['components']} == {'MATCH', 'HEIGHT_OR_OCCLUSION'}
    if result['geometry_ok']:
        y, x = np.nonzero(images['top'])
        x, y = x[::250], y[::250]
        actual = base_points(f, x, y)
        for u, v, p in zip(x, y, actual):
            assert locate_pixel(f, int(u), int(v), radius=0)['base'] == pytest.approx(p)


def test_invalid_depth_and_occlusion():
    f = sample('P02')
    _, images = detect(f)
    for value in [np.nan, np.inf, 0., 9., 1.4]:
        depth = f.depth.copy()
        depth[images['inner'] > 0] = value
        result, _ = detect(replace(f, depth=depth))
        assert not result['geometry_ok'] and 'candidate' not in result
    depth = f.depth.copy()
    depth[:, :139] = 1.9
    assert detect(replace(f, depth=depth))[0]['status'] == 'DEPTH_CONFLICT'
    for name in ('partial', 'severe'):
        assert not detect(sample(name))[0]['geometry_ok']
    rgb = np.zeros_like(f.rgb)
    rgb[22, 50] = (240, 0, 0)
    assert detect(replace(f, rgb=rgb), replace(CFG, kernel=1))[0]['status'] == 'SMALL'


def test_frame_identity_and_freshness():
    f = sample('P01')
    state = Observations()
    now = f.stamps[0]
    out, _ = state.update(f, False, now, time.monotonic())
    assert state.current('red_cube', f.key, now, f.session)
    assert not state.current('red_cube', 'other', now, f.session)
    assert not state.current('red_cube', f.key, now, 'reset')
    assert not state.current('other', f.key, now, f.session)
    assert state.expire(now - 1, time.monotonic(), f.session) == 'CLOCK_RESET'
    assert state.expire(now, state.deadline, f.session) == 'EXPIRED'
    assert not state.current('red_cube', f.key, now + 250_000_000, f.session)
    assert all(m.action == Marker.ADD for m in markers(out).markers)
    for name in ('P02', 'pair', 'empty'):
        changed = sample(name)
        result, _ = state.update(changed, False, changed.stamps[0], time.monotonic())
        assert not state.current('red_cube', f.key, changed.stamps[0], changed.session)
        if name != 'P02':
            assert all(m.action == Marker.DELETE for m in markers(result).markers)
    state.update(f, True, now, time.monotonic())
    assert state.last['source'] == 'replay' and not state.current('red_cube', f.key, now, f.session)
    state.update(f, False, now + 301_000_000, time.monotonic())
    assert state.last['status'] == 'STALE_FRAME' and 'candidate' not in state.last
    for changes in [dict(stamps=(1, 2, 1)), dict(k=np.eye(3)), dict(profile='new'),
                    dict(bc=None), dict(rgb=f.rgb[:, :-1])]:
        with pytest.raises(ValueError):
            replace(f, **changes)


def test_frozen_first_decisions():
    """存档仅作输出断言，任何标签、布局名、独立参考都不传入 detect。"""
    import json

    archive = json.loads((EXAMPLES / 'results.json').read_text())
    for row in archive['positions'] + archive['controls']:
        result, _ = detect(sample(row['name']))
        assert result['observation_id'] == row['frames'][0]
        assert result['status'] == row['status']
        assert result['geometry_ok'] == row['accepted']
        assert result['count'] == row['matches']
        if result['geometry_ok']:
            estimate = result['components'][result['selected']]['object']['xyz']
            delta = np.subtract(estimate, row['reference'])
            assert np.linalg.norm(delta) <= .003
            assert abs(delta[0]) <= CFG.visual and abs(delta[2]) <= CFG.vertical
            for key in ('grasp', 'pre'):
                assert result['candidate'][key]['xyz'] == pytest.approx(
                    row['candidate'][key]['xyz'])
