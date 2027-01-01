"""使用无评测器开发轮的原始观测复查坐标、有效期与拒绝条件。"""
from dataclasses import replace
from pathlib import Path

from embodied_perception.geometry import Frame
from embodied_perception.side import measure
from embodied_tools.pick_path import Recipe
from embodied_tools.visual_rules import compare, point, validate
import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[4]
MOUNT = np.eye(4)
MOUNT[:3, 3] = [-.06, 0., .155]


def read(name):
    path = ROOT / 'data/examples/task15' / name
    frame = Frame.load(next(path.glob('*.npz')))
    row, _ = measure(frame)
    row.update(live=True, wall=20.)
    return row


@pytest.fixture
def recipe():
    path = ROOT / 'ros2_ws/src/embodied_simulation/config/visual_pick.yaml'
    return Recipe(start=None, **yaml.safe_load(path.read_text()))


def test_geometry_and_occlusion(recipe):
    with pytest.raises(ValueError, match='MISSING_OBSERVATION'):
        recipe.targets()
    src = read('dev')
    xyz = point(src, recipe, MOUNT)
    assert np.linalg.norm(xyz - [.04, -.315, .195]) < .001
    compare(xyz, point(read('pre'), recipe, MOUNT))
    assert replace(recipe, start=xyz).targets()['pick'][2, 3] == pytest.approx(xyz[2] + .014)
    src['candidate']['grasp']['xyz'][2] += .014
    with pytest.raises(ValueError, match='WRONG_TOOL_OFFSET'):
        point(src, recipe, MOUNT)
    with pytest.raises(ValueError, match='TOP_OCCLUDED'):
        point(read('occluded'), recipe, MOUNT)


@pytest.mark.parametrize('change,reason', [
    (dict(live=False), 'HISTORY'), (dict(frame_id='odom'), 'OBSERVATION_CHANGED'),
    (dict(red=2), 'AMBIGUOUS'), (dict(session='new'), 'OBSERVATION_CHANGED'),
    (dict(calibration='changed'), 'OBSERVATION_CHANGED'), (dict(wall=19.), 'STALE_FRAME'),
    (dict(stamp_ns=0), 'OBSERVATION_CHANGED')])
def test_validity(change, reason):
    row = read('dev')
    t = row['stamp_ns'] * 1.e-9
    validate(row, t, 20., row['session'])
    with pytest.raises(ValueError, match=reason):
        validate(dict(row, **change), t, 20., row['session'])
    with pytest.raises(ValueError, match='STALE_FRAME'):
        validate(row, t+.26, 20., row['session'])


def test_drift_uses_anchor():
    origin = np.array([.03, -.31, .195])
    for axis in range(3):
        change = .0004 * np.eye(3)[axis]
        compare(origin, origin+change)
        with pytest.raises(ValueError, match='TARGET_MOVED'):
            compare(origin, origin+change*6)


def test_tray_evidence(recipe):
    src, tray = read('dev'), read('tray')
    with pytest.raises(ValueError, match='TRAY_OCCUPIED'):
        point(tray, recipe, MOUNT)
    with pytest.raises(ValueError, match='PLACE_UNVERIFIED'):
        point(src, recipe, MOUNT, True)
    assert np.linalg.norm(point(tray, recipe, MOUNT, True)-recipe.goal) < .002
    for axis, delta in [(0, .079), (1, .031), (2, -.01)]:
        moved = dict(tray, tray=np.array(tray['tray'])+np.eye(3)[axis]*delta)
        with pytest.raises(ValueError, match='OUTSIDE_TRAY'):
            point(moved, recipe, MOUNT, True)
