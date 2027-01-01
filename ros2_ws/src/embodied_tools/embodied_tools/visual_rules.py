"""视觉证据和失效规则。无 ROS 回调，不读取世界、布局种子或历史目标。"""
import numpy as np
from scipy.spatial.transform import Rotation

from .kinematics import errors, matrix

PROFILE = 'harmonic-side-rgbd-640x480-v1'
CALIBRATION = 'f6221e06f32daa34'
TTL = .25
# 与首帧锚点比较。2.5 mm 视觉预算内为侧桌测量留 1 mm，最多再移动 1.5 mm。
DRIFT = np.array([.0015, .002, .001])
STABILITY = .0009
TOPIC = '/camera/side_measurement'


def validate(row: dict, now: float, wall: float, session: str) -> None:
    if not row.get('live'):
        raise ValueError(row.get('status', 'NO_FRAME') if 'stamp_ns' not in row else 'HISTORY')
    stamp = row['stamp_ns']
    if (row['frame_id'] != 'arm_base_link' or row['profile'] != PROFILE
            or row['calibration'] != CALIBRATION or session and row['session'] != session
            or row['frame_key'] != f"{row['session']}-{stamp}" or stamp <= 0):
        raise ValueError('OBSERVATION_CHANGED')
    # 同一台机器的单调时间只给断流兜底。采集年龄仍用图像源时钟。
    if not (-.025 <= now - stamp * 1.e-9 < TTL and 0 <= wall - row['wall'] < TTL):
        raise ValueError('STALE_FRAME')
    if row['red'] > 1:
        raise ValueError('AMBIGUOUS')


def point(row: dict, cfg, mount, placement=False) -> np.ndarray:
    if placement:
        if row['red'] != 1 or row['tray'] is None or row['tray_status'] != 'LOCATED':
            raise ValueError('PLACE_UNVERIFIED')
        p = mount @ np.r_[row['tray'], 1.]
        # 2° 方位误差下对四角取最坏包围盒，另保留 3 mm 定位与边界余量。
        gap = np.array(cfg.interior)/2 - abs(p[:2] - cfg.tray[:2]) - .0311
        if (not np.isfinite(p).all() or np.min(gap) <= .003
                or abs(p[2] - cfg.goal[2]) > .002):
            raise ValueError('OUTSIDE_TRAY')
        return p[:3]
    if row['tray'] is not None or row['floor'] < .99:
        raise ValueError('TRAY_OCCUPIED_OR_OCCLUDED')
    if row['status'] != 'GEOMETRY_ONLY' or row['red'] != 1:
        raise ValueError(row['status'])
    if (not np.isfinite(row['center'] + row['quality']).all() or
            row['quality'][0] < .96 or row['quality'][1] < .9 or row['quality'][2] > 2.
            or row['margin'] <= .006):
        raise ValueError('LOW_QUALITY')
    p = mount @ np.r_[row['center'], 1.]
    if (not -.36 <= p[1] <= -.285 or not .025 <= p[0] <= .13
            or abs(p[2] - cfg.surface - cfg.cube_size/2) > .002):
        raise ValueError('OUTSIDE_WORKSPACE')
    candidate = row['candidate']
    if (abs(candidate['opening'] - cfg.open) > 1.e-6
            or not np.allclose(candidate['approach'], [0, 0, -1])
            or not np.allclose(candidate['closure'], [1, 0, 0])):
        raise ValueError('WRONG_TOOL')
    target = matrix(p[:3], Rotation.identity()) @ cfg.oc
    for name, dz in [('grasp', 0), ('pre', cfg.pre)]:
        pose = candidate[name]
        actual = mount @ matrix(pose['xyz'], Rotation.from_quat(pose['xyzw']))
        expected = target.copy()
        expected[2, 3] += dz
        if not np.isfinite(actual).all() or max(errors(actual, expected)) > 1.e-6:
            raise ValueError('WRONG_TOOL_OFFSET')
    return p[:3]


def compare(anchor, observed) -> None:
    if np.any(abs(observed - anchor) > DRIFT):
        raise ValueError('TARGET_MOVED')
