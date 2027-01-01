"""只处理同光心、同像素的腕部 RGB-D。函数不访问 ROS 图、仿真实体或运动接口。"""
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from embodied_tools.sensor_checks import FAR, NEAR, depth_view, inspect

BASE = 'arm_base_link'
OPTICAL = 'wrist_optical_frame'
CHAIN = [BASE, *[f'arm_link_{i}' for i in range(1, 7)], 'tool0', OPTICAL]
# 仅开放已做双路边缘和已知平面检验的原生模式，不按尺寸猜测配准关系。
PROFILE = 'harmonic-wrist-rgbd-640x480-v1'
SIDE_PROFILE = 'harmonic-side-rgbd-640x480-v1'
SIDE = 'side_optical_frame'
SIZE = (640, 480)
MAX_AGE_NS = 300_000_000


def camera_model(info, mode: str = 'raw', *, side: bool = False) -> np.ndarray:
    """此传感器原图无畸变且 R=I，原图 K 和校正投影 P 的左块等价。"""
    if info is None:
        raise ValueError('MISSING_INTRINSICS')
    reason, _ = inspect('info', info, SIZE, wrist=True, side=side)
    if reason:
        raise ValueError(reason.upper())
    roi = info.roi
    if (mode not in ('raw', 'rectified') or info.binning_x not in (0, 1)
            or info.binning_y not in (0, 1) or roi.x_offset or roi.y_offset or roi.do_rectify
            or (roi.width, roi.height) not in ((0, 0), SIZE)):
        raise ValueError('UNSUPPORTED_PIXEL_SPACE')
    k = np.asarray(info.k).reshape(3, 3)
    p = np.asarray(info.p).reshape(3, 4)
    if (not np.allclose(np.reshape(info.r, (3, 3)), np.eye(3))
            or not np.allclose(p[:, :3], k) or np.any(p[:, 3]) or np.any(info.d)):
        raise ValueError('UNSUPPORTED_PROJECTION')
    return (k if mode == 'raw' else p[:, :3]).copy()


def depth_meters(msg, *, side: bool = False) -> np.ndarray:
    reason, _ = inspect('depth', msg, SIZE, wrist=True, side=side)
    if reason:
        raise ValueError(reason.upper())
    data = depth_view(msg).astype(np.float32)
    if msg.encoding == '16UC1':
        data *= .001
    return data


def transform(xyz, xyzw) -> np.ndarray:
    if not np.isclose(np.linalg.norm(xyzw), 1., atol=1.e-5):
        raise ValueError('BAD_QUATERNION')
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    t[:3, 3] = xyz
    if not np.isfinite(t).all():
        raise ValueError('BAD_TRANSFORM')
    return t


def apply(t: np.ndarray, point) -> np.ndarray:
    return t[:3, :3] @ point + t[:3, 3]


def unproject(k: np.ndarray, u: float | np.ndarray, v: float | np.ndarray,
              depth: float | np.ndarray, *, radial: bool = False) -> np.ndarray:
    """标量返回单点，等长一维数组按列返回多点，供冻结帧可视化复用。"""
    ray = np.linalg.solve(k, np.stack([u, v, np.ones_like(u)]))
    return ray * (depth / (np.linalg.norm(ray, axis=0) if radial else ray[2]))


def project(k: np.ndarray, point) -> np.ndarray:
    pixel = k @ point
    if pixel[2] <= 0:
        raise ValueError('BEHIND_CAMERA')
    return pixel[:2] / pixel[2]


def sample(depth: np.ndarray, u: float, v: float, radius: int) -> dict:
    """支持 1×1 或 5×5。中心空洞一律拒绝，邻域不能借背景补洞。"""
    h, w = depth.shape
    if not (0 <= u <= w - 1 and 0 <= v <= h - 1) or radius not in (0, 2):
        raise ValueError('OUT_OF_BOUNDS')
    x, y = round(u), round(v)
    x0, y0 = max(0, x - radius), max(0, y - radius)
    crop = depth[y0:y + radius + 1, x0:x + radius + 1]
    valid = np.isfinite(crop) & (crop >= NEAR) & (crop <= FAR)
    values = crop[valid]
    result = dict(rect=[x0, y0, crop.shape[1], crop.shape[0]], count=int(values.size),
                  fraction=float(valid.mean()), median_m=None, mad_m=None)
    if values.size:
        median = float(np.median(values))
        result.update(median_m=median, mad_m=float(np.median(abs(values - median))))
    if not valid[y - y0, x - x0]:
        result['reason'] = 'INVALID_DEPTH'
    elif not valid.all():
        result['reason'] = 'INCOMPLETE_DEPTH'
    elif radius == 0:
        result.update(depth_m=median, method='pixel')
    else:
        # 针孔模型下平面的逆轴深是像素坐标的仿射函数。让目标射线与平面
        # 相交，避免斜面上取整偏差。以全窗口最大残差拒绝跳变，不剔除坏点。
        yy, xx = np.indices(crop.shape)
        design = np.c_[(xx + x0 - u).ravel(), (yy + y0 - v).ravel(), np.ones(crop.size)]
        coef = np.linalg.lstsq(design, 1. / values.astype(float), rcond=None)[0]
        predicted = design @ coef
        if min(predicted) <= 0 or coef[2] <= 0:
            result['reason'] = 'MIXED_DEPTH'
        else:
            residual = float(np.max(abs(1. / predicted - values)))
            result['max_residual_m'] = residual
            if residual > .001 or np.ptp(values) > .04 * median:
                result['reason'] = 'MIXED_DEPTH'
            else:
                result.update(depth_m=float(1. / coef[2]), method='plane')
    return result


@dataclass(frozen=True)
class Frame:
    stamps: tuple[int, int, int]
    rgb: np.ndarray
    depth: np.ndarray
    k: np.ndarray
    bc: np.ndarray
    profile: str
    encoding: str
    session: str

    def __post_init__(self):
        if len(self.stamps) != 3 or len(set(self.stamps)) != 1 or not (
                isinstance(self.stamps[0], int) and self.stamps[0] > 0):
            raise ValueError('TIME_MISMATCH')
        if (self.profile not in (PROFILE, SIDE_PROFILE) or self.depth.shape != SIZE[::-1]
                or self.rgb.shape != (*SIZE[::-1], 3)):
            raise ValueError('UNREGISTERED')
        if (self.encoding not in ('32FC1', '16UC1') or self.rgb.dtype != np.uint8
                or self.depth.dtype.kind != 'f'):
            raise ValueError('BAD_LAYOUT')
        f = SIZE[0] * np.sqrt(3) / 2
        expected = [[f, 0, SIZE[0] / 2], [0, f, SIZE[1] / 2], [0, 0, 1]]
        if self.k.shape != (3, 3) or not np.allclose(self.k, expected, atol=1.e-5):
            raise ValueError('BAD_INTRINSICS')
        if self.bc is None:
            raise ValueError('TF_UNAVAILABLE')
        if self.bc.shape != (4, 4):
            raise ValueError('BAD_TRANSFORM')
        r = self.bc[:3, :3]
        if (not np.allclose(r.T @ r, np.eye(3), atol=1.e-6)
                or not np.isclose(np.linalg.det(r), 1.) or not np.isfinite(self.bc).all()
                or not np.allclose(self.bc[3], [0, 0, 0, 1])):
            raise ValueError('BAD_TRANSFORM')
        for data in (self.rgb, self.depth, self.k, self.bc):
            data.flags.writeable = False

    @property
    def key(self) -> str:
        return f'{self.session}-{self.stamps[0]}'

    @property
    def calibration(self) -> str:
        return sha256((self.profile + str(self.k.tolist())).encode()).hexdigest()[:16]

    def save(self, directory: Path) -> Path:
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / (self.key + '.npz')
        with path.open('xb') as file:
            np.savez_compressed(file, **vars(self))
        return path

    @classmethod
    def load(cls, path: Path) -> 'Frame':
        with np.load(path, allow_pickle=False) as d:
            frame = cls(tuple(d['stamps'].tolist()), d['rgb'], d['depth'], d['k'], d['bc'],
                        str(d['profile']), str(d['encoding']), str(d['session']))
        if path.stem != frame.key:
            raise ValueError('FRAME_KEY_MISMATCH')
        return frame


def locate_pixel(frame: Frame, u: float, v: float, target_frame: str = BASE, *,
                 radius: int = 2, now_ns: int | None = None) -> dict:
    """返回可见表面点。省略 now_ns 明确标为历史测量，失败结果不含坐标。"""
    result = dict(ok=False, frame_key=frame.key, stamps_ns=frame.stamps, uv=[u, v],
                  history=now_ns is None, calibration=frame.calibration, source=SIDE if frame.profile == SIDE_PROFILE else OPTICAL,
                  target=target_frame, chain=[BASE, SIDE] if frame.profile == SIDE_PROFILE else CHAIN, K=frame.k.tolist(), unit='m',
                  encoding=frame.encoding, T_B_C=frame.bc.tolist())
    try:
        if target_frame != BASE:
            raise ValueError('UNSUPPORTED_TARGET')
        if now_ns is not None and not 0 <= now_ns - frame.stamps[0] <= MAX_AGE_NS:
            raise ValueError('STALE_FRAME')
        result.update(sample(frame.depth, u, v, radius))
        if 'reason' in result:
            return result
        point = unproject(frame.k, u, v, result['depth_m'])
        result.update(ok=True, camera=point.tolist(), base=apply(frame.bc, point).tolist(),
                      roundtrip_px=float(np.linalg.norm(project(frame.k, point) - [u, v])))
    except ValueError as exc:
        result.update(reason=str(exc))
    return result
