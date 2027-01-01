"""检查原始样本；不会补帧、修改原消息或把无回波当作零距离。"""
from collections import deque
import math

from diagnostic_msgs.msg import DiagnosticStatus as D
import numpy as np
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan

from .system_health_monitor import status

OPTICAL = 'camera_optical_frame'
STREAMS = {
    'rgb': ('/camera/image_raw', Image, OPTICAL, 15),
    'depth': ('/camera/depth/image_raw', Image, OPTICAL, 15),
    'info': ('/camera/camera_info', CameraInfo, OPTICAL, 15),
    'scan': ('/scan', LaserScan, 'lidar_link', 10),
    'imu': ('/imu/data', Imu, 'imu_link', 50),
}
NEAR, FAR = 0.05, 8.
MIN_RATE = 0.90


def depth_view(msg: Image) -> np.ndarray:
    """只建视图，行尾填充不属于像素。调用者负责检查长度和编码。"""
    dtype = np.dtype(('>' if msg.is_bigendian else '<') +
                     {'32FC1': 'f4', '16UC1': 'u2'}[msg.encoding])
    return np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                      strides=(msg.step, dtype.itemsize))


def depth_stats(data: np.ndarray) -> dict:
    z = data * 0.001 if data.dtype.kind == 'u' else data
    valid = (z >= NEAR) & (z <= FAR)
    return dict(valid=round(float(valid.mean()), 5), zeros=int((z == 0).sum()),
                nan=int(np.isnan(z).sum()), pos_inf=int(np.isposinf(z).sum()),
                neg_inf=int(np.isneginf(z).sum()),
                outside=int((np.isfinite(z) & (z != 0) & ~valid).sum()), pixels=z.size)


def inspect(key: str, msg, size: tuple[int, int], *, wrist: bool = False,
            side: bool = False) -> tuple[str, dict]:
    expected = STREAMS[key][2]
    if wrist and expected == OPTICAL:
        expected = 'side_optical_frame' if side else 'wrist_optical_frame'
    if msg.header.frame_id != expected:
        return 'wrong_frame', {'frame': msg.header.frame_id}
    if key in ('rgb', 'depth', 'info') and (msg.width, msg.height) != size:
        return 'wrong_dimensions', {}
    if key == 'info':
        f = msg.width / (2 * math.tan(math.pi / 6))
        k = np.array([[f, 0, msg.width / 2], [0, f, msg.height / 2], [0, 0, 1]])
        if (not np.allclose(msg.k, k.ravel(), atol=0.51) or
                not np.allclose(msg.p, np.column_stack((k, np.zeros(3))).ravel(), atol=0.51)
                or msg.distortion_model != 'plumb_bob' or len(msg.d) != 5 or not np.allclose(msg.d, 0)):
            return 'bad_intrinsics', {}
        return '', dict(fx=msg.k[0], cx=msg.k[2], cy=msg.k[5])
    if key in ('rgb', 'depth'):
        bpp = ({'rgb8': 3} if key == 'rgb' else {'32FC1': 4, '16UC1': 2}).get(msg.encoding)
        if (not bpp or msg.is_bigendian > 1 or msg.step < bpp * msg.width
                or len(msg.data) != msg.step * msg.height):
            return 'bad_layout', {}
        fields = dict(encoding=msg.encoding, width=msg.width, height=msg.height, step=msg.step)
        if key == 'depth':
            # 最多约 4800 个像素。+Inf 表示超出远面，全图无命中另行提示。
            fields.update(depth_stats(depth_view(msg)[::max(1, msg.height // 60),
                                                      ::max(1, msg.width // 80)]))
            if fields['nan'] + fields['zeros'] + fields['outside'] == fields['pixels']:
                return 'invalid_depth', fields
        return '', fields
    if key == 'scan':
        n = len(msg.ranges)
        if (n != 361 or len(msg.intensities) not in (0, n)
                or not np.allclose([msg.angle_min, msg.angle_max, msg.angle_increment,
                                    msg.range_min, msg.range_max],
                                   [-math.pi, math.pi, math.pi / 180, 0.06, 8.], atol=1e-6)):
            return 'bad_scan_geometry', {}
        r = np.asarray(msg.ranges)
        hits = (msg.range_min <= r) & (r <= msg.range_max)
        if not (hits | np.isinf(r)).all() or not np.isfinite(msg.intensities).all():
            return 'bad_scan_values', {}
        return '', dict(valid=round(float(hits.mean()), 5), rays=n)
    fields = {}
    for name in ('orientation', 'angular_velocity', 'linear_acceleration'):
        v = getattr(msg, name)
        cov = getattr(msg, name + '_covariance')
        if cov[0] == -1:
            fields[name] = 'unavailable'
            if name != 'orientation':
                return 'missing_' + name, fields
            continue
        fields[name] = 'unknown_covariance' if not any(cov) else 'reported'
        if not np.isfinite([v.x, v.y, v.z, *cov]).all():
            return 'nonfinite_imu', fields
        if name == 'orientation' and not math.isclose(math.hypot(v.x, v.y, v.z, v.w), 1., abs_tol=.01):
            return 'bad_quaternion', fields
    return '', fields


class Channel:
    """时间戳窗口按仿真秒，通信超时按单调秒。坏帧只能刷新接收时刻。"""

    def __init__(self, key: str):
        self.key = key
        self.rate = STREAMS[key][3]
        self.samples = deque(maxlen=5 * self.rate)
        self.received = self.valid = self.last = None
        self.count = self.streak = self.recoveries = self.duplicates = self.backwards = 0
        self.problem = ''
        self.failed = False
        self.fields = {}

    def feed(self, stamp: float, wall: float, problem: str, fields: dict) -> None:
        self.count += 1
        self.received = wall
        self.fields = fields
        if self.last is not None and stamp <= self.last:
            self.duplicates += int(stamp == self.last)
            self.backwards += int(stamp < self.last)
            problem = 'duplicate' if stamp == self.last else 'backwards'
        self.problem = problem
        if problem:
            self.fail()
            return
        self.last, self.valid = stamp, wall
        self.samples.append(stamp)
        self.streak += 1
        if self.failed and self.streak >= 3:
            self.recoveries += 1
            self.failed = False

    def fail(self) -> None:
        self.failed = True
        self.streak = 0
        self.samples.clear()

    def report(self, wall: float, now: float, clock: str, timeout: float, warm: bool) -> D:
        stamps = self.samples
        hz = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) >= 2 else 0.
        if clock != 'ok':
            level, reason = D.STALE, clock
        elif self.received is None:
            level, reason = D.WARN if warm else D.STALE, 'waiting'
        elif wall - self.received > timeout:
            level, reason = D.STALE, 'stale'
            self.fail()
        elif self.problem:
            level, reason = D.ERROR, self.problem
        elif now - self.last > timeout or wall - self.valid > timeout:
            level, reason = D.STALE, 'old_sample'
            self.fail()
        elif self.streak < 3:
            level, reason = D.WARN, 'warming_up'
        elif len(stamps) >= self.rate and hz < MIN_RATE * self.rate:
            level, reason = D.WARN, 'low_rate'
        elif self.fields.get('valid') == 0:
            level, reason = D.OK, 'no_echo'
        else:
            level, reason = D.OK, 'ok'
        return status('sensors/' + self.key, level, reason, count=self.count,
                      received_wall=self.received, valid_wall=self.valid, stamp=self.last,
                      target_hz=self.rate, hz=round(hz, 3), duplicates=self.duplicates,
                      backwards=self.backwards, streak=self.streak, recoveries=self.recoveries,
                      max_gap=max(np.diff(stamps), default=0.), **self.fields)
