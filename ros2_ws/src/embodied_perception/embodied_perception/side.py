"""侧桌相机只发布测量。两个支撑面独立计算，抓放阶段由消费者决定。"""
from collections import deque
from dataclasses import replace
import json
import math
import signal
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .cube import CFG, base_points, detect
from .frames import Reader, check_domain
from .geometry import Frame, SIDE_PROFILE
from .object_view import save_images

# B 在 P 的 (-60,0,155) mm。仅开放已核验的桌面区域，绝对高度来自静态布局。
SOURCE = replace(CFG, version='side-v1', observe_xyz=(.06, -.8, .51),
                 observe_pitch=.8, observe_yaw=math.pi/2, table_z=.010,
                 x_range=(.085, .19), y_limit=.38)
TRAY = replace(SOURCE, table_z=.020, x_range=(-.205, .015), y_limit=.425)


def empty_floor(frame: Frame) -> float:
    """把放置区投影到相机，检查真实底板深度，防止遮挡被当作空托盘。"""
    x, y = np.meshgrid(np.linspace(-.15, -.04, 35), np.linspace(-.365, -.285, 27))
    xyz = np.array([x.ravel(), y.ravel(), np.full(x.size, TRAY.table_z)])
    camera = frame.bc[:3, :3].T @ (xyz - frame.bc[:3, 3:4])
    u, v = np.rint((frame.k @ camera)[:2] / camera[2]).astype(int)
    valid = np.isfinite(frame.depth[v, u])
    points = base_points(frame, u[valid], v[valid])
    return float(np.sum(abs(points[:, 2] - TRAY.table_z) < .002) / x.size)


def measure(frame: Frame) -> tuple[dict, dict]:
    if frame.profile != SIDE_PROFILE:
        raise ValueError('WRONG_CAMERA')
    src, images = detect(frame, SOURCE)
    dst, tray_images = detect(frame, TRAY)
    result = {k: src[k] for k in ('frame_key', 'stamp_ns', 'frame_id', 'calibration', 'status')}
    result.update(profile=frame.profile, session=frame.session, floor=empty_floor(frame),
                  red=sum(c['area'] >= SOURCE.area_px for c in src['components']),
                  tray_status='LOCATED' if dst['localized'] else dst['status'], tray=None)
    regions = [c for c in src['components'] if c['area'] >= SOURCE.area_px]
    if len(regions) == 1:
        result['box'] = regions[0]['bbox']
        # 掌部可能遮住顶面后缘。取朝相机的竖直面中段，独立检查两条边和深度。
        # 此证据仅用于跟踪，绝不能替代启动时的完整方块几何检查。
        v, u = np.nonzero(images['valid'])
        xyz = base_points(frame, u, v)
        mid = xyz[(xyz[:, 2] > .022) & (xyz[:, 2] < .055)]
        if len(mid) >= 350:
            front = np.percentile(mid[:, 1], 10)
            face = mid[abs(mid[:, 1]-front) < .0015]
            if len(face) >= 300:
                lo, hi = np.percentile(face[:, 0], [1, 99])
                if .052 < hi-lo < .062 and np.ptp(face[:, 2]) > .028:
                    result['face'] = [(lo+hi)/2, np.median(face[:, 1])+.030]
    if dst['localized']:
        result['tray_quality'] = dst['components'][dst['selected']]['coverage']
    # 同一张图里的第二个大红色区域即使被遮住也不能默认为非目标。
    if src['geometry_ok']:
        obj = src['components'][src['selected']]
        result.update(center=obj['object']['xyz'], candidate=src['candidate'],
                      quality=[obj['fraction'], obj['coverage'], obj['yaw_error_deg']],
                      margin=src['checks']['margin'])
    if dst['localized']:
        obj = dst['components'][dst['selected']]
        result['tray'] = obj['object']['xyz']
        src, images = dst, tray_images
        src['status'] = 'TRAY_MEASUREMENT'
    if result['red'] > 1:
        result['status'] = 'AMBIGUOUS'
    return result, (src, images)


def main() -> None:
    check_domain()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    running = True

    def stop(*_):
        nonlocal running
        running = False

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    node = rclpy.create_node('side_observer')
    reader = Reader(node, side=True)
    pub = node.create_publisher(String, '/camera/side_measurement', 1)
    # 仅在显式要求时保存少量原帧。图像从不由动作请求提供。
    directory = node.declare_parameter('capture_dir', '').value
    recent = deque(maxlen=12)

    def save(msg):
        for f, (result, images) in recent:
            if f.key == msg.data and directory:
                dest = Path(directory) / f.key
                if not dest.exists():
                    f.save(dest)
                    save_images(dest, f, result, images)
                return

    node.create_subscription(String, '/camera/save_frame', save, 5)
    try:
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.015)
            try:
                frame = reader.read()
                if frame is None:
                    continue
                result, data = measure(frame)
                recent.append((frame, data))
                result.update(live=not reader.replay, wall=time.monotonic())
            except ValueError as exc:
                result = dict(status=str(exc), live=False)
            pub.publish(String(data=json.dumps(result, allow_nan=False)))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
