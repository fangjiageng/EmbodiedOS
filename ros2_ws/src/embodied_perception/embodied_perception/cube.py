"""前桌的已知尺寸方块。只接受 Task 13 已配准快照，单位为 m、rad 和像素。"""
from dataclasses import asdict, dataclass
from itertools import product
import math
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from embodied_tools.kinematics import grasp_offset, matrix, quaternion
from embodied_tools.sensor_checks import FAR, NEAR
from .geometry import BASE, Frame, locate_pixel, unproject


@dataclass(frozen=True)
class Settings:
    version: str = 'front-cube-v1'
    hue: int = 9
    saturation: int = 150
    value: int = 45
    kernel: int = 3
    area_px: int = 180
    min_valid: float = .96
    top_band: float = .0013
    min_points: int = 160
    min_coverage: float = .90
    max_tilt_deg: float = 2.
    max_yaw_deg: float = 2.
    size_error: float = .004
    min_iou: float = .90
    table_z: float = .165
    ring_px: int = 8
    min_table_points: int = 100
    max_conflict: float = .02
    observe_xyz: tuple = (.34909249, 0., .37917283)
    observe_yaw: float = 0.
    observe_pitch: float = .61
    observe_tolerance: float = .002
    support_band: float = .002
    min_support: float = .48
    side: float = .06
    # 仅声明验证过的视觉区域，与机械臂的 IK 工作空间分开。
    x_range: tuple = (.55, .81)
    y_limit: float = .145
    opening: float = .076
    offset: float = .014
    pre: float = .06
    visual: float = .0025
    tracking: float = .0005
    drift: float = .001
    reserve: float = .002
    vertical: float = .002
    ttl_ms: int = 250


CFG = Settings()
CORNERS = np.array(list(product((-1., 1.), repeat=3)))


def segment(rgb: np.ndarray, cfg: Settings = CFG) -> dict:
    """Task 13 严格验证 rgb8，OpenCV 标准 8 位 H 首尾相接。"""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    low = cv2.inRange(hsv, (0, cfg.saturation, cfg.value), (cfg.hue, 255, 255))
    high = cv2.inRange(hsv, (180 - cfg.hue, cfg.saturation, cfg.value), (179, 255, 255))
    raw = cv2.bitwise_or(low, high)
    kernel = np.ones((cfg.kernel, cfg.kernel), np.uint8)
    opened = cv2.morphologyEx(raw, cv2.MORPH_OPEN, kernel)
    clean = cv2.morphologyEx(opened, cv2.MORPH_CLOSE, kernel)
    return dict(low=low, high=high, raw=raw, clean=clean, inner=np.zeros_like(raw),
                top=np.zeros_like(raw), valid=np.zeros_like(raw))


def base_points(frame: Frame, u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """每条射线分别取轴深。同一帧的所有点复用一次历史 TF。"""
    rays = unproject(frame.k, u, v, frame.depth[v, u])
    return (frame.bc[:3, :3] @ rays).T + frame.bc[:3, 3]


def center_from_top(top: np.ndarray, normal: np.ndarray, side: float) -> np.ndarray:
    if not np.isclose(np.linalg.norm(normal), 1.):
        raise ValueError('INVALID_NORMAL')
    return top - normal * side / 2


def pose(t: np.ndarray) -> dict:
    return dict(xyz=t[:3, 3].tolist(), xyzw=quaternion(t).tolist())


def grasp(obj: np.ndarray, cfg: Settings = CFG) -> dict:
    """只核对末端和固定结构的几何关系，严禁据此声称 IK 或轨迹可行。"""
    normal = obj[:3, 2]
    tcp = obj @ grasp_offset(-math.pi / 2, cfg.offset)
    pre = tcp.copy()
    pre[:3, 3] += cfg.pre * normal
    theta = math.radians(cfg.max_yaw_deg)
    width = cfg.side * (math.cos(theta) + math.sin(theta))
    margin = (cfg.opening - width) / 2
    budget = cfg.visual + cfg.tracking + cfg.drift + cfg.reserve
    # 指垫长 75、厚 12、宽 26 mm。TCP 在两内表面中点，闭合不改变 TCP。
    tip = tcp[2, 3] - .0375 - cfg.table_z
    extent = np.maximum(abs(tcp[:2, 1:3]) @ [cfg.opening / 2 + .012, .013], width / 2)
    x, y = obj[:2, 3]
    # 前桌在 B 系 x=[.44,.98]。托盘旋转后最靠近中心的一侧 y>0.20。
    clearance = min(min(x - .44, .98 - x) - extent[0], .55 - abs(y) - extent[1],
                    .20 - y - extent[1])
    if cfg.observe_yaw:
        # 侧桌的 B 系边界，含右侧托盘最靠近源区的外壁 x=0.025。
        clearance = min(x - .025 - extent[0], .61 - x - extent[0],
                        -.245 - y - extent[1], y + .785 - extent[1])
    engagement = obj[2, 3] + cfg.side / 2 - cfg.table_z - tip
    check = dict(projected_width=width, margin=margin, budget=budget, tip=tip,
                 overlap=engagement, pad_cover=cfg.side / 2 - .013, fixed_clearance=clearance)
    if (margin <= budget or tip <= cfg.vertical + cfg.tracking + cfg.drift
            or clearance <= budget or engagement < .04 or cfg.side / 2 - .013 <= budget):
        return dict(reason='INSUFFICIENT_CLEARANCE', checks=check)
    return dict(checks=check, candidate=dict(grasp=pose(tcp), pre=pose(pre),
                approach=(-normal).tolist(), closure=tcp[:3, 1].tolist(), opening=cfg.opening))


def project_box(frame: Frame, center: np.ndarray, side: float) -> np.ndarray:
    points = center + CORNERS * side / 2
    camera = (points - frame.bc[:3, 3]) @ frame.bc[:3, :3]
    uv = camera @ frame.k.T
    if np.any(uv[:, 2] <= 0):
        raise ValueError('BEHIND_CAMERA')
    return uv[:, :2] / uv[:, 2:]


def verify(frame: Frame, row: dict, mask: np.ndarray, images: dict, cfg: Settings) -> str:
    """先用内缩区核对深度，再用原轮廓中的顶面点估计边界，避免腐蚀缩短边长。"""
    inner = cv2.erode(mask, np.ones((cfg.kernel, cfg.kernel), np.uint8))
    images['inner'] |= inner
    valid = (frame.depth >= NEAR) & (frame.depth <= FAR) & (mask > 0)
    good = valid & (inner > 0)
    images['valid'][good] = 255
    row.update(valid=int(good.sum()), fraction=float(good.sum() / max(1, cv2.countNonZero(inner))))
    if row['fraction'] < cfg.min_valid:
        return 'INVALID_DEPTH'
    v, u = np.nonzero(valid)
    xyz = base_points(frame, u, v)
    height = xyz[:, 2] - cfg.table_z
    selected = inner[v, u] > 0
    if np.mean((height[selected] < -cfg.support_band)
               | (height[selected] > cfg.side + cfg.support_band)) > cfg.max_conflict:
        return 'DEPTH_CONFLICT'
    top = abs(height - cfg.side) <= cfg.top_band
    reliable = selected & top
    images['top'][v[reliable], u[reliable]] = 255
    row.update(top_samples=int(reliable.sum()), max_height=float(height.max()))
    if row['top_samples'] < cfg.min_points:
        return 'HEIGHT_OR_OCCLUSION'
    points = xyz[reliable]
    # 桌面法向为 B 的 +Z。倾斜或多层混合不能直接用先验高度压平。
    z = points[:, 2]
    slope = np.linalg.lstsq(points[:, :2] - points[:, :2].mean(0), z - z.mean(), rcond=None)[0]
    tilt = math.degrees(math.atan(np.linalg.norm(slope)))
    row.update(height_residual=float(np.median(z) - cfg.table_z - cfg.side),
               mad=float(np.median(abs(z - np.median(z)))), tilt_deg=tilt)
    if tilt > cfg.max_tilt_deg:
        return 'TILTED'
    xy = xyz[top, :2]
    _, _, angle = cv2.minAreaRect(xy.astype(np.float32))
    # 只判断是否违反桌轴先验。正方形相差 90° 等价，不从轮廓推断唯一航向。
    yaw_error = abs((angle + 45.) % 90. - 45.)
    lo, hi = np.percentile(xy, [.5, 99.5], axis=0)
    size = hi - lo
    row.update(span=size.tolist(), yaw_error_deg=yaw_error)
    if yaw_error > cfg.max_yaw_deg:
        return 'UNSUPPORTED_ORIENTATION'
    if max(abs(size - cfg.side)) > cfg.size_error:
        return 'SIZE_MERGED_OR_OCCLUDED'
    occupancy, _, _ = np.histogram2d(*points[:, :2].T, bins=10, range=list(zip(lo, hi)))
    row['coverage'] = float(np.mean(occupancy > 0))
    if row['coverage'] < cfg.min_coverage:
        return 'TOP_OCCLUDED'
    # 环形区域的实际深度应当能找到支撑桌面，不能仅凭目标颜色和高度。
    ring = cv2.dilate(mask, np.ones((2 * cfg.ring_px + 1,) * 2, np.uint8)) - mask
    ry, rx = np.nonzero(ring)
    rz = frame.depth[ry, rx]
    ok = (rz >= NEAR) & (rz <= FAR)
    table = base_points(frame, rx[ok], ry[ok])[:, 2]
    support = abs(table - cfg.table_z) <= cfg.support_band
    row['support'] = float(support.sum() / max(1, len(rx)))
    if support.sum() < cfg.min_table_points or row['support'] < cfg.min_support:
        return 'NO_TABLE_SUPPORT'
    top_center = np.r_[(hi + lo) / 2, np.median(z)]
    center = center_from_top(top_center, np.array([0., 0., 1.]), cfg.side)
    box = project_box(frame, center, cfg.side)
    expected = cv2.fillConvexPoly(np.zeros_like(mask),
                                  cv2.convexHull(np.rint(box).astype('i')), 255)
    row['silhouette_iou'] = cv2.countNonZero(mask & expected) / cv2.countNonZero(mask | expected)
    if row['silhouette_iou'] < cfg.min_iou:
        return 'SILHOUETTE_MISMATCH'
    nearest = np.argmin(np.linalg.norm(points - top_center, axis=1))
    row.update(top=top_center.tolist(), surface=points[nearest].tolist(), size=cfg.side,
               object=pose(matrix(center, Rotation.identity())), orientation='table_axes_mod_90',
               projected=box.tolist())
    if not (cfg.x_range[0] <= center[0] <= cfg.x_range[1] and abs(center[1]) <= cfg.y_limit):
        return 'OUTSIDE_WORKSPACE'
    return 'MATCH'


def detect(frame: Frame, cfg: Settings = CFG) -> tuple[dict, dict]:
    """单帧、无状态。先查全部连通域，最后再决定唯一性。"""
    start = time.monotonic()
    images = segment(frame.rgb, cfg)
    contours, _ = cv2.findContours(images['clean'], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    rows = []
    for i, contour in enumerate(contours):
        x, y, w, h = cv2.boundingRect(contour)
        moments = cv2.moments(contour)
        area = moments['m00']
        row = dict(id=i, bbox=[x, y, w, h], area=area,
                   contour=cv2.approxPolyDP(contour, 1., True).reshape(-1, 2).tolist())
        rows.append(row)
        if not area or area < cfg.area_px:
            row['reason'] = 'SMALL'
            continue
        row['centroid'] = [moments['m10'] / area, moments['m01'] / area]
        if x == 0 or y == 0 or x + w == frame.rgb.shape[1] or y + h == frame.rgb.shape[0]:
            row['reason'] = 'TRUNCATED'
            continue
        mask = cv2.drawContours(np.zeros_like(images['raw']), [contour], -1, 255, -1)
        mask &= images['raw']
        if not cv2.countNonZero(mask):
            row['reason'] = 'EMPTY_MASK'
            continue
        hit = locate_pixel(frame, x + w // 2, y + h // 2, radius=0)
        row['box_sample'] = hit.get('base')
        row['reason'] = verify(frame, row, mask, images, cfg)
    matches = [r for r in rows if r['reason'] == 'MATCH']
    stamp = frame.stamps[0]
    result = dict(observation_id=frame.key, frame_key=frame.key, stamp_ns=stamp,
                  frame_id=BASE, calibration=frame.calibration, config=asdict(cfg),
                  target='red_cube', source='offline', components=rows, count=len(matches),
                  color=bool(rows), localized=False, geometry_ok=False, executable=False,
                  unchecked=['IK', 'path', 'collisions', 'live_tracking', 'permission'])
    # 只对已验证的固定停车观察位给候选，不能将另一视角的精度直接套用。
    mount = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    expected = Rotation.from_euler('ZY', [cfg.observe_yaw, cfg.observe_pitch]).as_matrix() @ mount
    if (np.linalg.norm(frame.bc[:3, 3] - cfg.observe_xyz) > cfg.observe_tolerance
            or np.linalg.norm(frame.bc[:3, :3] - expected) > cfg.observe_tolerance):
        result['status'] = 'UNVERIFIED_VIEW'
    elif len(matches) != 1:
        result['status'] = ('AMBIGUOUS' if matches else
                            rows[0]['reason'] if len(rows) == 1 else
                            'NO_MATCH' if rows else 'NO_RED')
    else:
        row = matches[0]
        p = row['object']['xyz']
        obj = matrix(p, Rotation.identity())
        result.update(localized=True, selected=row['id'], target_id=f'red_cube/{frame.key}',
                      **grasp(obj, cfg))
        result.update(status=result.pop('reason', 'GEOMETRY_ONLY'),
                      geometry_ok='candidate' in result)
    result['processing_ms'] = (time.monotonic() - start) * 1000
    return result, images
