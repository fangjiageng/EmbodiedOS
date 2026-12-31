"""原始像素显示与只读 RViz 标记，显示层没有机器人控制接口。"""
import time

import cv2
import numpy as np
from geometry_msgs.msg import Point
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .frames import check_domain
from embodied_tools.sensor_checks import FAR, NEAR
from .geometry import BASE, Frame, unproject

TOPIC = '/camera/measurements'
ARROW_SCALE = 20.


def annotated(frame: Frame, hit: dict | None = None) -> np.ndarray:
    """原图不缩放。提示栏加在下方，鼠标坐标直接对应原图列和行。"""
    canvas = cv2.copyMakeBorder(cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR),
                                0, 76, 0, 0, cv2.BORDER_CONSTANT, value=(36, 29, 21))
    label = 'Click | N new live frame | C clear | Q quit'
    detail = 'Frozen   ' + frame.key
    if hit:
        u, v = hit['uv']
        color = (90, 245, 100) if hit['ok'] else (65, 75, 255)
        label = f'({u},{v})  ' + hit.get('reason', 'OK')
        if 'rect' in hit:
            x, y, w, h = hit['rect']
            cv2.drawMarker(canvas, (round(u), round(v)), color, cv2.MARKER_CROSS, 21, 1)
            cv2.rectangle(canvas, (x, y), (x + w - 1, y + h - 1), (0, 245, 255), 1)
            label += f"   {w}x{h}   valid {hit['count']}/{w * h} ({hit['fraction']:.0%})"
        if hit['ok']:
            label += f"   Z={hit['depth_m']:.6f} m"
            detail = 'B (m)  ' + '   '.join(f'{v:+.6f}' for v in hit['base'])
    for y, line in [(504, label), (532, detail)]:
        cv2.putText(canvas, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, .51,
                    (231, 240, 245), 1, cv2.LINE_AA)
    return canvas


def surface(frame: Frame) -> Marker:
    """用同一历史帧的稀疏 RGB-D 样本提供空间参照，不做插值、分割或真值查询。"""
    stride = 6
    v, u = np.mgrid[0:frame.depth.shape[0]:stride, 0:frame.depth.shape[1]:stride]
    z = frame.depth[v, u]
    valid = (z >= NEAR) & (z <= FAR)
    u, v = u[valid], v[valid]
    points = unproject(frame.k, u, v, z[valid])
    xyz = (frame.bc[:3, :3] @ points).T + frame.bc[:3, 3]
    m = Marker(ns='historical_rgbd', type=Marker.POINTS)
    m.header.frame_id = BASE
    m.header.stamp = Time(nanoseconds=frame.stamps[0]).to_msg()
    m.pose.orientation.w = 1.
    m.lifetime = Duration(seconds=1.).to_msg()
    m.scale.x = m.scale.y = .003
    m.color.a = .65
    m.points = [Point(x=x, y=y, z=z) for x, y, z in xyz.tolist()]
    m.colors = [ColorRGBA(r=r, g=g, b=b, a=.65)
                for r, g, b in (frame.rgb[v, u] / 255.).tolist()]
    return m


def markers(rows: list, stamp: int, frame: Frame | None = None) -> MarkerArray:
    """先删除本话题的旧结果。箭头从参考指向测量，误差放大 20 倍。"""
    clear = Marker(action=Marker.DELETEALL)
    clear.header.frame_id = BASE
    result = MarkerArray(markers=[clear])

    def add(kind, xyz, color):
        m = Marker(ns='historical_surface', id=len(result.markers), type=kind)
        m.header.frame_id = BASE
        m.header.stamp = Time(nanoseconds=stamp).to_msg()
        m.pose.orientation.w = 1.
        m.color.r, m.color.g, m.color.b, m.color.a = *color, 1.
        m.lifetime = Duration(seconds=1.).to_msg()
        if kind in (Marker.SPHERE, Marker.TEXT_VIEW_FACING):
            m.pose.position = Point(x=xyz[0], y=xyz[1], z=xyz[2])
            m.scale.x = m.scale.y = m.scale.z = .006
        elif kind == Marker.LINE_STRIP:
            m.scale.x = .0008
            m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in xyz]
        else:
            m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in xyz]
            m.scale.x, m.scale.y, m.scale.z = .001, .003, .003
        result.markers.append(m)

    for row in rows:
        if row.get('ok'):
            add(Marker.SPHERE, row['base'], (0., .9, .45))
            if 'reference' in row:
                ref = np.array(row['reference'])
                # 橙色圆环中心为参考，避免毫米级误差造成两个实心球完全重叠。
                angles = np.linspace(0., 2 * np.pi, 33)
                ring = np.c_[np.cos(angles), np.sin(angles), np.zeros_like(angles)]
                add(Marker.LINE_STRIP, ref + .006 * ring, (1., .65, .1))
                add(Marker.TEXT_VIEW_FACING, ref + [.018, 0., .014], (.85, .93, 1.))
                result.markers[-1].text = row['id']
                result.markers[-1].scale.z = .013
                end = ref + ARROW_SCALE * (np.array(row['base']) - ref)
                add(Marker.ARROW, (ref, end), (.9, .1, .15))
    if frame and len(result.markers) > 1:
        if frame.stamps[0] != stamp:
            raise ValueError('TIME_MISMATCH')
        result.markers.append(surface(frame))
    return result


class ResetWatch:
    """历史结果没有实时 Reader，单独观察 /clock，回跳就清除显示。"""

    def __init__(self, node):
        from rosgraph_msgs.msg import Clock
        from rclpy.qos import qos_profile_sensor_data

        self.last = 0
        self.reset = False
        node.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)

    def clock(self, msg) -> None:
        now = Time.from_msg(msg.clock).nanoseconds
        self.reset |= now < self.last
        self.last = now


def show_markers(rows: list, frame: Frame, seconds: float) -> None:
    """短时展示明确选取的历史结果。"""
    check_domain()
    if not np.isfinite(seconds) or seconds <= 0:
        raise ValueError('INVALID_DURATION')
    rclpy.init()
    node = rclpy.create_node('surface_markers')
    pub = node.create_publisher(MarkerArray, TOPIC, 1)
    watch = ResetWatch(node)
    message = markers(rows, frame.stamps[0], frame)
    until = time.monotonic() + seconds
    next_pub = 0.
    try:
        while rclpy.ok() and not watch.reset and time.monotonic() < until:
            if time.monotonic() >= next_pub:
                pub.publish(message)
                next_pub = time.monotonic() + .2
            rclpy.spin_once(node, timeout_sec=.02)
    finally:
        if rclpy.ok():
            pub.publish(markers([], 0))
        node.destroy_node()
        rclpy.try_shutdown()
