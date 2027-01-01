"""仅显示视觉测量。图像保留原始分辨率。RViz 只撤销本模块的固定编号。"""
from pathlib import Path

import cv2
from geometry_msgs.msg import Point
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from visualization_msgs.msg import Marker, MarkerArray

from .cube import CORNERS
from .geometry import BASE, Frame, project

TOPIC = '/camera/red_cube'
EDGES = [(i, i ^ bit) for i in range(8) for bit in (1, 2, 4) if not i & bit]


def render(frame: Frame, result: dict, images: dict) -> np.ndarray:
    image = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
    for key, color in [('inner', (225, 132, 50)), ('top', (48, 230, 150))]:
        mask = images[key] > 0
        image[mask] = image[mask] * .44 + np.array(color) * .56
    for row in result['components']:
        x, y, w, h = row['bbox']
        color = (80, 255, 170) if row['reason'] == 'MATCH' else (70, 195, 255)
        cv2.polylines(image, [np.array(row['contour'], np.int32)], True, color, 2)
        label = f"#{row['id']} {row['reason']}"
        cv2.putText(image, label, (min(x, 635 - len(label) * 9), max(33, y - 7)),
                    cv2.FONT_HERSHEY_SIMPLEX, .45, (22, 22, 22), 1, cv2.LINE_AA)
        if 'centroid' in row:
            cv2.drawMarker(image, tuple(np.rint(row['centroid']).astype(int)),
                           (255, 255, 255), cv2.MARKER_CROSS, 15, 2)
        if 'projected' in row:
            box = np.rint(row['projected']).astype(int)
            for i, j in EDGES:
                cv2.line(image, box[i], box[j], (255, 230, 80), 1, cv2.LINE_AA)
            obj = row['object']['xyz']
            camera = frame.bc[:3, :3].T @ (obj - frame.bc[:3, 3])
            center = np.rint(project(frame.k, camera)).astype(int)
            cv2.circle(image, center, 5, (0, 255, 255), 2)
    cv2.rectangle(image, (0, 0), (639, 24), (42, 33, 25), -1)
    label = f"{result['status']}   {frame.key}   n={result['count']}"
    cv2.putText(image, label, (8, 17), cv2.FONT_HERSHEY_SIMPLEX, .48,
                (220, 245, 255), 1, cv2.LINE_AA)
    return image


def save_images(directory: Path, frame: Frame, result: dict, images: dict) -> None:
    for name, data in dict(images, rgb=cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR),
                           overlay=render(frame, result, images)).items():
        if not cv2.imwrite(str(directory / (name + '.png')), data):
            raise OSError(f'图像写入失败 {directory}/{name}')


def markers(result: dict, historical: bool = False) -> MarkerArray:
    """几何候选有九个固定标记。单独话题和命名空间，不向 TF 发布目标。"""
    ns = 'red_cube_history' if historical else 'red_cube'
    stamp = Time(nanoseconds=result.get('stamp_ns', 0)).to_msg()
    out = MarkerArray()
    for i in range(9):
        m = Marker(ns=ns, id=i, action=Marker.DELETE)
        m.header.frame_id = BASE
        m.header.stamp = stamp
        out.markers.append(m)
    if not result.get('geometry_ok'):
        return out

    def point(p):
        return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))

    def add(index, kind, rgb, scale, coords):
        m = out.markers[index]
        m.action = Marker.ADD
        m.type = kind
        m.pose.orientation.w = 1.
        m.color.r, m.color.g, m.color.b = map(float, rgb)
        m.color.a = .25 if kind == Marker.CUBE else 1.
        m.scale.x, m.scale.y, m.scale.z = scale
        m.lifetime = Duration(seconds=.6 if historical else .25).to_msg()
        if kind in (Marker.CUBE, Marker.SPHERE):
            m.pose.position = point(coords)
        else:
            m.points = [point(p) for p in coords]

    row = result['components'][result['selected']]
    center = np.array(row['object']['xyz'])
    side = row['size']
    box = center + CORNERS * side / 2
    add(0, Marker.CUBE, (1, .14, .1), [side] * 3, center)
    add(1, Marker.LINE_LIST, (1, .45, .22), [.001, 0., 0.], box[np.ravel(EDGES)])
    add(2, Marker.SPHERE, (1, 1, 0), [.008] * 3, center)
    add(3, Marker.SPHERE, (1, 1, 1), [.006] * 3, row['surface'])
    candidate = result['candidate']
    tcp = np.array(candidate['grasp']['xyz'])
    pre = candidate['pre']['xyz']
    add(4, Marker.SPHERE, (.3, 1, 1), [.009] * 3, pre)
    add(5, Marker.ARROW, (.3, .9, 1), [.0025, .006, .01], [pre, tcp])
    axes = Rotation.from_quat(candidate['grasp']['xyzw']).as_matrix()
    for i, axis in enumerate(axes.T):
        add(6 + i, Marker.ARROW, np.eye(3)[i], [.002, .005, .008], [tcp, tcp + .046 * axis])
    return out
