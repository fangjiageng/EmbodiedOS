"""实验室唯一几何源是碰撞 SDF。这里只接受当前世界实际使用的平坦模型与局部位姿。"""
import math
from xml.etree import ElementTree as ET

from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject as Object
import numpy as np
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive as Shape

from .kinematics import matrix, quaternion

FRAME = 'base_footprint'
BLOCK = 'test_obstacle'
FIXED = {'workbench', 'tray', 'cube', 'cylinder'}
# 以第 1 轴为圆心的静态试验块，单位 m、rad。仅在已确认停稳后切换。
LAYOUTS = {'clear': None, 'detour': (.60, '.085 .055 .10'),
           'blocked': (1.20, '.085 .055 .10'), 'wide': (.60, '.10 .08 .12')}


def obstacle(layout: str) -> str:
    angle, size = LAYOUTS[layout]
    x, y = -.06+.3875*math.cos(angle), .3875*math.sin(angle)
    box = f'<geometry><box><size>{size}</size></box></geometry>'
    return f"""<sdf version="1.10"><model name="{BLOCK}">
      <static>true</static><pose>{x} {y} .505 0 0 {angle}</pose>
      <link name="gate"><collision name="solid">{box}</collision>
      <sensor name="gate_contacts" type="contact"><contact><collision>solid</collision></contact></sensor>
      <visual name="red">{box}<material><diffuse>1 .12 .05 1</diffuse></material></visual>
      </link></model></sdf>"""


def transform(pose) -> np.ndarray:
    p, q = pose.position, pose.orientation
    xyz, rot = [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]
    if not np.isfinite(xyz+rot).all() or abs(np.linalg.norm(rot)-1.) > 1.e-4:
        raise ValueError('INVALID_SCENE_POSE')
    return matrix(xyz, Rotation.from_quat(rot))


def message(t: np.ndarray) -> Pose:
    pose = Pose()
    p, q = pose.position, pose.orientation
    p.x, p.y, p.z = t[:3, 3].tolist()
    q.x, q.y, q.z, q.w = quaternion(t).tolist()
    return pose


def local(tag) -> np.ndarray:
    pose = tag.find('pose')
    if pose is None:
        return np.eye(4)
    if (pose.get('relative_to') or pose.get('degrees', 'false') != 'false'
            or pose.get('rotation_format', 'euler_rpy') != 'euler_rpy'):
        raise ValueError('UNSUPPORTED_SDF_FRAME')
    v = np.array(pose.text.split(), float)
    if len(v) != 6 or not np.isfinite(v).all():
        raise ValueError('INVALID_SDF_POSE')
    return matrix(v[:3], Rotation.from_euler('xyz', v[3:]))


def primitive(tag) -> Shape:
    geom = tag.find('geometry')
    if geom.find('box') is not None:
        size = [float(v) for v in geom.findtext('box/size').split()]
        if len(size) == 3:
            return Shape(type=Shape.BOX, dimensions=size)
    if geom.find('cylinder') is not None:
        return Shape(type=Shape.CYLINDER, dimensions=[
            float(geom.findtext('cylinder/'+v)) for v in ('length', 'radius')])
    raise ValueError('UNSUPPORTED_SHAPE')


def collision_object(model, parent=None) -> Object:
    if model.find('model') is not None or model.find('include') is not None:
        raise ValueError('NESTED_SDF_MODEL')
    # T_P_M 只放在整体 pose，子形状仅含 T_M_link @ T_link_C。
    obj = Object(id=model.get('name'), pose=message(local(model) if parent is None else parent))
    obj.header.frame_id = FRAME
    for link in model.findall('link'):
        for item in link.findall('collision'):
            obj.primitives.append(primitive(item))
            obj.primitive_poses.append(message(local(link) @ local(item)))
    return obj


def shapes(obj: Object) -> list:
    if (obj.header.frame_id != FRAME or not obj.primitives or obj.meshes or obj.planes
            or obj.subframe_names or obj.operation != Object.ADD):
        raise ValueError('UNSUPPORTED_GEOMETRY '+obj.id)
    parts = []
    for shape, pose in zip(obj.primitives, obj.primitive_poses, strict=True):
        size = list(shape.dimensions)
        if not all(math.isfinite(x) and x > 0 for x in size):
            raise ValueError('INVALID_SIZE '+obj.id)
        parts.append((shape.type, size, transform(obj.pose) @ transform(pose)))
    return parts


def same(a: Object, b: Object, tol: float = 1.e-6) -> bool:
    # MoveIt 可把首个子形状并入整体 pose。比较合成后的无序多重集，不能丢掉重复形状。
    pending = shapes(b)
    for kind, size, pose in shapes(a):
        for i, (other, dims, mount) in enumerate(pending):
            if (kind == other and len(size) == len(dims)
                    and max(abs(np.subtract(size, dims))) < 1.e-7
                    and np.max(abs(pose-mount)) < tol):
                pending.pop(i)
                break
        else:
            return False
    return a.id == b.id and not pending


def index(objects) -> dict:
    result = {o.id: o for o in objects}
    if len(result) != len(objects):
        raise ValueError('DUPLICATE_OBJECT')
    return result


def difference(expected: dict, actual: dict, tol: float = 1.e-6) -> list:
    return sorted((expected.keys() ^ actual.keys()) | {
        k for k in expected.keys() & actual.keys() if not same(expected[k], actual[k], tol)})


def layout_of(model) -> str:
    if model is None:
        return 'clear'
    for name, value in LAYOUTS.items():
        if value and same(collision_object(model), collision_object(
                ET.fromstring(obstacle(name)).find('model'))):
            return name
    raise ValueError('UNKNOWN_OBSTACLE')
