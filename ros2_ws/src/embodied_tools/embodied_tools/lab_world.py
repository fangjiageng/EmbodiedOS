"""只操作已验证分区中本任务的静态试验块。Gazebo Transport 回调不做 ROS 状态变更。"""
from collections import deque
import time
from xml.etree import ElementTree as ET

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.sdf_generator_config_pb2 import SdfGeneratorConfig
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node
import numpy as np

from .kinematics import errors
from .scene_geometry import (BLOCK, FIXED, FRAME, collision_object, layout_of, local,
                             obstacle, shapes, transform)

PREFIX = '/world/manipulation_lab/'
BOT = 'embodied_bot'
MAX_AGE = .25
TRANSLATION_M, ANGLE_RAD = .001, .002
BLOCK_MARGIN = .006  # 每面 6 mm，给离散检查、基座抖动和轨迹跟踪留出余量。


def check_pose(name: str, actual: np.ndarray, expected: np.ndarray) -> None:
    delta, angle = errors(actual, expected)
    if not (delta <= TRANSLATION_M and angle <= ANGLE_RAD):
        raise ValueError(f'POSE_CHANGED {name} {delta:.6f}m {angle:.6f}rad')


class World:
    def __init__(self, pick=False):
        self.pick = pick
        self.node = Node()
        self.frames = deque(maxlen=32)
        if not self.node.subscribe(Pose_V, PREFIX+'pose/info', self.receive):
            raise RuntimeError('POSE_SUBSCRIPTION_FAILED')

    def receive(self, msg):
        # 控制通路在接收边界丢弃可动物体位姿。评测器另行订阅原始 Pose_V。
        if self.pick:
            for i in reversed(range(len(msg.pose))):
                # Pose_V 还包含独立的 visual 条目，不能让其泄漏目标或干扰换位屏障。
                if msg.pose[i].name in ('cube', 'cube_body', 'cube_body_visual',
                                       'duplicate', 'duplicate_body', 'duplicate_body_visual'):
                    del msg.pose[i]
        self.frames.append((time.monotonic(), msg))

    def poses(self, now: float) -> dict:
        # Transport 和 /clock 不同队列，刚到的新帧可能比已处理的时钟更靠前。
        # 取最近的同窗帧，同时限制源时间和本机收件年龄，不能靠重复旧消息保活。
        current = time.monotonic()
        age = lag = float('inf')
        for wall, msg in reversed(list(self.frames)):
            t = msg.header.stamp
            age, lag = current-wall, now-t.sec-t.nsec*1.e-9
            if age <= MAX_AGE and -.05 <= lag <= MAX_AGE:
                break
        else:
            raise ValueError(f'STALE_GAZEBO_POSE wall={age:.3f} lag={lag:.3f}')
        poses = {p.name: p for p in msg.pose}
        if len(poses) != len(msg.pose) or not {BOT, FRAME} <= poses.keys():
            raise ValueError('AMBIGUOUS_GAZEBO_FRAME')
        return poses


class Commands:
    def __init__(self):
        self.node = Node()

    def request(self, service, req, reply=Boolean):
        ok, result = self.node.request(PREFIX+service, req, type(req), reply, 1500)
        if not ok or (reply is Boolean and not result.data):
            raise ValueError('GAZEBO_REQUEST_FAILED '+service)
        return result

    def read(self, pick=False) -> dict:
        config = SdfGeneratorConfig()
        config.global_entity_gen_config.expand_include_tags.data = True
        data = self.request('generate_world_sdf', config, StringMsg).data
        try:
            world = ET.fromstring(data).find('world')
        except ET.ParseError as exc:
            raise ValueError('INVALID_WORLD_SDF') from exc
        if world is None or world.get('name') != 'manipulation_lab':
            raise ValueError('WRONG_WORLD')
        models = {m.get('name'): m for m in world.findall('model')}
        if pick:
            # 两种夹具共用相同名义输入，不使用运行时方块模型的存在性或变换。
            models.pop('cube', None)
            models.pop('duplicate', None)
            for m in list(world.findall('model')):
                if m.get('name') in ('cube', 'duplicate'):
                    world.remove(m)
        required = FIXED-{'cube'} if pick else FIXED
        if (models.keys()-{BLOCK} != required | {BOT, 'ground'} or
                len(models) != len(world.findall('model')) or world.find('include') is not None):
            raise ValueError('UNEXPECTED_GAZEBO_MODELS '+str(sorted(models)))
        if any(models[k].findtext('static') not in ('true', '1')
               for k in models.keys()-{BOT, 'cube', 'cylinder'}):
            raise ValueError('UNEXPECTED_DYNAMIC_MODEL')
        return models

    def switch(self, old: str, new: str) -> dict:
        # 只删已识别的旧模型。服务成功仅代表入队，必须在运行时 SDF 中观察到变更。
        if old != 'clear':
            self.request('remove', Entity(name=BLOCK, type=Entity.MODEL))
            models = self.wait('clear')
        if new != 'clear':
            self.request('create', EntityFactory(name=BLOCK, sdf=obstacle(new), allow_renaming=False))
            models = self.wait(new)
        return models

    def wait(self, layout: str) -> dict:
        deadline = time.monotonic()+3.
        while time.monotonic() < deadline:
            models = self.read()
            if layout_of(models.get(BLOCK)) == layout:
                return models
            time.sleep(.03)
        raise ValueError('LAYOUT_TIMEOUT '+layout)


def planning_object(model, pose):
    obj = collision_object(model, pose)
    if obj.id == BLOCK:
        box = obj.primitives[0]
        box.dimensions = [d+2*BLOCK_MARGIN for d in box.dimensions]
    return obj


def collect(models: dict, poses: dict) -> tuple[dict, dict]:
    # Pose_V 的 model 位姿在世界系，Link 在各自模型系，不能把 odom 当作世界。
    wp = transform(poses[BOT]) @ transform(poses[FRAME])
    anchors = {BOT: wp}
    objects = {}
    for name in models.keys()-{BOT}:
        model = models[name]
        wm = transform(poses[name])
        check_pose(name, wm, local(model))
        for link in model.findall('link'):
            key = link.get('name')
            check_pose(key, transform(poses[key]), local(link))
            anchors[key] = local(link)
        anchors[name] = wm
        if name == 'ground':
            # 轮胎支撑接触不写入 ACM。仅在水平地面与 P 一致时使用原 20 mm 离地检查。
            floor = shapes(collision_object(model))
            if len(floor) != 1:
                raise ValueError('UNKNOWN_GROUND')
            _, size, center = floor[0]
            if (size != [12., 12., .1] or abs(center[2, 3]+size[2]/2) > 1.e-6
                    or not np.allclose(center[:3, 2], [0, 0, 1])
                    or abs(wp[2, 3]) > TRANSLATION_M
                    or np.linalg.norm(wp[:2, 2]) > ANGLE_RAD):
                raise ValueError('GROUND_REFERENCE_CHANGED')
        else:
            objects[name] = planning_object(model, np.linalg.inv(wp) @ wm)
    return objects, anchors


def verify_poses(anchors: dict, poses: dict) -> None:
    if (BLOCK in poses) != (BLOCK in anchors):
        raise ValueError('OBSTACLE_CHANGED')
    for name, reference in anchors.items():
        if name not in poses:
            raise ValueError('MISSING_ENTITY '+name)
        actual = transform(poses[name])
        if name == BOT:
            actual = actual @ transform(poses[FRAME])
        check_pose(name, actual, reference)
