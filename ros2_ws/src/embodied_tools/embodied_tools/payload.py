"""仅修改传入的 MoveIt 副本。物理夹持和释放确认必须由上层提供。"""
from copy import deepcopy

from moveit_msgs.msg import (AllowedCollisionEntry, AttachedCollisionObject,
                             CollisionObject, PlanningScene, RobotState)
import numpy as np

from .scene_geometry import FRAME, index, message, same, transform

TOUCH = ('left_finger_link', 'right_finger_link')
LINK = 'gripper_link'


def permissions(acm) -> dict:
    return {frozenset((a, b)): value
            for a, row in zip(acm.entry_names, acm.entry_values, strict=True)
            for b, value in zip(acm.entry_names, row.enabled, strict=True)}


def edit(acm, item, values):
    """只改方块与两根手指的对称项。其他模块的条目沿用最近读回值。"""
    names = acm.entry_names
    if item not in names:
        names.append(item)
        for row in acm.entry_values:
            row.enabled.append(False)
        acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(names)))
    i = names.index(item)
    for link, value in values.items():
        j = names.index(link)
        acm.entry_values[i].enabled[j] = acm.entry_values[j].enabled[i] = value


class Payload:
    def __init__(self, copy, item='cube'):
        self.copy = copy
        self.item = item
        self.phase = 'unknown'
        self.reason = '等待核验'
        self.original = {}
        self.expected = None

    def lock(self, reason: str):
        # 未知时不碰世界、附着列表或许可，保留现场供恢复使用。
        self.phase, self.reason = 'unknown', reason

    def recover(self, observed):
        """显式确认世界物体重新可见且无临时权限。重启遇到残留附着时保持锁定。"""
        self.lock('未确认世界物体或碰撞权限')
        self.expected = deepcopy(observed)
        self.verify('world')
        self.phase, self.reason = 'world', ''

    def verify(self, phase, scene=None):
        if scene is None:
            scene = self.copy.read()
        world = index(scene.world.collision_objects)
        loads = [a for a in scene.robot_state.attached_collision_objects if a.object.id == self.item]
        acm = scene.allowed_collision_matrix
        flags = permissions(acm)
        allowed = {k: flags.get(frozenset((self.item, k)), False) for k in TOUCH}
        if (acm.default_entry_names or
                allowed != {k: phase == 'touch' or self.original.get(k, False) for k in TOUCH}):
            raise ValueError('PAYLOAD_ACM')
        if phase == 'attached':
            if (self.item in world or len(loads) != 1 or loads[0].link_name != LINK or
                    set(loads[0].touch_links) != set(TOUCH)):
                raise ValueError('ATTACHMENT_OWNER')
            obj = deepcopy(loads[0].object)
            if obj.header.frame_id != LINK:
                raise ValueError('ATTACHMENT_FRAME '+obj.header.frame_id)
            # 两个对象都在 L 系，转成相同的局部比较基准，不依赖 XML 形状顺序。
            obj.header.frame_id = FRAME
        elif loads or self.item not in world:
            raise ValueError('WORLD_OWNER')
        else:
            obj = world[self.item]
        if not same(obj, self.expected):
            raise ValueError('PAYLOAD_GEOMETRY')
        return scene

    def change(self, event: str, pl=None):
        if self.phase == 'unknown':
            raise ValueError('PAYLOAD_LOCKED '+self.reason)
        target = {'allow': 'touch', 'cancel': 'world', 'attach': 'attached', 'release': 'world'}[event]
        try:
            current = self.verify(self.phase)
            if target == self.phase:
                return
            if (self.phase, event) not in {('world', 'allow'), ('touch', 'cancel'),
                                           ('touch', 'attach'), ('attached', 'release')}:
                raise ValueError('INVALID_PAYLOAD_TRANSITION')
            diff = PlanningScene(is_diff=True, robot_state=RobotState(is_diff=True))
            if self.phase == 'touch' or event == 'allow':
                acm = current.allowed_collision_matrix
                flags = permissions(acm)
                if event == 'allow':
                    self.original = {k: flags.get(frozenset((self.item, k)), False) for k in TOUCH}
                    edit(acm, self.item, dict.fromkeys(TOUCH, True))
                else:
                    edit(acm, self.item, self.original)
                diff.allowed_collision_matrix = acm
            if event in ('attach', 'release'):
                removed = CollisionObject(id=self.item, operation=CollisionObject.REMOVE)
                if event == 'attach':
                    # 同一时刻 T_L_O = inv(T_P_L) @ T_P_O。只在附着列表内改用 L 表示。
                    self.expected.pose = message(np.linalg.inv(pl) @ transform(self.expected.pose))
                    obj = deepcopy(self.expected)
                    obj.header.frame_id = LINK
                    load = AttachedCollisionObject(link_name=LINK, object=obj, touch_links=list(TOUCH))
                    # Jazzy 在处理附着 ADD 时原子移除同 ID 世界物体，不能再重复 REMOVE。
                else:
                    self.expected.pose = message(pl @ transform(self.expected.pose))
                    load = AttachedCollisionObject(link_name=LINK, object=removed)
                    diff.world.collision_objects = [self.expected]
                diff.robot_state.attached_collision_objects = [load]
            self.copy.apply(diff)
            self.verify(target)
            self.phase = target
        except (ValueError, RuntimeError, KeyError) as exc:
            self.lock(str(exc))
            raise
