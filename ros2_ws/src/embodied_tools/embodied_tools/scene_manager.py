"""单线程执行槽内的场景事务。子进程只等待 Gazebo RPC，不能更改计划或许可。"""
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
import os
import signal
import time
import uuid
from xml.etree import ElementTree as ET

from embodied_interfaces.srv import ManageScene
from moveit_msgs.msg import CollisionObject, PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene
import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.task import Future

from .kinematics import errors
from .tf_common import parameter
from .lab_world import Commands, PREFIX, World, collect, planning_object, verify_poses
from .planned_path import pose_list
from .scene_geometry import (BLOCK, FRAME, LAYOUTS, difference, index,
                             layout_of, local, obstacle, shapes)


# Gazebo 浮点沉降/机器人停稳微动容差。权威场景已写入后仍按 1e-6 监测。
PHYSICAL_TOLERANCE = .0001


def isolate_worker():
    # 子进程不参与 ROS 发现，退出交给父进程，避免 Ctrl+C 打断 Transport 回包。
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "OFF"
    signal.signal(signal.SIGINT, signal.SIG_IGN)


def gazebo(fn, *args):
    # Transport 同步请求持有 GIL，不能与位姿回调或控制定时器共用进程。
    return fn(Commands(), *args)


class Manager:
    def __init__(self, planner):
        self.planner = planner
        self.api = planner.api
        self.apply = self.api.create_client(ApplyPlanningScene, '/apply_planning_scene')
        # 独立回调组允许服务 await 期间继续处理时钟、监控和服务回包。
        self.service = self.api.create_service(ManageScene, '/robot/scene', self.manage,
                                               callback_group=MutuallyExclusiveCallbackGroup())
        self.pick = None
        pick_config = parameter(self.api, 'pick_config', '')
        if pick_config:
            if pick_config.endswith('/visual_pick.yaml'):
                from .visual_task import VisualPick
                self.pick = VisualPick(self, pick_config)
            else:
                from .pick_task import Pick
                self.pick = Pick(self, pick_config)
        self.world = World(bool(self.pick))
        self.worker = ProcessPoolExecutor(max_workers=1, initializer=isolate_worker,
                                          mp_context=multiprocessing.get_context("spawn"))
        self.revision = 0
        self.expected = self.anchors = self.pending = None
        self.session = uuid.uuid4().hex
        self.reason = 'NOT_SYNCED'
        self.writing = False
        self.last = 0.
        self.names = set()
        self.owner = None
        self.warmup = self.discovery = self.waiting = None

    def close(self):
        if self.pick:
            self.pick.close()
        self.world.node.unsubscribe(PREFIX+'pose/info')
        self.worker.shutdown(wait=True)

    def lost(self, reason: str) -> None:
        self.reason = reason
        self.expected = None
        self.session = uuid.uuid4().hex
        if self.pending and not self.pending.done():
            self.planner.scene.remove_pending_request(self.pending)
            self.pending.cancel()
        self.pending = None

    def poses(self):
        return self.world.poses(self.api.inputs.clock.stamp)

    def source(self) -> bytes:
        providers = self.api.get_publishers_info_by_topic('/monitored_planning_scene')
        if (len(providers) != 1
                or self.api.count_services('/get_planning_scene') != 1
                or self.api.count_services('/apply_planning_scene') != 1):
            raise ValueError(f'SCENE_UNAVAILABLE providers={len(providers)}')
        return bytes(providers[0].endpoint_gid)

    def require(self) -> None:
        if self.expected is None:
            raise ValueError('SCENE_INVALID '+self.reason)
        poses = self.poses()
        if self.names != poses.keys():
            raise ValueError('GAZEBO_ENTITIES_CHANGED')
        verify_poses(self.anchors, poses)
        if self.owner != self.source():
            raise ValueError('SCENE_RESTARTED')

    def verify(self, scene: PlanningScene) -> None:
        self.require()
        changes = difference(self.expected, index(scene.world.collision_objects))
        if changes:
            raise ValueError('SCENE_CHANGED '+str(changes))

    def tick(self, wall: float):
        if self.waiting is not None and self.planner.cause and not self.waiting.done():
            self.waiting.set_exception(ValueError(self.planner.cause))
        if self.discovery is not None and not self.discovery.done():
            self.discovery.set_result(None)
        if self.pick:
            self.pick.tick(wall)
        if self.writing or self.expected is None:
            return
        p = self.planner
        try:
            self.require()
            # 运动中没有静止关节快照，仍需检查同戳工具 TF 和 FK。
            if self.api.task:
                p.verify_tf()
            if self.pending and self.pending.done():
                msg = self.pending.result().scene
                self.pending = None
                p.signature(msg, None)
            if self.pending and wall-self.last > .5:
                raise ValueError('SCENE_TIMEOUT')
            if not self.pending and wall-self.last > .12:
                self.pending = p.scene.call_async(p.request_scene())
                self.last = wall
        except (RuntimeError, ValueError, KeyError) as exc:
            reason = str(exc)
            self.api.get_logger().warning('场景失效 '+reason)
            self.lost(reason)
            self.api.revoke(reason)

    async def wait(self, job):
        # 工作进程只算副本。通过单线程执行器交付，取消后迟到结果没有写权限。
        executor = self.api.executor
        future = self.waiting = Future(executor=executor)

        def finish(done):
            if not future.done():
                if done.exception():
                    future.set_exception(done.exception())
                else:
                    future.set_result(done.result())

        job.add_done_callback(lambda done: executor.create_task(finish, done))
        try:
            result = await future
        finally:
            self.waiting = None
        if self.planner.cause or time.monotonic() >= self.planner.deadline:
            raise ValueError(self.planner.cause or 'SCENE_TIMEOUT')
        return result

    async def physical(self, fn, *args):
        return await self.wait(self.worker.submit(gazebo, fn, *args))

    async def read(self):
        p = self.planner
        return (await p.call(p.scene, p.request_scene())).scene

    async def sync(self, operation):
        p = self.planner
        # 重启后服务与监视话题的 DDS 发现顺序不固定。仅在已撤权的显式恢复
        # 请求中等待首次发现。运行中的来源丢失仍立即撤权，多来源仍直接拒绝。
        if operation == 'sync' and not self.api.enabled and self.expected is None:
            until = min(p.deadline, time.monotonic()+self.api.discovery_timeout)
            while (not self.api.get_publishers_info_by_topic('/monitored_planning_scene')
                   or not p.scene.service_is_ready() or not self.apply.service_is_ready()):
                if time.monotonic() >= until or p.cause:
                    raise ValueError(p.cause or 'SCENE_UNAVAILABLE')
                self.discovery = Future(executor=self.api.executor)
                await self.discovery
        start, _, _ = p.snapshot()
        owner = self.source()
        if not self.warmup or not self.warmup.done():
            raise ValueError('SCENE_STARTING')
        self.warmup.result()
        models = await self.physical(Commands.read, bool(self.pick))
        old = layout_of(models.get(BLOCK))
        layout = old if operation in ('sync', 'show') else operation
        expected, anchors = collect(models, self.poses())
        if self.pick:
            if old != 'clear':
                raise ValueError('PICK_REQUIRES_CLEAR_LAYOUT')
            self.pick.nominal(expected)
        current = await self.read()
        actual = index(current.world.collision_objects)
        if operation == 'show':
            return self.describe(old, expected, actual)
        # 在改动物理场景之前，先检查身份、外来物体、ACM 及候选布局下的当前整机。
        p.signature(current, start, syncing=True)
        foreign = actual.keys()-expected.keys()-{BLOCK}
        if foreign:
            raise ValueError('FOREIGN_OBJECTS '+str(sorted(foreign)))
        if layout != old:
            candidate = expected.copy()
            candidate.pop(BLOCK, None)
            if layout != 'clear':
                model = ET.fromstring(obstacle(layout)).find('model')
                pose = np.linalg.inv(anchors['embodied_bot']) @ local(model)
                candidate[BLOCK] = planning_object(model, pose)
            current.world.collision_objects = list(candidate.values())
            p.check_one(current, p.snapshot()[0])
            verify_poses(anchors, self.poses())
            models = await self.physical(Commands.switch, old, layout)
            expected, anchors = collect(models, self.poses())
            current = await self.read()
            actual = index(current.world.collision_objects)
            p.signature(current, p.snapshot()[0], syncing=True)
        changes = difference(expected, actual, PHYSICAL_TOLERANCE)
        if changes:
            diff = PlanningScene(is_diff=True, robot_state=RobotState(is_diff=True))
            for name in changes:
                if name in expected:
                    diff.world.collision_objects.append(expected[name])
                elif name == BLOCK:
                    removed = CollisionObject(id=name, operation=CollisionObject.REMOVE)
                    removed.header.frame_id = FRAME
                    diff.world.collision_objects.append(removed)
                else:
                    raise ValueError('FOREIGN_OBJECT '+name)
            if not (await p.call(self.apply, ApplyPlanningScene.Request(scene=diff))).success:
                raise ValueError('APPLY_FAILED '+str(changes))
        # 只有权威读回和第二次实测通过才提交版本。重复同步不消费原计划。
        current = await self.read()
        actual = index(current.world.collision_objects)
        remaining = difference(expected, actual, PHYSICAL_TOLERANCE)
        if remaining:
            raise ValueError('READBACK_MISMATCH '+str(remaining))
        q = p.snapshot()[0]
        p.signature(current, q, syncing=True)
        p.check_one(current, q)
        poses = self.poses()
        verify_poses(anchors, poses)
        if self.source() != owner:
            raise ValueError('SCENE_RESTARTED')
        if self.owner != owner:
            self.session = uuid.uuid4().hex
            self.expected = None
        self.owner = owner
        if self.expected is None or changes or difference(self.expected, actual):
            self.revision += 1
            p.drop_preview('SCENE_VERSION_CHANGED')
            p.epoch += 1
        self.names = set(poses)
        self.expected, self.anchors = actual, anchors
        self.reason = ''
        return self.describe(layout, expected, actual)

    def describe(self, layout, expected, actual):
        delta = {k: errors(a[2], b[2])
                 for k in expected.keys() & actual.keys()
                 for a, b in [(shapes(expected[k])[0], shapes(actual[k])[0])]}
        return dict(layout=layout, session=self.session, revision=self.revision,
                    reason=self.reason, first_pose_error_m_rad=delta,
                    diff=difference(expected, actual, PHYSICAL_TOLERANCE), frame=FRAME,
                    objects={k: [(kind, dims, pose_list(t)) for kind, dims, t in shapes(v)]
                             for k, v in actual.items()})

    async def manage(self, req: ManageScene.Request, response: ManageScene.Response):
        p = self.planner
        op = req.operation
        if self.pick and (op not in ('sync', 'show') or self.pick.used):
            response.detail = 'PICK_LAYOUT_LOCKED'
            return response
        if (p.busy or self.api.task or self.api.closing or not self.api.sim.lab
                or op not in (*LAYOUTS, 'show', 'sync')):
            response.detail = 'BUSY_OR_INVALID_LAB_REQUEST'
            return response
        p.busy = True
        self.writing = op != 'show'
        p.deadline = time.monotonic()+12.
        p.cause = ''
        if self.writing and self.pending:
            if not self.pending.done():
                p.scene.remove_pending_request(self.pending)
                self.pending.cancel()
            self.pending = None
        try:
            response.detail = json.dumps(await self.sync(op))
            response.success = True
        except (RuntimeError, ValueError, KeyError) as exc:
            response.detail = str(exc)
            self.lost(str(exc))
            self.api.revoke('SCENE_SYNC_FAILED')
        finally:
            p.busy = self.writing = False
        return response
