"""视觉模式和已知位姿模式共享 Pick 的受管执行、载荷和接触监控。"""
from collections import deque
from dataclasses import replace
import json
import time
from xml.etree import ElementTree as ET

from embodied_control.manager import ARM
from embodied_interfaces.action import PickAndPlace as Action
from moveit_msgs.msg import PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene
import numpy as np
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.task import Future
from std_msgs.msg import String
import yaml

from .kinematics import BASE
from .payload import Payload
from .pick_path import Recipe, STAGES, SUPPORT_GAP, preview
from .pick_task import Pick, WorkingCopy
from .plan_task import PlanTask
from .scene_geometry import FRAME, collision_object, index
from .visual_rules import STABILITY, TOPIC, compare, point, validate

ACTION = '/robot/pick_and_place'


class GuardedPlan(PlanTask):
    """碰撞复算和最后一次场景查询也需要时间，在控制器出口再读一次观测。"""

    def start_error(self):
        error = super().start_error()
        if error:
            return error
        owner = self.planner.lab.pick
        if not owner.running or owner.run_id != self.internal:
            return 'OWNER_CHANGED'
        if self.plan.summary['segment'] in ('entry', 'align', 'pick'):
            try:
                compare(owner.anchor, owner.current())
                # 从真正发令时最后一张合格观测的采集时间计时，不计入前面的碰撞复算。
                row = owner.latest()
                owner.rechecked = row['stamp_ns'] * 1.e-9
                owner.obs = row['frame_key']
                owner.event('dispatch_check', stamp=row['stamp_ns'])
            except ValueError as exc:
                return str(exc)
        return ''


class VisualPick(Pick):
    def __init__(self, manager, config):
        super().__init__(manager, config)
        self.frames = deque(maxlen=12)
        self.api.create_subscription(String, TOPIC, self.receive_frame, 2)
        self.save = self.api.create_publisher(String, '/camera/save_frame', 2)
        self.server = ActionServer(self.api, Action, ACTION, self.run,
                                   goal_callback=self.reserve, cancel_callback=self.cancel)
        self.handle = None
        self.barrier = self.armed = False
        self.limit = self.api.declare_parameter('visual_replans', 1).value
        if self.limit not in (0, 1):
            raise ValueError('visual_replans 必须为 0 或 1')

    def load(self, config):
        return Recipe(start=None, **yaml.safe_load(config.read_text()))

    def nominal(self, objects):
        self.cfg.verify_static(objects, cube=False)

    def close(self):
        self.server.destroy()
        super().close()

    def command(self, req, res):
        # 独立测试屏障只控制时序，不接收任何目标信息。正常启动从不开启。
        if req.operation == 'arm_barrier' and not self.api.enabled and not self.used:
            self.armed = res.success = True
            res.detail = '{}'
        elif self.barrier and req.operation == 'resume:' + self.run_id:
            self.barrier = False
            res.success = True
            res.detail = '{}'
        elif req.operation in ('status', 'report'):
            super().command(req, res)
            if req.operation == 'status':
                res.detail = json.dumps(dict(json.loads(res.detail), barrier=self.barrier))
        else:
            res.detail = 'VISION_ACTION_ONLY'
        return res

    def receive_frame(self, msg):
        try:
            row = json.loads(msg.data)
            if (self.frames and row.get('stamp_ns') and
                    self.frames[-1].get('stamp_ns') == row['stamp_ns']):
                return
            self.frames.append(row)
        except (TypeError, ValueError, AttributeError):
            self.frames.clear()

    def reserve(self, req):
        self.api.update()
        try:
            if (req.object_id, req.destination_id) != ('red_cube', 'right_tray'):
                raise ValueError('UNKNOWN_TARGET')
            if self.p.busy or self.api.task or self.used or self.api.closing:
                raise ValueError('BUSY_OR_RESET_REQUIRED')
            if not self.api.enabled:
                raise ValueError('DISABLED')
            self.lab.require()
            q = self.p.snapshot()[0]
            if max(abs(q[k]) for k in ARM) > .005 or sum(self.api.inputs.fingers) > .001:
                raise ValueError('NOT_HOME')
            if not self.fresh(time.monotonic()) or self.bits or not self.api.gripper.server_is_ready():
                raise ValueError('CONTACT_OR_GRIPPER_NOT_READY')
        except ValueError as exc:
            self.api.get_logger().warning(f'拒绝视觉抓放 {exc}')
            return GoalResponse.REJECT
        # 先占用与旧入口相同的唯一执行槽，再让 rclpy 调度 execute 协程。
        self.used = self.p.busy = True
        self.p.cause = ''
        self.p.deadline = time.monotonic() + 15.
        self.session = self.lab.session
        self.frames.clear()
        return GoalResponse.ACCEPT

    def cancel(self, handle):
        if not self.p.busy or not self.used or (self.handle and handle.goal_id != self.handle.goal_id):
            return CancelResponse.REJECT
        self.api.revoke('CANCELED')
        if self.handle:
            self.event('cancel_accepted', child=self.child_id())
        return CancelResponse.ACCEPT

    def child_id(self):
        task = self.api.task
        return bytes(task.child.goal_id.uuid).hex() if task and task.child else ''

    def event(self, kind, **evidence):
        self.out['timeline'].append(dict(event=kind, stage=self.stage, sim=self.now,
                                         wall=time.monotonic(), observation=self.obs,
                                         revision=self.lab.revision, plan=self.plan, **evidence))

    def feedback(self, detail):
        self.handle.publish_feedback(Action.Feedback(
            stage=self.stage, attempt=self.attempt, observation_id=self.obs,
            plan_id=self.plan, detail=detail))
        self.last_feedback = time.monotonic()

    def enter(self, stage):
        self.check()
        if self.out['stages']:
            self.out['stages'][-1].update(end=self.now, ok=True)
        self.stage = stage
        self.plan = ''
        self.p.deadline = min(self.end_wall, time.monotonic()+40.)
        self.out['stages'].append(dict(stage=stage, start=self.now, revision=self.lab.revision))
        self.event('enter')
        self.feedback('ENTER')
        self.api.get_logger().info(f'{self.run_id} {stage}')

    def tick(self, wall):
        super().tick(wall)
        if not self.running:
            return
        child = self.child_id()
        if child and child != self.last_child:
            self.last_child = child
            self.event('child_accepted', child=child)
        if wall - self.last_feedback >= .2:
            moving = child and self.api.task.stage == 'MOVING'
            self.feedback(self.p.cause or ('MOVING' if moving else 'WAITING'))
        if wall >= self.end_wall and not self.p.cause:
            self.api.revoke('TASK_TIMEOUT')
        if child and self.stage in ('PRE_GRASP', 'APPROACH') and self.plan and not self.p.cause:
            try:
                self.track()
            except ValueError as exc:
                self.event('tracking_failed', row=self.frames[-1] if self.frames else None)
                if self.frames and self.frames[-1].get('frame_key'):
                    self.save.publish(String(data=self.frames[-1]['frame_key']))
                self.api.revoke(str(exc))

    def latest(self):
        if not self.frames:
            raise ValueError('NO_FRAME')
        row = self.frames[-1]
        validate(row, self.now, time.monotonic(), self.camera)
        return row

    def current(self):
        return point(self.latest(), self.cfg, self.mount)

    def track(self):
        row = self.latest()
        if row['status'] == 'GEOMETRY_ONLY':
            compare(self.anchor, point(row, self.cfg, self.mount))
            return
        # 仅在最后一段垂直慢速进给中允许指垫遮住局部轮廓。
        # 仍要求新图、可见的单个红色区域和原计划的有界距离与时间。
        if (self.stage == 'APPROACH' and row['red'] == 1
                and row['status'] in ('SIZE_MERGED_OR_OCCLUDED', 'TOP_OCCLUDED',
                                      'SILHOUETTE_MISMATCH', 'NO_TABLE_SUPPORT',
                                      'HEIGHT_OR_OCCLUSION', 'DEPTH_CONFLICT')
                and (self.now - self.rechecked <= 5. or
                     (self.api.task is not None and self.api.task.terminal
                      and self.api.task.stage == 'VERIFYING'))
                and self.face is not None and 'face' in row
                and np.all(abs(np.subtract(row['face'], self.face)) <= [.0015, .002])):
            if not self.shadow:
                self.event('face_tracking', row=row, anchor=self.face)
                self.save.publish(String(data=row['frame_key']))
                self.shadow = True
            return
        raise ValueError(row['status'])

    async def observe(self, placement=False):
        start = self.now
        end = time.monotonic() + 4.
        last = 'NO_FRAME'
        while time.monotonic() < end:
            self.check()
            rows = list(self.frames)[-3:]
            if len(rows) == 3 and all(r.get('stamp_ns', 0)*1.e-9 > start for r in rows):
                try:
                    pubs = self.api.get_publishers_info_by_topic(TOPIC)
                    if len(pubs) != 1 or pubs[0].node_name != 'side_observer':
                        raise ValueError('UNTRUSTED_CAMERA')
                    pts = []
                    # 先检查最新帧，避免较早帧过期掩盖当前的越界、歧义等拒绝原因。
                    # 放行仍要求整个窗口通过时效、几何与稳定性检查。
                    for row in reversed(rows):
                        validate(row, self.now, time.monotonic(), self.camera)
                        self.camera = row['session']
                        pts.append(point(row, self.cfg, self.mount, placement))
                    dt = np.diff([r['stamp_ns'] for r in rows])
                    if min(dt) <= 0 or np.max(np.ptp(pts, axis=0)) > STABILITY:
                        raise ValueError('UNSTABLE')
                    row = rows[-1]
                    self.obs = row['frame_key']
                    self.observed_face = row.get('face')
                    self.event('placement' if placement else 'measurement', row=row,
                               stamps=[r['stamp_ns'] for r in rows], xyz=pts[0].tolist())
                    self.save.publish(String(data=self.obs))
                    return pts[0]
                except ValueError as exc:
                    last = str(exc)
                    if last in ('AMBIGUOUS', 'OBSERVATION_CHANGED', 'HISTORY', 'WRONG_TOOL_OFFSET'):
                        break
            elif rows:
                last = rows[-1].get('status', 'NO_FRAME') if not rows[-1].get('live') else last
            await self.next_tick()
        self.event('observation_failed', reason=last, last=self.frames[-1] if self.frames else None)
        if placement and last == 'OUTSIDE_TRAY':
            self.placement = 'FAILED'
            raise ValueError(last)
        raise ValueError('PLACE_UNVERIFIED' if placement else last)

    async def next_tick(self):
        self.waiter = Future(executor=self.api.executor)
        await self.waiter

    async def install(self, xyz):
        self.cfg = replace(self.cfg, start=xyz.tolist())
        self.anchor = xyz
        self.face = self.observed_face
        self.targets = self.cfg.targets()
        lab = self.lab
        scene = await lab.read()
        self.p.signature(scene, self.p.snapshot()[0])
        self.check()
        # 只借用碰撞几何，不读 SDF 位姿。支撑间隙只加在规划副本上。
        cube = ET.parse(self.world_file).find("world/model[@name='cube']")
        cube.remove(cube.find('pose'))
        pose = self.cfg.source.copy()
        pose[2, 3] = self.cfg.surface + self.cfg.cube_size/2 + SUPPORT_GAP
        obj = collision_object(cube, pose)
        expected = dict(lab.expected, cube=obj)
        self.cfg.verify_static(expected)
        diff = PlanningScene(is_diff=True, robot_state=RobotState(is_diff=True))
        diff.world.collision_objects.append(obj)
        lab.writing = True
        if lab.pending and not lab.pending.done():
            self.p.scene.remove_pending_request(lab.pending)
            lab.pending.cancel()
        lab.pending = None
        try:
            if not (await self.p.call(lab.apply, ApplyPlanningScene.Request(scene=diff))).success:
                raise ValueError('APPLY_FAILED')
            scene = await lab.read()
            self.check()
            self.payload = Payload(WorkingCopy(self.p.xml))
            self.payload.copy.apply(scene)
            self.payload.recover(index(scene.world.collision_objects)['cube'])
            lab.expected = expected
            self.p.signature(scene, self.p.snapshot()[0])
            lab.revision += 1
            self.p.epoch += 1
            self.event('readback', center=xyz.tolist(), tcp=self.targets['pick'].tolist())
            return scene
        except Exception:
            lab.lost('SYNC_UNCONFIRMED')
            raise
        finally:
            lab.writing = False

    def arm_task(self, plan):
        return GuardedPlan(self.api, plan)

    async def before_arm(self, name, plan):
        self.plan = plan.uid
        plan.summary.update(observation=self.obs, anchor=self.anchor.tolist())
        self.event('planned', segment=name, start=plan.start,
                   end=list(plan.path.message.points[-1].positions))
        if name == 'entry' and self.armed:
            self.armed = False
            self.barrier = True
            self.feedback('BARRIER')
            await self.until(lambda: not self.barrier, 12.)
        if name in ('entry', 'align', 'pick'):
            try:
                compare(self.anchor, await self.observe())
            except ValueError as exc:
                self.event('discard', reason=str(exc))
                self.p.epoch += 1
                raise
            if name == 'entry':
                self.enter('PRE_GRASP')
                self.plan = plan.uid
            if name == 'pick':
                self.shadow = False
            self.event('recheck_ok')
        self.feedback('CHECKED')

    async def sequence(self):
        self.enter('CHECK')
        self.mount = self.p.geometry.model.pose({}, BASE, FRAME)
        self.p.signature(await self.lab.read(), self.p.snapshot()[0])
        for attempt in range(self.limit+1):
            self.enter('OBSERVE')
            await self.until(lambda: len(self.frames) >= 3, 5.)
            self.enter('LOCALIZE')
            xyz = await self.observe()
            self.enter('SYNC_SCENE')
            scene = await self.install(xyz)
            self.enter('PLAN')
            job = self.lab.worker.submit(preview, self.p.xml, scene, self.p.snapshot()[0], self.cfg)
            self.out['preview'] = await self.lab.wait(job)
            self.check()
            if not attempt:
                await self.width(self.cfg.open)
            try:
                await self.arm('entry')
                break
            except ValueError as exc:
                if str(exc) != 'TARGET_MOVED' or attempt >= self.limit or self.api.task:
                    raise
                self.check()
        await self.arm('align')
        self.enter('RECHECK')
        compare(self.anchor, await self.observe())
        for stage in STAGES[1:]:
            self.enter(stage)
            if stage == 'CLOSE':
                self.attempt = 1
                self.grasp = 'UNKNOWN'
            elif stage == 'RELEASE':
                self.placement = 'UNKNOWN'
            await self.perform()
            if stage == 'TEST_LIFT':
                self.grasp = 'CONFIRMED'
                self.event('held', rise=self.out['lift_tcp_m'], contacts=self.bits,
                           width=sum(self.api.inputs.fingers), since=self.both)
                self.feedback('HELD')
                # 给低位持物取消留出可观察的稳定窗口，不启动下一段。
                start = self.now
                await self.until(lambda: self.now-start >= .6 and self.sustained(self.both))
            elif stage == 'RELEASE':
                self.event('detached', width=sum(self.api.inputs.fingers), bits=self.bits)
            elif stage == 'VERIFY':
                await self.observe(placement=True)
                if not self.released():
                    raise ValueError('PLACE_UNVERIFIED')
                self.placement = 'CONFIRMED'
        self.enter('FINISH')
        self.p.snapshot()

    async def run(self, handle):
        self.handle = handle
        self.run_id = bytes(handle.goal_id.uuid).hex()
        self.obs = self.plan = self.camera = self.last_child = ''
        self.grasp = self.placement = 'NOT_CHECKED'
        self.attempt = 0
        self.out = dict(run_id=self.run_id, session=self.session, start_s=self.now,
                        stages=[], timeline=[], commands=[], samples=[])
        self.running, self.status = True, 'ACTIVE'
        self.last_feedback = time.monotonic()
        self.end_wall = self.last_feedback + 145.
        reason = ''
        try:
            await self.sequence()
            self.check()
        except Exception as exc:
            reason = self.p.cause or str(exc) or type(exc).__name__
            if reason == 'EMPTY':
                self.grasp = 'FAILED'
            self.api.revoke(reason)
        self.barrier = False
        # 即使取消发生在规划或两段之间，也要等请求之后的新鲜停止反馈。
        inputs = self.api.inputs
        after = self.now
        deadline = time.monotonic() + self.api.stop_timeout
        stopped = False
        while time.monotonic() < deadline:
            stopped = (self.api.task is None and inputs.arm.ready and inputs.grip.ready
                       and inputs.base.ready and min(inputs.arm.last, inputs.grip.last,
                                                    inputs.base.last) >= after + .25)
            if stopped:
                break
            await self.next_tick()
        canceled = handle.is_cancel_requested
        reason = ('CANCELED' if canceled else reason or self.p.cause
                  or ('' if stopped else 'STOP_UNCONFIRMED'))
        success = not reason
        if success:
            self.out['stages'][-1].update(end=self.now, ok=True)
        self.event('terminal', reason=reason, stopped=stopped, bits=self.bits,
                   width=sum(inputs.fingers))
        status = 'CANCELED' if canceled else 'SUCCEEDED' if success else 'ABORTED'
        self.finish(reason, status)
        self.out.update(stopped=stopped, grasp=self.grasp, placement=self.placement,
                        attempts=self.attempt)
        if canceled:
            handle.canceled()
        elif success:
            handle.succeed()
        else:
            handle.abort()
        return Action.Result(success=success, code=reason.split()[0] if reason else 'OK',
                             failed_stage='' if success else self.stage, message=reason or status,
                             grasp_status=self.grasp, placement_status=self.placement,
                             stop_confirmed=stopped, trace_id=self.run_id)
