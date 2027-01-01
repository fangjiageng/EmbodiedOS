"""单次已知位姿抓放。与 Planner、RobotApi 共用单线程执行槽，不向评测器请求数据。"""
from collections import deque
from copy import deepcopy
import json
from pathlib import Path
import time
import uuid
from xml.etree import ElementTree as ET

from embodied_control.manager import ARM
from embodied_interfaces.srv import ManageScene
from gz.msgs10.int32_pb2 import Int32
from gz.transport13 import Node
from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene
import numpy as np
from rclpy.task import Future

from .payload import LINK, Payload
from .pick_path import (Recipe, STAGES, SUPPORT_GAP, preview, segment, shifted, sweep, tcp)
from .plan_task import PlanTask
from .planning import Preview, robot_state
from .preset_task import WidthTask
from .scene_geometry import FRAME, collision_object, index
from .scene_path import Copy

TOPIC = '/pick/contacts'


class WorkingCopy(Copy):
    def apply(self, scene):
        super().apply(scene)
        self.diff = scene


class CheckedWidth(WidthTask):
    """每个指距子目标也要重新验证场景来源和控制权。"""
    def __init__(self, api, width, report):
        super().__init__(api, width)
        self.report = report
        self.revision = api.planner.lab.revision

    def start_error(self):
        lab = self.api.planner.lab
        try:
            lab.require()
        except ValueError as exc:
            return str(exc)
        if not self.api.inputs.arm.ready or lab.revision != self.revision or lab.writing:
            return 'GRIP_START_CHANGED'
        return ''

    def make_goal(self, state):
        goal, duration = super().make_goal(state)
        self.report.append(dict(target=goal.command.position[0], stamp=self.api.inputs.clock.stamp))
        return goal, duration

    def poll_child(self, wall):
        if self.result and self.result.done() and not self.terminal and not self.result.exception():
            reply = self.result.result()
            self.report[-1].update(status=reply.status, reached=reply.result.reached_goal,
                                   stalled=reply.result.stalled, width=sum(self.api.inputs.fingers),
                                   uuid=bytes(self.child.goal_id.uuid).hex())
        super().poll_child(wall)


def evidence(bits: int, width: float, cfg: Recipe) -> str:
    if bits & 16:
        return 'SENSOR_MISSING'
    if bits & 8:
        return 'UNEXPECTED_CONTACT'
    if bits & 35 == 3 and abs(width-cfg.cube_size) <= .0005:
        return 'BOTH'
    if bits & 3:
        return 'ASYMMETRIC_OR_WIDTH'
    return 'EMPTY' if abs(width-cfg.close) < .0004 else 'NO_CONTACT'


class Pick:
    def __init__(self, manager, config: str):
        self.lab, self.p, self.api = manager, manager.planner, manager.api
        self.cfg = self.load(Path(config))
        self.world_file = Path(config).parent.parent/'worlds/manipulation_lab.sdf'
        self.node = Node()
        self.samples = deque(maxlen=200)
        if not self.node.subscribe(Int32, TOPIC, self.receive):
            raise RuntimeError('PICK_CONTACTS_UNAVAILABLE')
        self.service = self.api.create_service(ManageScene, '/robot/pick', self.command)
        self.payload = None
        self.used = self.running = self.carrying = False
        self.last = self.both = self.free = self.support = 0.
        self.bits = 16
        self.stage = 'IDLE'
        self.run_id = ''
        self.waiter = None
        self.out = {}
        self.status = 'IDLE'

    def load(self, config: Path) -> Recipe:
        return Recipe.load(config)

    def close(self) -> None:
        self.node.unsubscribe(TOPIC)

    def receive(self, msg):
        stamp = msg.header.stamp
        self.samples.append((stamp.sec+stamp.nsec*1.e-9, msg.data, time.monotonic()))

    def nominal(self, objects):
        cube = ET.parse(self.world_file).find("world/model[@name='cube']")
        objects['cube'] = collision_object(cube, shifted(self.cfg.source, SUPPORT_GAP))
        self.cfg.verify_static(objects)

    @property
    def now(self):
        return self.api.inputs.clock.stamp

    def tick(self, wall: float) -> None:
        # 每个 10 ms 源帧都参与去抖，不能把同一回包重复计入连续窗口。
        while self.samples:
            stamp, bits, received = self.samples.popleft()
            if stamp <= self.last:
                continue
            if stamp-self.last > self.cfg.max_gap:
                self.both = self.free = self.support = 0.
                if self.running:
                    self.api.revoke('CONTACT_GAP')
            self.last, self.bits, self.received = stamp, bits, received
            self.both = (self.both or stamp) if bits & 35 == 3 else 0.
            self.free = (self.free or stamp) if not bits & 3 else 0.
            self.support = (self.support or stamp) if bits & 4 else 0.
            if self.running:
                if bits & 24 or (self.stage in ('PRE_GRASP', 'APPROACH', 'RETREAT', 'VERIFY')
                                 and bits & 3):
                    self.api.revoke('UNEXPECTED_CONTACT_OR_SENSOR_FAULT')
                if self.carrying and not self.both:
                    self.api.revoke('HOLD_LOST')
        if not self.running:
            return
        if self.waiter and not self.waiter.done():
            self.waiter.set_result(None)
        if not self.fresh(wall):
            self.api.revoke('CONTACT_STALE')
        width = sum(self.api.inputs.fingers)
        if self.carrying and abs(width-self.cfg.cube_size) > .0005:
            self.api.revoke('GRIP_CHANGED')
        if self.stage in ('RETREAT', 'VERIFY') and not self.support:
            self.api.revoke('SUPPORT_LOST')
        if self.status == 'WAITING' and (not self.api.enabled or self.p.cause):
            self.finish(self.p.cause or 'DISABLED')
        if self.running:
            self.out['samples'].append([self.now, self.stage, width, self.last, self.bits,
                                        *self.api.inputs.q])

    def fresh(self, wall: float) -> bool:
        return self.last > 0 and -.05 <= self.now-self.last <= .12 and wall-self.received <= .2

    def check(self) -> None:
        if self.p.cause or not self.api.enabled or self.api.closing:
            raise ValueError(self.p.cause or 'DISABLED')
        self.lab.require()
        if self.lab.session != self.session or not self.fresh(time.monotonic()):
            raise ValueError('SESSION_OR_CLOCK_CHANGED')

    async def until(self, condition, limit=3.):
        end = time.monotonic()+limit
        while True:
            self.check()
            if condition():
                return
            if time.monotonic() > end:
                raise ValueError('EVIDENCE_TIMEOUT')
            self.waiter = Future(executor=self.api.executor)
            await self.waiter

    def command(self, req: ManageScene.Request, res: ManageScene.Response):
        op = req.operation
        try:
            if op == 'report':
                res.detail = json.dumps(dict(self.out, status=self.status, stage=self.stage))
                res.success = True
                return res
            if op == 'status':
                pass
            elif op == 'cancel:'+self.run_id and self.running:
                self.api.revoke('CANCELED')
            elif op == 'next:'+self.run_id+':'+self.stage and self.status == 'WAITING':
                self.check()
                self.status = 'ACTIVE'
                self.api.executor.create_task(self.advance)
            elif op in ('run', 'step', 'preview'):
                if self.used or self.running or self.api.task or self.p.busy:
                    raise ValueError('BUSY_OR_RESET_REQUIRED')
                self.lab.require()
                q, _, _ = self.p.snapshot()
                if max(abs(q[k]) for k in ARM) > .005 or sum(self.api.inputs.fingers) > .001:
                    raise ValueError('NOT_HOME')
                if not self.fresh(time.monotonic()) or self.bits:
                    raise ValueError('CONTACT_NOT_READY')
                if op != 'preview' and not self.api.enabled:
                    raise ValueError('DISABLED')
                self.p.busy = True
                self.p.cause = ''
                self.p.deadline = time.monotonic()+20.
                self.session = self.lab.session
                self.run_id = uuid.uuid4().hex
                self.status, self.stage = 'ACTIVE', 'CHECK'
                self.out = dict(run_id=self.run_id, session=self.session, stages=[], commands=[],
                                samples=[], start_s=self.now)
                self.manual = op == 'step'
                self.used = self.running = op != 'preview'
                self.api.executor.create_task(self.prepare)
            else:
                raise ValueError('STALE_STEP_OR_BAD_OPERATION')
            res.detail = json.dumps(dict(run_id=self.run_id, status=self.status, stage=self.stage,
                                         reason=self.out.get('reason', ''), revision=self.lab.revision,
                                         width=sum(self.api.inputs.fingers), contacts=self.bits,
                                         moving=bool(self.api.task and self.api.task.child)))
            res.success = True
        except (RuntimeError, ValueError) as exc:
            res.detail = str(exc)
        return res

    async def prepare(self):
        try:
            q, _, _ = self.p.snapshot()
            scene = await self.lab.read()
            self.p.signature(scene, q)
            job = self.lab.worker.submit(preview, self.p.xml, scene, q, self.cfg)
            self.out['preview'] = await self.lab.wait(job)
            self.p.signature(await self.lab.read(), self.p.snapshot()[0])
            if not self.running:
                self.finish('', 'PREVIEW')
                return
            self.check()
            self.payload = Payload(WorkingCopy(self.p.xml))
            self.payload.copy.apply(scene)
            self.payload.recover(index(scene.world.collision_objects)['cube'])
            self.targets = self.cfg.targets()
            self.out['stages'].append(dict(stage='CHECK', end=self.now, start=self.out['start_s']))
            self.cursor = 0
        except Exception as exc:
            self.finish(str(exc) or type(exc).__name__)
            return
        await self.advance()

    async def change(self, event):
        self.check()
        q, _, _ = self.p.snapshot()
        current = await self.lab.read()
        self.p.signature(current, q)
        self.check()
        # 本地先验证转换，再提交同一差异。写期间独占执行槽，跨进程仍要权威读回。
        lab = self.lab
        lab.writing = True
        if lab.pending:
            if not lab.pending.done():
                self.p.scene.remove_pending_request(lab.pending)
                lab.pending.cancel()
            lab.pending = None
        try:
            self.payload.copy.apply(current)
            pl = self.p.geometry.model.pose(q, LINK, FRAME)
            if event == 'release':
                # 机械臂静止开指。底板接触稳定后仅沿支撑法向消除设计落差。
                pl = shifted(pl, -self.cfg.release_gap)
            self.payload.change(event, pl)
            diff = self.payload.copy.diff
            if not (await self.p.call(lab.apply, ApplyPlanningScene.Request(scene=diff))).success:
                raise ValueError('PAYLOAD_APPLY_FAILED')
            updated = await lab.read()
            self.p.signature(updated, self.p.snapshot()[0], syncing=True)
            expected = lab.expected.copy()
            expected.pop('cube', None)
            if self.payload.phase != 'attached':
                expected['cube'] = self.payload.expected
            lab.expected = expected
            lab.verify(updated)
            lab.revision += 1
            self.p.epoch += 1
            self.out['commands'].append(dict(event=event, phase=self.payload.phase,
                                             revision=lab.revision, stamp=self.now))
        except Exception:
            lab.lost('PAYLOAD_UNKNOWN')
            raise
        finally:
            lab.writing = False

    async def execute(self, task, record):
        self.check()
        if self.api.task:
            raise ValueError('BUSY')
        task.internal = self.run_id
        self.api.task = task
        self.out['commands'].append(record)
        result = await task.done
        if task.cancel is not None:
            record['cancel_ack'] = None
            if task.cancel.done() and not task.cancel.exception():
                record['cancel_ack'] = any(g.goal_id == task.child.goal_id
                                           for g in task.cancel.result().goals_canceling)
        record.update(dispatched=bool(task.sent_at), stop_wall=task.stop_at,
                      terminal=task.terminal, stopped_wall=time.monotonic())
        record.update(code=result.code, stop_confirmed=result.stop_confirmed, end=self.now,
                      result=json.loads(result.message) if isinstance(task, PlanTask) else result.message)
        if not result.success or not result.stop_confirmed:
            raise ValueError(result.code)
        self.check()

    async def width(self, target):
        q, _, _ = self.p.snapshot()
        scene = await self.lab.read()
        self.p.signature(scene, q)
        self.p.copy.apply(scene)
        sweep(self.p.copy, q, target)
        steps = []
        await self.execute(CheckedWidth(self.api, target, steps),
                           dict(stage=self.stage, width=target, steps=steps, start=self.now))

    async def arm(self, name):
        self.check()
        p = self.p
        q, base, _ = p.snapshot()
        scene = await self.lab.read()
        p.signature(scene, q)
        j = self.api.inputs.obs.joints
        v = [j.velocity[j.name.index(k)] for k in ARM]
        epoch, revision = p.epoch, self.lab.revision
        job = self.lab.worker.submit(segment, p.xml, scene, q, name, self.targets,
                                     self.cfg.yaw, v, self.cfg.transfer_speed)
        path, goal, detail = await self.lab.wait(job)
        detail.update(session=self.session, revision=revision, epoch=epoch,
                      width_m=sum(self.api.inputs.fingers))
        plan = Preview(uuid.uuid4().hex, time.monotonic()+p.ttl, q, base, goal, path,
                       scene, deepcopy(path.message), detail)
        p.verify(plan)
        await self.before_arm(name, plan)
        self.check()
        p.verify(plan)
        p.display.publish(DisplayTrajectory(model_id='embodied_bot', trajectory_start=robot_state(q),
                          trajectory=[RobotTrajectory(joint_trajectory=path.message)]))
        await self.execute(self.arm_task(plan), dict(stage=self.stage, start=self.now,
                           id=plan.uid, **detail))

    def arm_task(self, plan):
        return PlanTask(self.api, plan)

    async def before_arm(self, name, plan):
        """视觉模式在预抓和接近前重新观测。已知坐标模式不读取视觉。"""

    def sustained(self, since: float) -> bool:
        return since > 0 and self.last-since >= self.cfg.contact_window

    def released(self) -> bool:
        return (self.sustained(self.free) and self.sustained(self.support)
                and abs(sum(self.api.inputs.fingers)-self.cfg.open) < .001)

    async def perform(self) -> None:
        cfg = self.cfg
        if self.stage == 'PRE_GRASP':
            await self.width(cfg.open)
            await self.arm('pre')
        elif self.stage == 'APPROACH':
            await self.arm('pick')
        elif self.stage == 'CLOSE':
            await self.change('allow')
            await self.width(cfg.close)
            signal = evidence(self.bits, sum(self.api.inputs.fingers), cfg)
            if signal != 'BOTH' or not self.sustained(self.both):
                if signal == 'EMPTY' and self.sustained(self.free):
                    await self.change('cancel')
                raise ValueError(signal if signal != 'BOTH' else 'CONTACT_UNSTABLE')
            at_close = tcp(self.p.geometry.model, self.p.snapshot()[0])
            self.at_close = at_close
            self.targets = cfg.targets(np.linalg.inv(at_close) @ cfg.source)
            self.carrying = True
            await self.change('attach')
        elif self.stage == 'TEST_LIFT':
            await self.arm('lift')
            rise = tcp(self.p.geometry.model, self.p.snapshot()[0])[2, 3]-self.at_close[2, 3]
            if abs(rise-cfg.lift) > .001:
                raise ValueError('LIFT_DISTANCE')
            self.out['lift_tcp_m'] = rise
            start = self.now
            await self.until(lambda: self.now-start >= cfg.hold and self.sustained(self.both), 5.)
        elif self.stage == 'TRANSFER':
            await self.arm('up')
            await self.arm('across')
        elif self.stage == 'LOWER':
            await self.arm('place')
        elif self.stage == 'RELEASE':
            self.carrying = False
            await self.width(cfg.open)
            try:
                await self.until(self.released)
            except ValueError as exc:
                if str(exc) == 'EVIDENCE_TIMEOUT':
                    raise ValueError('RELEASE_UNCONFIRMED') from exc
                raise
            await self.change('release')
        elif self.stage == 'RETREAT':
            await self.arm('away')
            await self.arm('home')
        elif self.stage == 'VERIFY':
            start = self.now
            await self.until(lambda: self.now-start >= 2.3 and self.sustained(self.free), 6.)
            self.p.signature(await self.lab.read(), self.p.snapshot()[0])

    async def advance(self):
        try:
            while self.cursor < len(STAGES):
                self.check()
                self.stage = STAGES[self.cursor]
                record = dict(stage=self.stage, start=self.now, revision=self.lab.revision)
                self.out['stages'].append(record)
                self.p.deadline = time.monotonic()+40.
                self.api.get_logger().info(f'pick {self.run_id} {self.stage}')
                await self.perform()
                record.update(end=self.now, ok=True)
                self.cursor += 1
                if self.manual and self.cursor < len(STAGES):
                    self.status = 'WAITING'
                    self.p.deadline = time.monotonic()+60.
                    return
            self.finish('', 'RELEASED_PENDING_EVALUATION')
        except Exception as exc:
            self.finish(str(exc) or type(exc).__name__)

    def finish(self, reason, status='FAILED'):
        self.running = self.p.busy = False
        self.status = status
        if reason and self.out.get('stages') and 'end' not in self.out['stages'][-1]:
            self.out['stages'][-1].update(ok=False, end=self.now)
        possible = self.carrying or (self.stage in ('CLOSE', 'RELEASE') and reason != 'EMPTY')
        self.out.update(reason=reason, scene_trusted=not reason and bool(self.lab.expected),
                        status=status, stage=self.stage, end_s=self.now,
                        revision=self.lab.revision, stopped=self.api.task is None,
                        possible_load=possible,
                        phase=self.payload.phase if self.payload else 'none')
        if self.used:
            self.api.revoke(reason or 'FINISHED')
        self.api.get_logger().info(f'pick {self.run_id} {self.stage} {status} {reason}')
