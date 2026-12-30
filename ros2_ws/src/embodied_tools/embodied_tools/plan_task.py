"""复用预设任务的目标句柄和停止窗口。接收的唯一外部输入是服务端计划编号。"""
import json
import math
import time

from control_msgs.action import FollowJointTrajectory
from embodied_control.manager import ARM
from embodied_interfaces.action import ExecutePlan
import numpy as np
from rclpy.time import Time

from .arm_state import tf_pose
from .kinematics import BASE, TCP
from .planned_path import DRIFT_M, GRIP_M, error_pair, pose_list
from .planning import base_pose, request_scene
from .preset import GOAL
from .preset_task import PresetTask
from .system_health_monitor import seconds


class PlanTask(PresetTask):
    def __init__(self, api, plan):
        super().__init__(api, 'plan/' + plan.uid)
        self.plan = plan
        self.planner = api.planner
        self.pending = self.review = None
        self.report = {'plan_id': plan.uid}

    def dispatch(self, wall: float) -> None:
        # 已在 reserve 中占槽。最后再向 move_group 取一次场景，等待期间仍能随时撤销。
        client = self.planner.scene
        if wall - self.accepted_at >= self.api.discovery_timeout or not client.service_is_ready():
            self.interrupt('SCENE_UNAVAILABLE')
        elif self.planner.lab and 'check' not in self.report:
            # 先按已绑定的快照加密复算。完成之后才发起最后一次权威查询。
            try:
                if not self.review:
                    from .scene_path import STEP_S
                    q, _, _ = self.planner.snapshot()
                    self.review = self.planner.review(self.plan.scene, self.plan.path, q, STEP_S/2)
                elif self.review.done():
                    hit = self.planner.checked(self.review.result(), self.plan.path)
                    self.report.update(revision=self.planner.lab.revision, check=hit)
            except (RuntimeError, ValueError) as exc:
                self.interrupt(str(exc))
        elif self.pending is None:
            self.pending = client.call_async(request_scene())
        elif self.pending.done():
            super().dispatch(wall)

    def interrupt(self, reason: str) -> None:
        if self.pending and not self.pending.done():
            self.planner.scene.remove_pending_request(self.pending)
            self.pending.cancel()
        super().interrupt(reason)

    def start_error(self) -> str:
        try:
            self.planner.verify(self.plan)
            if self.pending.exception():
                return 'SCENE_UNAVAILABLE'
            scene = self.planner.signature(self.pending.result().scene, self.plan.start)
            if not self.planner.lab and scene != self.plan.scene:
                return 'SCENE_CHANGED'
            self.planner.geometry.validate(self.plan.path.message)
        except ValueError as exc:
            return str(exc)
        return ''

    def make_goal(self, state):
        # 不改写时间戳、点或导数。verify 已对比预览时独立保存的消息副本。
        self.report.update(identical=True, start_s=seconds(state.header.stamp))
        self.log('预览与下发轨迹逐字段一致')
        return FollowJointTrajectory.Goal(trajectory=self.plan.path.message), self.plan.path.duration

    def step(self, wall, state, fault) -> bool:
        if not self.cause and not fault:
            if self.planner.epoch != self.plan.summary['epoch']:
                fault = 'CONFIG_CHANGED'
            elif (not self.api.inputs.valid_fingers() or
                  abs(sum(self.api.inputs.fingers)-self.plan.summary['width_m']) > 2*GRIP_M):
                fault = 'GRIP_CHANGED'
            elif np.linalg.norm(base_pose(state)-self.plan.base) > DRIFT_M:
                fault = 'BASE_DISPLACED'
        return super().step(wall, state, fault)

    def within_goal(self, state) -> bool:
        if not state.joints_valid:
            self.max_error = math.nan
            return False
        end = self.plan.path.message.points[-1].positions
        q = self.api.inputs.q
        errors = [abs(x-y) for x, y in zip(q, end, strict=True)]
        self.max_error = max(errors)
        if not all(e <= limit for e, limit in zip(errors, GOAL)):
            return False
        if not self.window.ready or self.stage != 'VERIFYING':
            return True
        # 同一源戳下同时验证 FK、TF 与原始目标。终态后才开始的稳定窗口由父类管理。
        when = Time.from_msg(state.joints.header.stamp)
        if not self.planner.tf.can_transform(BASE, TCP, when):
            return False
        tf = tf_pose(self.planner.tf.lookup_transform(BASE, TCP, when).transform)
        actual = self.planner.geometry.model.pose(dict(zip(ARM, q)))
        tcp_err = error_pair(self.plan.goal, actual)
        tf_err = error_pair(actual, tf)
        self.report.update(stamp_s=seconds(state.joints.header.stamp), q_error_rad=self.max_error,
                           actual=pose_list(actual), goal=pose_list(self.plan.goal),
                           tcp_error=tcp_err, tf_error=tf_err)
        if any(mm > 5. or deg > 1. for mm, deg in (tcp_err, tf_err)):
            self.interrupt('TCP_MISMATCH')
            return False
        return True

    def publish_feedback(self, success: bool) -> None:
        self.parent.publish_feedback(ExecutePlan.Feedback(
            current_stage=self.stage, progress=1. if success else self.progress,
            max_joint_error_rad=self.max_error, error_valid=math.isfinite(self.max_error)))

    def answer(self, code: str, info: str, stopped: bool) -> ExecutePlan.Result:
        # 取消时父类先锁存首因，不进入成功校验。这里仍从同一个 Future 提取原始下游结果。
        if self.result and self.result.done() and not self.result.exception():
            reply = self.result.result()
            self.report.update(controller_status=reply.status, controller_code=reply.result.error_code,
                               controller_message=reply.result.error_string,
                               controller_id=bytes(self.child.goal_id.uuid).hex())
        if self.cause:
            self.report.update(first_cause=self.cause, stop_wall_s=time.monotonic()-self.stop_at)
        return ExecutePlan.Result(success=code == 'OK', code=code,
                                  message=json.dumps(dict(self.report, detail=info)),
                                  stop_confirmed=stopped)
