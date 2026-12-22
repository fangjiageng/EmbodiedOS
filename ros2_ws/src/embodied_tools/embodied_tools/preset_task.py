"""一个上游请求只拥有一个下游 Goal。由单线程执行器的单调定时器驱动。"""
import math
import time

from action_msgs.msg import GoalStatus as S
from embodied_interfaces.action import MoveToPreset as Move
from embodied_interfaces.msg import RobotState
from rclpy.task import Future

from .preset import GOAL, PRESETS, plan
from .system_health_monitor import seconds


class PresetTask:
    def __init__(self, api, name: str):
        self.api = api
        self.name = name
        self.stage = 'PREPARING'
        self.parent = self.child = None
        self.done = Future(executor=api.executor)
        self.sent = self.result = self.cancel = None
        self.terminal = False
        self.cancel_logged = False
        self.cause = ''
        self.accepted_at = time.monotonic()
        self.sent_at = self.stop_at = self.last_feedback = 0.
        self.began = self.duration = 0.
        self.last_stage = ''
        self.max_error = math.nan
        self.after = 0.
        self.child_samples = 0
        self.progress = 0.

    def log(self, text: str) -> None:
        uid = bytes(self.parent.goal_id.uuid).hex() if self.parent else 'reserved'
        self.api.get_logger().info(f'{uid} {self.name} {text}')

    def interrupt(self, reason: str) -> None:
        # 首个原因锁存。只要进入清理阶段，任何迟到事件都不能再走成功分支。
        if not self.cause:
            self.cause = reason
            self.stop_at = time.monotonic()
            self.stage = 'STOPPING'
            self.api.enabled = False
            self.log(f'停止 {reason}')
            if self.sent is None:
                self.mark_terminal()

    def mark_terminal(self) -> None:
        # 尚未发送、明确拒绝或获得终态才知道旧目标不能继续执行。
        self.terminal = True
        self.after = self.api.inputs.clock.stamp
        self.api.inputs.arm.clear()

    def child_feedback(self, msg) -> None:
        if (self.api.task is self and self.child is not None
                and msg.goal_id == self.child.goal_id and not self.terminal):
            # 统计控制器反馈；到位判据始终使用独立的关节观测。
            self.child_samples += 1

    def dispatch(self, wall: float) -> None:
        # 从接单到实际发令可能已经过多个回调，出口必须再次检查槽位及所有输入。
        if self.api.task is not self or not self.api.enabled or self.cause:
            self.interrupt('DISABLED')
            return
        state, reason = self.api.conditions(wall)
        reason = reason or self.api.inputs.start_error()
        if reason:
            self.interrupt(reason)
            return
        try:
            goal, self.duration = plan(self.api.inputs.q, self.name)
        except ValueError as exc:
            self.log(str(exc))
            self.interrupt('INVALID_TRAJECTORY')
            return
        self.began = seconds(state.header.stamp)
        self.sent_at = wall
        self.sent = self.api.arm.send_goal_async(goal, feedback_callback=self.child_feedback)

    def poll_child(self, wall: float) -> None:
        if self.sent is None or self.terminal:
            return
        if self.child is None:
            if wall - self.sent_at >= self.api.accept_timeout:
                self.interrupt('ACCEPT_TIMEOUT')
            if not self.sent.done():
                return
            if self.sent.exception():
                self.interrupt('SEND_ERROR')
                return
            self.child = self.sent.result()
            if not self.child.accepted:
                self.mark_terminal()
                self.interrupt('CHILD_REJECTED')
                return
            self.log('下游接单 ' + bytes(self.child.goal_id.uuid).hex())
            self.result = self.child.get_result_async()
            if not self.cause:
                self.stage = 'MOVING'
        if self.cause and self.cancel is None and not self.result.done():
            # 即使上游停止确认已超时，迟到的接单也只取消绑定的这个 UUID。
            self.cancel = self.child.cancel_goal_async()
        if self.cancel is not None and not self.cancel_logged and self.cancel.done():
            if not self.cancel.exception():
                ack = any(g.goal_id == self.child.goal_id
                          for g in self.cancel.result().goals_canceling)
                self.log(f'下游取消应答 accepted={ack} wall_s={wall - self.stop_at:.4f}')
            else:
                self.log(f'下游取消异常 {self.cancel.exception()}')
            self.cancel_logged = True
        if not self.result.done():
            return
        if self.result.exception():
            self.interrupt('RESULT_ERROR')
            return
        reply = self.result.result()
        self.log(f'下游终态 status={reply.status} error={reply.result.error_code}')
        if reply.status not in (S.STATUS_SUCCEEDED, S.STATUS_CANCELED, S.STATUS_ABORTED):
            self.interrupt('UNKNOWN_CHILD_STATE')
            return
        self.mark_terminal()
        if self.cause:
            return
        if reply.status != S.STATUS_SUCCEEDED:
            preempted = (reply.status == S.STATUS_CANCELED
                         or 'preempt' in reply.result.error_string.lower())
            self.interrupt('CHILD_PREEMPTED' if preempted else 'CHILD_ABORTED')
        elif reply.result.error_code != 0:
            self.interrupt('CHILD_ERROR')
        else:
            self.stage = 'VERIFYING'

    def feedback(self, wall: float, state: RobotState, success: bool = False) -> None:
        if (not success and self.stage == self.last_stage and wall - self.last_feedback < 0.1):
            return
        # 计划时间比例仅供显示。完成前最多 99%，误差缺失用 NaN 和有效位表达。
        if self.duration and not self.cause:
            estimate = (seconds(state.header.stamp) - self.began) / self.duration
            self.progress = max(0., min(0.99, estimate))
        self.parent.publish_feedback(Move.Feedback(
            current_stage=self.stage, progress=1. if success else self.progress,
            max_joint_error_rad=self.max_error, error_valid=math.isfinite(self.max_error)))
        self.last_stage, self.last_feedback = self.stage, wall

    def finish(self, code: str, stopped: bool) -> None:
        if self.done.done():
            return
        success = code == 'OK'
        if self.parent.is_cancel_requested:
            self.parent.canceled()
        elif success:
            self.parent.succeed()
        else:
            self.parent.abort()
        elapsed = self.api.inputs.arm
        info = (f'{self.cause or code} max_error_rad={self.max_error:.6f} '
                f'stable_s={elapsed.last - elapsed.start:.3f} child_samples={self.child_samples}')
        self.log(f'结束 {code} {info} stop_confirmed={stopped}')
        self.done.set_result(Move.Result(success=success, code=code, message=info,
                                         stop_confirmed=stopped))

    def step(self, wall: float, state: RobotState, fault: str) -> bool:
        """返回 True 才能释放槽位。已给上游返回超时时仍可保留清理职责。"""
        if self.parent is None:
            return False
        if fault or not self.api.enabled:
            self.interrupt(fault or 'DISABLED')
        if self.sent is not None and wall - self.sent_at >= self.api.execution_timeout:
            self.interrupt('EXECUTION_TIMEOUT')
        if not self.cause and self.sent is None and self.last_stage:
            if self.api.arm.server_is_ready():
                self.dispatch(wall)
            elif wall - self.accepted_at >= self.api.discovery_timeout:
                self.interrupt('CONTROLLER_UNAVAILABLE')
        self.poll_child(wall)
        inputs = self.api.inputs
        errors = [abs(q - target) for q, target in zip(inputs.q, PRESETS[self.name])]
        self.max_error = max(errors) if state.joints_valid and errors else math.nan
        within = state.joints_valid and len(errors) == len(GOAL) and all(
            e <= limit for e, limit in zip(errors, GOAL))
        if self.stage == 'VERIFYING' and not within:
            inputs.arm.clear()
        stopped = (self.terminal and state.joints_valid and inputs.arm.ready
                   and inputs.arm.start > self.after)
        if self.terminal and inputs.arm.start and inputs.arm.start <= self.after:
            inputs.arm.clear()
        if self.done.done():
            return stopped
        success = stopped and within and self.stage == 'VERIFYING' and not self.cause
        self.feedback(wall, state, success)
        if success:
            self.finish('OK', True)
            return True
        if self.cause:
            if stopped:
                self.finish(self.cause, True)
                return True
            if wall - self.stop_at >= self.api.stop_timeout:
                self.stage = 'STOP_UNCONFIRMED'
                self.finish(self.stage, False)
        return False
