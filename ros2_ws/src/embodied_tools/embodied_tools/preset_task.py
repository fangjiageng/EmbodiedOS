"""一个执行槽至多拥有一个在途下游 Goal。由单线程执行器的单调定时器驱动。"""
import math
import time

from action_msgs.msg import GoalStatus as S
from control_msgs.action import ParallelGripperCommand
from embodied_control.demo import finger_steps
from embodied_control.manager import FINGERS
from embodied_interfaces.action import SetGripperWidth as Width
from embodied_interfaces.action import MoveToPreset as Move
from embodied_interfaces.msg import RobotState
from rclpy.task import Future

from .preset import GOAL, PRESETS, plan
from .system_health_monitor import seconds


class PresetTask:
    # 内部阶段复用同一执行器的下游生命周期，由任务收集结果，无额外上游 Action。
    internal = False

    def __init__(self, api, name: str):
        self.api = api
        self.client = api.arm
        self.window = api.inputs.arm
        self.name = name
        self.stage = 'PREPARING'
        self.parent = self.child = None
        self.done = Future(executor=api.executor)
        self.sent = self.result = self.cancel = None
        self.terminal = False
        self.cancel_logged = False
        self.error_unit = 'rad'
        self.cause = ''
        self.accepted_at = time.monotonic()
        self.started = self.sent_at = self.stop_at = self.last_feedback = 0.
        self.began = self.duration = 0.
        self.last_stage = ''
        self.max_error = math.nan
        self.after = 0.
        self.child_samples = 0
        self.progress = 0.

    def log(self, text: str) -> None:
        uid = (self.internal if self.internal else
               bytes(self.parent.goal_id.uuid).hex() if self.parent else 'reserved')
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
        self.window.clear()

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
        reason = reason or self.start_error()
        if reason:
            self.interrupt(reason)
            return
        try:
            goal, self.duration = self.make_goal(state)
        except ValueError as exc:
            self.log(str(exc))
            self.interrupt('INVALID_TRAJECTORY')
            return
        if not self.sent_at:
            self.began = seconds(state.header.stamp)
            self.started = wall
        self.sent_at = wall
        self.sent = self.client.send_goal_async(goal, feedback_callback=self.child_feedback)

    def start_error(self) -> str:
        return self.api.inputs.start_error(self.api.sim.lab)

    def make_goal(self, state):
        return plan(self.api.inputs.q, self.name, self.api.sim.lab)

    def child_error(self, reply) -> str:
        if reply.status != S.STATUS_SUCCEEDED:
            preempted = (reply.status == S.STATUS_CANCELED
                         or 'preempt' in reply.result.error_string.lower())
            return 'CHILD_PREEMPTED' if preempted else 'CHILD_ABORTED'
        return 'CHILD_ERROR' if reply.result.error_code else ''

    def completed(self) -> None:
        self.stage = 'VERIFYING'

    def poll_child(self, wall: float) -> None:
        if self.sent is None or (self.terminal and self.cancel is None):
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
            self.log('下游取消请求 ' + bytes(self.child.goal_id.uuid).hex())
            self.cancel = self.child.cancel_goal_async()
        if self.cancel is not None and not self.cancel_logged and self.cancel.done():
            if not self.cancel.exception():
                ack = any(g.goal_id == self.child.goal_id
                          for g in self.cancel.result().goals_canceling)
                self.log(f'下游取消应答 accepted={ack} wall_s={wall - self.stop_at:.4f}')
            else:
                self.log(f'下游取消异常 {self.cancel.exception()}')
            self.cancel_logged = True
        if self.terminal or not self.result.done():
            return
        if self.result.exception():
            self.interrupt('RESULT_ERROR')
            return
        reply = self.result.result()
        # 本轮 tick 可能刚刚撤销许可，入口处的 wall 早于 stop_at。按实际读取终态的时刻计时。
        elapsed = time.monotonic() - (self.stop_at or self.sent_at)
        self.log(f'下游终态 status={reply.status} wall_s={elapsed:.4f}')
        if reply.status not in (S.STATUS_SUCCEEDED, S.STATUS_CANCELED, S.STATUS_ABORTED):
            self.interrupt('UNKNOWN_CHILD_STATE')
            return
        self.mark_terminal()
        if self.cause:
            return
        error = self.child_error(reply)
        if error:
            self.interrupt(error)
        else:
            self.completed()

    def feedback(self, wall: float, state: RobotState, success: bool = False) -> None:
        if (not success and self.stage == self.last_stage and wall - self.last_feedback < 0.1):
            return
        # 计划时间比例仅供显示。完成前最多 99%，误差缺失用 NaN 和有效位表达。
        if self.duration and not self.cause:
            estimate = (seconds(state.header.stamp) - self.began) / self.duration
            self.progress = max(0., min(0.99, estimate))
        if not self.internal:
            self.publish_feedback(success)
        self.last_stage, self.last_feedback = self.stage, wall

    def publish_feedback(self, success: bool) -> None:
        self.parent.publish_feedback(Move.Feedback(
            current_stage=self.stage, progress=1. if success else self.progress,
            max_joint_error_rad=self.max_error, error_valid=math.isfinite(self.max_error)))

    def answer(self, code, info, stopped):
        return Move.Result(success=code == 'OK', code=code, message=info, stop_confirmed=stopped)

    def finish(self, code: str, stopped: bool) -> None:
        if self.done.done():
            return
        success = code == 'OK'
        if self.internal:
            pass
        elif self.parent.is_cancel_requested:
            self.parent.canceled()
        elif success:
            self.parent.succeed()
        else:
            self.parent.abort()
        elapsed = self.window
        info = (f'{self.cause or code} max_error_{self.error_unit}={self.max_error:.6f} '
                f'stable_s={elapsed.last - elapsed.start:.3f} child_samples={self.child_samples}')
        self.log(f'结束 {code} {info} stop_confirmed={stopped}')
        self.done.set_result(self.answer(code, info, stopped))

    def within_goal(self, state: RobotState) -> bool:
        errors = [abs(q - target) for q, target in zip(self.api.inputs.q, PRESETS[self.name])]
        self.max_error = max(errors) if state.joints_valid and errors else math.nan
        return state.joints_valid and len(errors) == len(GOAL) and all(
            e <= limit for e, limit in zip(errors, GOAL))

    def step(self, wall: float, state: RobotState, fault: str) -> bool:
        """返回 True 才能释放槽位。已给上游返回超时时仍可保留清理职责。"""
        if self.parent is None and not self.internal:
            return False
        if fault or not self.api.enabled:
            self.interrupt(fault or 'DISABLED')
        if self.sent_at and wall - self.started >= self.api.execution_timeout:
            self.interrupt('EXECUTION_TIMEOUT')
        if not self.cause and self.sent is None and self.last_stage:
            if self.client.server_is_ready():
                self.dispatch(wall)
            elif wall - self.accepted_at >= self.api.discovery_timeout:
                self.interrupt('CONTROLLER_UNAVAILABLE')
        self.poll_child(wall)
        within = self.within_goal(state)
        if self.stage == 'VERIFYING' and not within:
            self.window.clear()
        stopped = (self.terminal and state.joints_valid and self.window.ready
                   and self.window.start > self.after)
        if self.terminal and self.window.start and self.window.start <= self.after:
            self.window.clear()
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


class WidthTask(PresetTask):
    """复用上游生命周期，分步发送标准单指目标。每次接单和下一步之间重新验权。"""

    def __init__(self, api, width: float):
        super().__init__(api, 'gripper')
        self.width = width
        self.actual = math.nan
        self.client = api.gripper
        self.error_unit = 'm'
        self.window = api.inputs.grip
        self.steps = None

    def make_goal(self, state):
        if self.steps is None:
            self.steps = finger_steps(self.api.inputs.fingers[0], self.width)
        goal = ParallelGripperCommand.Goal()
        goal.command.header.stamp = state.header.stamp
        goal.command.name = [FINGERS[0]]
        goal.command.position = [self.steps.pop(0)]
        return goal, 0.

    def child_error(self, reply) -> str:
        if reply.result.stalled:
            return 'STALLED'
        if reply.status != S.STATUS_SUCCEEDED:
            return 'CHILD_ABORTED'
        return '' if reply.result.reached_goal else 'NOT_REACHED'

    def completed(self) -> None:
        if not self.steps:
            super().completed()
            return
        # 只在上一个 UUID 确认成功后交还下游句柄。上层执行权仍归同一请求。
        self.sent = self.child = self.result = None
        self.terminal = False

    def within_goal(self, state: RobotState) -> bool:
        obs = self.api.inputs
        self.actual = sum(obs.fingers) if state.joints_valid and obs.valid_fingers() else math.nan
        self.max_error = abs(self.width - self.actual)
        return self.max_error <= .001

    def publish_feedback(self, success: bool) -> None:
        self.parent.publish_feedback(Width.Feedback(
            current_stage=self.stage, actual_width_m=self.actual))

    def answer(self, code, info, stopped):
        return Width.Result(success=code == 'OK', code=code, message=info,
                            stop_confirmed=stopped, actual_width_m=self.actual)
