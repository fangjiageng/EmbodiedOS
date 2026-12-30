"""预设运动的唯一应用出口。所有状态写操作由一个线程顺序完成。"""
import math
import os
import signal
import socket
import time

from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from embodied_control.isolation import isolate
from embodied_control.manager import ARM_ACTION, GRIP_ACTION
from embodied_control.demo import finger_target
from embodied_interfaces.action import ExecutePlan, MoveToPreset, SetGripperWidth
from embodied_interfaces.msg import RobotState
from embodied_interfaces.srv import GetRobotStatus
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import SetBool

from .api_inputs import Inputs, Simulation, positive
from .preset import PRESETS
from .preset_task import PresetTask, WidthTask
from .tf_common import parameter


class RobotApi(Node):
    def __init__(self):
        super().__init__('robot_api')
        self.mode = parameter(self, 'mode', 'controlled')
        if self.mode not in ('controlled', 'passive') or not self.get_parameter('use_sim_time').value:
            raise ValueError('仅支持仿真时钟和 controlled/passive 模式')
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(
            successful=not any(p.name == 'use_sim_time' for p in params),
            reason='应用接口固定使用仿真时钟'))
        self.period = 1. / positive(self, 'state_hz', 10., 25.)
        self.discovery_timeout = positive(self, 'discovery_timeout_s', 2.)
        self.accept_timeout = positive(self, 'accept_timeout_s', 2.)
        self.execution_timeout = positive(self, 'execution_timeout_s', 20., 120.)
        self.stop_timeout = positive(self, 'stop_timeout_s', 3., 15.)
        self.enabled = self.closing = False
        self.task = self.lock = None
        self.last_publish = 0.
        self.current = RobotState()
        self.last_flags = None
        self.inputs = Inputs(self, self.reset)
        self.sim = Simulation(self) if self.mode == 'controlled' else None
        self.planner = None
        if parameter(self, 'use_moveit', False):
            from .planning import Planner
            if not self.sim or not self.sim.profile:
                raise ValueError('MoveIt 仅用于受控机械臂实验')
            self.planner = Planner(self)
            self.plan_server = ActionServer(
                self, ExecutePlan, '/robot/execute_plan', self.execute,
                goal_callback=self.reserve, cancel_callback=self.cancel)
        self.pub = self.create_publisher(RobotState, '/robot/state', 5)
        self.create_service(GetRobotStatus, '/robot/get_status', self.query)
        self.create_service(SetBool, '/robot/set_enabled', self.permit)
        self.arm = ActionClient(self, FollowJointTrajectory, ARM_ACTION)
        self.gripper = ActionClient(self, ParallelGripperCommand, GRIP_ACTION)
        self.width_server = ActionServer(
            self, SetGripperWidth, '/robot/set_gripper_width', self.execute,
            goal_callback=self.reserve, cancel_callback=self.cancel)
        self.server = ActionServer(self, MoveToPreset, '/robot/move_to_preset', self.execute,
                                   goal_callback=self.reserve, cancel_callback=self.cancel)
        # 不依赖仿真是否推进。默认互斥组内没有长等待，execute 只挂起协程。
        self.timer = self.create_timer(0.025, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def reset(self) -> None:
        if self.sim:
            self.sim.reset()
        if self.planner and self.planner.lab:
            self.planner.lab.lost('CLOCK_RESET')
        self.revoke('CLOCK_RESET')
        if self.task:
            self.task.after = 0.
        self.update(force=True)

    def revoke(self, reason: str) -> None:
        if self.planner:
            self.planner.invalidate(reason)
        self.enabled = False
        if self.task:
            self.task.interrupt(reason)
        elif self.lock:
            self.lock.close()
            self.lock = None

    def conditions(self, wall: float) -> tuple[RobotState, str]:
        state, fault = self.inputs.read(wall)
        if self.closing:
            return state, 'SHUTDOWN'
        if self.sim is None:
            return state, 'READ_ONLY'
        if not fault and wall >= self.sim.valid_until:
            fault = 'SIMULATION_UNVERIFIED'
        if not fault and self.count_publishers(self.pub.topic_name) != 1:
            fault = 'STATE_PUBLISHER_CONFLICT'
        if not fault and (not self.task or self.task.sent) and not self.arm.server_is_ready():
            fault = 'CONTROLLER_UNAVAILABLE'
        if not fault and self.sim.lab:
            # 停车窗口不能排除以前开动过的底盘。桌边还要限制相对出生点的里程计漂移。
            pose = state.odometry.pose.pose
            if not (math.hypot(pose.position.x, pose.position.y) < .005
                    and abs(pose.orientation.z) < .005):
                fault = 'BASE_DISPLACED'
        if not fault and isinstance(self.task, WidthTask):
            if not self.inputs.valid_fingers():
                fault = 'FINGER_FEEDBACK_INVALID'
            elif not self.gripper.server_is_ready():
                fault = 'GRIPPER_UNAVAILABLE'
        return state, fault

    def update(self, force: bool = False, advance: bool = False) -> None:
        wall = time.monotonic()
        state, fault = self.conditions(wall)
        if self.enabled and fault:
            self.revoke(fault)
        elif fault and self.planner and (self.planner.preview or self.planner.busy):
            # 关闭许可时也允许预览，因此状态中断同样必须让旧计划失效。
            self.planner.invalidate(fault)
        if advance and self.task:
            if self.task.step(wall, state, fault):
                self.task = None
                if not self.enabled:
                    self.revoke('DISABLED')
                force = True
        task = self.task
        state.enabled = self.enabled
        state.execution_state = task.stage if task else 'IDLE'
        state.active_preset = task.name if task else ''
        if task:
            state.reason = ('STOP_UNCONFIRMED' if task.done.done()
                            else task.cause or task.stage)
        else:
            state.reason = fault or self.inputs.start_error(self.sim.lab)
            if not state.reason:
                state.reason = 'READY' if self.enabled else 'DISABLED'
                state.ready_for_preset = self.enabled and not (self.planner and self.sim.lab)
        flags = (state.reason, state.execution_state, state.enabled, state.joints_valid,
                 state.odom_valid, state.time_consistent, state.health_valid, state.health_level,
                 state.controllers_ready, state.base_stopped)
        if force or flags != self.last_flags or wall - self.last_publish >= self.period:
            state.snapshot_id = self.current.snapshot_id + 1
            self.current, self.last_flags, self.last_publish = state, flags, wall
            self.pub.publish(state)

    def tick(self) -> None:
        if self.planner:
            self.planner.tick(time.monotonic())
        if self.sim:
            self.sim.poll(time.monotonic())
        self.update(advance=True)

    def query(self, request, response):
        self.update()
        response.state = self.current
        response.has_snapshot = self.inputs.obs is not None
        response.message = self.current.reason if response.has_snapshot else 'WAITING_OBSERVATION'
        return response

    def permit(self, request, response):
        if not request.data:
            self.revoke('DISABLED')
            response.success = True
            response.message = '许可已撤销，正在确认停止' if self.task else '许可已撤销'
        else:
            self.update()
            if (self.planner and self.planner.lab and self.planner.lab.pick
                    and self.planner.lab.pick.used and not self.enabled):
                response.message = 'PICK_RESET_REQUIRED'
            elif self.planner and self.sim.lab and (not self.planner.lab or
                                                  self.planner.lab.expected is None or
                                                  self.planner.lab.writing):
                response.message = 'SCENE_INVALID'
            elif self.enabled:
                response.success, response.message = True, '已启用'
            # OMPL 的合法终点可能离开旧预设折线。此时只能启用计划，预设仍按原规则接单。
            elif self.task or (self.current.reason != 'DISABLED' and not (
                    self.planner and self.current.reason == 'UNSUPPORTED_START')):
                response.message = self.current.reason
            else:
                # 与 Task 05 客户端共用本机抽象 socket，避免演示与应用同时发令。
                lock = socket.socket(socket.AF_UNIX)
                try:
                    lock.bind(f"\0embodied_control_{int(os.environ['ROS_DOMAIN_ID'])}")
                except OSError as exc:
                    lock.close()
                    response.message = f'CONTROL_BUSY {exc}'
                else:
                    self.lock = lock
                    self.enabled = response.success = True
                    response.message = '已启用'
        self.update()
        return response

    def reserve(self, request) -> GoalResponse:
        self.update()
        reason = 'BUSY' if self.task or (self.planner and self.planner.busy) else self.current.reason
        planned = isinstance(request, ExecutePlan.Goal)
        if planned and reason == 'UNSUPPORTED_START' and self.enabled:
            reason = 'READY'
        if planned and reason == 'READY':
            plan = self.planner.preview
            if not plan or plan.uid != request.plan_id:
                uid, cause = self.planner.discarded
                reason = cause if uid and uid == request.plan_id else 'UNKNOWN_OR_EXPIRED_PLAN'
            else:
                try:
                    self.planner.verify(plan)
                except ValueError as exc:
                    self.planner.preview = None
                    reason = str(exc)
        width = isinstance(request, SetGripperWidth.Goal)
        if not planned and self.planner and self.sim.lab:
            reason = 'LAB_REQUIRES_PLAN'
        if not planned and reason == 'READY':
            if width:
                try:
                    finger_target(request.width_m)
                except ValueError:
                    reason = 'INVALID_WIDTH'
                if not self.gripper.server_is_ready() or not self.inputs.grip.ready:
                    reason = 'GRIPPER_UNAVAILABLE_OR_MOVING'
            elif (request.preset_name not in PRESETS or
                  (self.sim.lab and request.preset_name == 'ready')):
                reason = 'UNKNOWN_PRESET'
        if reason != 'READY':
            self.get_logger().warning(f'拒绝请求 {request!r} {reason}')
            return GoalResponse.REJECT
        # 在任何 await 之前预留唯一槽位。之后的回调仅操作这一对象。
        if planned:
            from .plan_task import PlanTask
            self.planner.preview = None
            self.task = PlanTask(self, plan)
        else:
            if self.planner:
                self.planner.invalidate('OTHER_MOTION')
            self.task = (WidthTask(self, request.width_m) if width else
                         PresetTask(self, request.preset_name))
        self.update(force=True)
        return GoalResponse.ACCEPT

    async def execute(self, handle) -> MoveToPreset.Result | SetGripperWidth.Result | ExecutePlan.Result:
        task = self.task
        task.parent = handle
        return await task.done

    def cancel(self, handle) -> CancelResponse:
        if not self.task or self.task.cause or self.task.done.done():
            return CancelResponse.REJECT
        if self.task.parent is not None and self.task.parent.goal_id != handle.goal_id:
            return CancelResponse.REJECT
        self.revoke('CANCELED')
        self.update()
        return CancelResponse.ACCEPT

    def close(self) -> None:
        self.closing = True
        draining = self.task is not None
        self.revoke('SHUTDOWN')
        deadline = time.monotonic() + self.stop_timeout + 0.3
        # 仅在最外层退出流程继续调度，给取消与终态应答留下有限的通信窗口。
        while self.task and rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.task:
            self.get_logger().error('退出前未确认停止，需独立核查控制器')
        elif draining:
            # 释放槽位后，execute 协程和 GetResult 应答仍在执行器的就绪队列中。
            # 此时立即销毁 ActionServer 会让已请求结果的客户端一直等待。
            deadline = min(deadline, time.monotonic() + 0.2)
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
        if self.lock:
            self.lock.close()
        if self.sim:
            self.sim.reset()
        self.timer.cancel()
        if self.planner:
            if self.planner.lab:
                self.planner.lab.close()
            self.planner.server.destroy()
            self.plan_server.destroy()
        self.width_server.destroy()
        self.gripper.destroy()
        self.arm.destroy()
        self.server.destroy()
        self.destroy_node()


def main() -> None:
    isolate()
    # 在创建任何发布者之前阻止本机同域重复启动。进程退出自动释放抽象地址。
    with socket.socket(socket.AF_UNIX) as instance:
        try:
            instance.bind(f"\0embodied_robot_api_{int(os.environ['ROS_DOMAIN_ID'])}")
        except OSError as exc:
            raise SystemExit(f'无法独占本域 robot_api，请检查已有进程 {exc}') from exc
        run()


def run() -> None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    running = True

    def stop(signum, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        node = RobotApi()
        try:
            while running and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.close()
    finally:
        rclpy.try_shutdown()
