"""一次只执行显式选择的仿真演示。所有步骤都等反馈，超时停止。"""

import math
import signal

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
import rclpy
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from .client import Motion, delta
from .isolation import isolate
from .manager import ARM, FINGERS, wait

# 与 URDF 的 arm_joint_1 ... 6 按名称对应，角度 rad、速度 rad/s。
LIMIT = (math.pi, math.pi/2, 2.2, math.pi, math.pi/2, math.pi)
SPEED = (1.5, 1.2, 1.2, 1.5, 1.5, 2.0)
STOWED = (0., -0.55, 0.82, 0., -0.58, 0.)
# 腕部保持水平开合，避免重力沿从动轴把闭合手指持续压在行程下限。
READY = (0.45, 0.32, -0.55, 0., 0.44, 0.)
BASE = ((0.15, 0.), (-0.15, 0.), (0., 0.4), (0., -0.4), (0.12, 0.3))


# 平行对称两指，倍率为 1、零位无间隙。单位 m，单次位置步进沿用原演示。
MAX_WIDTH = .08
FINGER_STEP = .002


def finger_target(width: float) -> float:
    if not 0. <= width <= MAX_WIDTH:
        raise ValueError('开口应在 0 至 80 mm')
    return width / 2


def finger_steps(start: float, width: float) -> list[float]:
    travel = finger_target(width) - start
    count = max(1, math.ceil(abs(travel) / FINGER_STEP))
    return [start + travel * i / count for i in range(1, count + 1)]


def validate(names, points):
    """仅接受本演示的静止端点五次插值，峰值速度为平均速度的 1.875 倍。"""
    if tuple(names) != ARM or len(points) < 2:
        raise ValueError('六轴名称、顺序或点数错误')
    previous = None
    for t, q in points:
        if len(q) != len(ARM) or not math.isfinite(t) or t <= 0:
            raise ValueError('时间或数组长度错误')
        if any(not math.isfinite(x) or abs(x) > limit for x, limit in zip(q, LIMIT)):
            raise ValueError('角度越界或非有限')
        if previous:
            dt = t - previous[0]
            if dt <= 0 or any(1.875*abs(x-y) > dt*speed
                              for x, y, speed in zip(q, previous[1], SPEED)):
                raise ValueError('时间非递增或轨迹峰值超速')
        previous = (t, q)


def trajectory(current, targets):
    points = [(0.1, current)]
    for target in targets:
        t, q = points[-1]
        # 放慢到额定速度的约 75%，同时给小幅动作保留可见的平滑起步时间。
        duration = max(0.8, *(2.5*abs(x-y)/s for x, y, s in zip(target, q, SPEED)))
        points.append((t + duration, target))
    validate(ARM, points)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(ARM)
    for t, q in points:
        goal.trajectory.points.append(JointTrajectoryPoint(
            positions=list(q), velocities=[0.]*6, accelerations=[0.]*6,
            time_from_start=Duration(seconds=t).to_msg()))
    return goal, points[-1][0]


class Demo(Motion):
    def __init__(self):
        super().__init__()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.steps = []
        self.feedback_count = 0

    def close(self) -> None:
        self.listener.unregister()
        super().close()

    def angles(self) -> tuple[float, ...]:
        return tuple(self.q[k] for k in ARM)

    def tool(self) -> tuple[float, float, float]:
        self.until(lambda: self.tf.can_transform('base_link', 'tool0', Time()), 'tool0 TF')
        p = self.tf.lookup_transform('base_link', 'tool0', Time()).transform.translation
        return (p.x, p.y, p.z)

    def feedback_action(self, _):
        self.feedback_count += 1

    def begin(self, client, goal):
        self.check()
        if not client.server_is_ready():
            raise RuntimeError('Action 未就绪')
        self.feedback_count = 0
        future = client.send_goal_async(goal, feedback_callback=self.feedback_action)
        # 等响应拿到句柄后再处理退出请求，否则刚被接受的目标可能无法取消。
        wait(self, future.done, 'Goal 响应', 6)
        self.goal = future.result()
        if not self.goal.accepted:
            self.goal = None
            raise RuntimeError('控制器拒绝 Goal')
        self.result = self.goal.get_result_async()
        self.check()

    def finish(self, timeout):
        self.until(self.result.done, 'Action 结果', timeout)
        response = self.result.result()
        self.goal = None
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Action status={response.status} result={response.result}')
        return response.result

    def cancel(self) -> None:
        if self.goal is None:
            return
        ack = self.goal.cancel_goal_async()
        wait(self, ack.done, '取消确认', 2)
        wait(self, self.result.done, '取消结果', 3)
        self.goal = None
        if not ack.result().goals_canceling or self.result.result().status != GoalStatus.STATUS_CANCELED:
            raise RuntimeError(f'取消未确认 status={self.result.result().status}')

    def move(self, *targets) -> float:
        goal, duration = trajectory(self.angles(), targets)
        self.begin(self.arm, goal)
        result = self.finish(duration*4 + 5)
        self.duration(0.2)
        error = math.dist(targets[-1], self.angles())
        if result.error_code or not self.feedback_count or error > 0.05:
            raise RuntimeError(f'轨迹失败 {result.error_string} 误差={error}')
        self.get_logger().info(f'arm accepted success code={result.error_code} '
                               f'feedback={self.feedback_count} target={targets[-1]} '
                               f'q={self.angles()} error={error:.6f} tool0={self.tool()}')
        return error

    def fingers(self, width: float) -> float:
        """净开口以 m 表示。小步给定限制位置伺服瞬时速度，并检查物理从动指。"""
        for position in finger_steps(self.q[FINGERS[0]], width):
            goal = ParallelGripperCommand.Goal()
            goal.command.header.stamp = self.get_clock().now().to_msg()
            goal.command.name = [FINGERS[0]]
            goal.command.position = [position]
            self.begin(self.grip, goal)
            result = self.finish(4)
            if result.stalled or not result.reached_goal:
                raise RuntimeError(f'夹爪未到位 stalled={result.stalled}')
        at = self.now()
        self.until(lambda: self.opening and self.opening[0] >= at + 0.15, '手指 Link 位姿')
        left, right = (self.q[key] for key in FINGERS)
        _, measured, dl, dr = self.opening
        if (abs(measured-width) > 0.003 or abs(dl-dr) > 0.0015 or
                abs(left-dl) > 0.001 or abs(right-dr) > 0.001 or
                min(left, right) < -1e-5 or max(left, right) > 0.04001 or measured < -0.0001):
            raise RuntimeError(f'两指未对称到位 {left}, {right}, gap={measured}')
        self.get_logger().info(f'gripper success target={width:.4f} left={left:.6f} '
                               f'right={right:.6f} link=({dl:.6f},{dr:.6f}) gap={measured:.6f} m')
        return measured

    def step(self, name, fn, *args):
        self.get_logger().info(f'开始 {name}')
        fn(*args)
        self.steps.append(name)
        self.get_logger().info(f'完成 {name}')

    def run(self, scenario: str) -> None:
        self.steps.clear()
        self.stop()
        if scenario == 'base':
            for v, w in BASE:
                start, _ = self.drive(v, w, 3.)
                truth = delta([p for p in self.world if p[0] >= start])
                odom = delta([p for p in self.odom if p[0] >= start])
                self.get_logger().info(f'v={v} w={w} world={truth} odom={odom}')
        elif scenario == 'arm':
            self.move(STOWED)
            self.move(READY, STOWED)
        elif scenario == 'gripper':
            for width in (0.06, 0.03, 0., 0.06):
                self.fingers(width)
        elif scenario == 'combined':
            self.step('收纳', self.move, STOWED)
            self.step('短距离移动并确认停车', self.drive, 0.12, 0., 1.6)
            self.step('准备', self.move, READY)
            self.step('打开', self.fingers, 0.06)
            self.step('闭合', self.fingers, 0.)
            self.step('收回', self.move, STOWED)
        else:
            raise ValueError('请选择 base、arm、gripper 或 combined')
        self.stop()


def main() -> None:
    isolate()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = Demo()
    try:
        scenario = node.declare_parameter('scenario', '').value
        if scenario not in ('base', 'arm', 'gripper', 'combined'):
            raise ValueError('必须通过 scenario 显式选择演示')
        node.connect()
        node.handle_exit_signals()
        node.run(scenario)
    except (Exception, KeyboardInterrupt) as exc:
        node.get_logger().error(f'演示中止 {str(exc) or type(exc).__name__}，已完成 {node.steps}')
        if node.pub is not None:
            node.send()
            node.cancel()
            node.stop()
        raise SystemExit(1) from exc
    finally:
        node.close()
        rclpy.try_shutdown()
