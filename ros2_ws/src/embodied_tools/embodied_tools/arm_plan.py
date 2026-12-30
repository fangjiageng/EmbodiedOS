"""预览与执行是两个独立请求。取消仅针对本客户端拿到的目标句柄。"""
import argparse
from collections import deque
import json
import math
import shlex
import sys
import time

from embodied_control.client import STOP_WINDOW
from embodied_control.isolation import isolate
from embodied_control.manager import ARM
from embodied_interfaces.action import ExecutePlan, PlanArm
from embodied_interfaces.msg import RobotState
from embodied_interfaces.srv import ManageScene
import rclpy
from rclpy.action import ActionClient
from std_srvs.srv import SetBool

from .kinematics import BASE
from .preset import PRESETS, Window
from .system_health_monitor import seconds

ACTIONS = {PlanArm: '/robot/plan_arm', ExecutePlan: '/robot/execute_plan'}


def parse(argv=None):
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest='operation', required=True)
    joint = commands.add_parser('joint')
    group = joint.add_mutually_exclusive_group(required=True)
    group.add_argument('--preset', choices=PRESETS)
    group.add_argument('--angles', type=float, nargs=6, metavar='RAD')
    pose = commands.add_parser('pose')
    pose.add_argument('values', nargs=7, type=float, metavar='XYZ_XYZW')
    pose.add_argument('--frame', default=BASE)
    commands.add_parser('inspect')
    commands.add_parser('scene').add_argument(
        'layout', choices=['show', 'sync', 'clear', 'detour', 'blocked', 'wide'])
    if argv is None:
        commands.add_parser('session', help='在同一 ROS 节点中逐条输入命令')
    else:
        commands.add_parser('enable')
        commands.add_parser('disable')
    execute = commands.add_parser('execute')
    execute.add_argument('plan_id')
    for sub in (joint, pose, execute):
        sub.add_argument('--cancel-after', type=float, help='从 OMPL 或 MOVING 阶段起的单调秒')
    args = parser.parse_args(argv)
    delay = getattr(args, 'cancel_after', None)
    if delay is not None and not (math.isfinite(delay) and 0 <= delay <= 30):
        parser.error('取消延迟需在 0～30 s')
    return args, delay


def request(args):
    if args.operation == 'execute':
        return ExecutePlan, ExecutePlan.Goal(plan_id=args.plan_id)
    req = PlanArm.Goal(operation=args.operation)
    if args.operation == 'joint':
        req.joints.name = list(ARM)
        req.joints.position = args.angles or list(PRESETS[args.preset])
    if args.operation == 'pose':
        req.tcp.header.frame_id = args.frame
        p, o = req.tcp.pose.position, req.tcp.pose.orientation
        p.x, p.y, p.z, o.x, o.y, o.z, o.w = args.values
    return PlanArm, req


def wait_for_preview(node, samples) -> None:
    """从客户端接入之后的连续停车观测开始规划，发现过程不能算入停车窗口。"""
    samples.clear()
    window = Window(STOP_WINDOW)
    deadline = time.monotonic()+6.
    reason = 'NO_STATE'
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        if not samples:
            continue
        state = samples.pop()
        reason = state.reason
        if state.execution_state != 'IDLE':
            raise TimeoutError('BUSY ' + state.execution_state)
        good = state.base_stopped and reason in ('DISABLED', 'READY', 'UNSUPPORTED_START')
        if window.update(seconds(state.header.stamp), good):
            return
    raise TimeoutError('等待可规划状态超时 ' + reason)


def run(node, args, delay, clients, samples) -> int:
    if args.operation == 'scene':
        client = clients[ManageScene]
        if not client.wait_for_service(timeout_sec=5.):
            print('未发现实验室 /robot/scene', file=sys.stderr)
            return 1
        try:
            wait_for_preview(node, samples)
        except TimeoutError as exc:
            print(exc, file=sys.stderr)
            return 1
        future = client.call_async(ManageScene.Request(operation=args.layout))
        rclpy.spin_until_future_complete(node, future, timeout_sec=16.)
        if not future.done():
            print('同步结果未知，请检查后再同步', file=sys.stderr)
            return 1
        print(future.result().detail, flush=True)
        return 0 if future.result().success else 1
    action, goal = request(args)
    client = clients[action]
    began = None

    def feedback(msg):
        nonlocal began
        f = msg.feedback
        stage = f.stage if action == PlanArm else f.current_stage
        if began is None and stage in ('OMPL', 'MOVING'):
            began = time.monotonic()
        print(f, file=sys.stderr, flush=True)

    def wait(future, timeout=5.):
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError('应答超时，查询 /robot/get_status，勿自动重发')
        return future.result()

    try:
        if not client.wait_for_server(timeout_sec=6.):
            raise TimeoutError('未发现 ' + ACTIONS[action])
        if args.operation in ('joint', 'pose'):
            wait_for_preview(node, samples)
        handle = wait(client.send_goal_async(goal, feedback_callback=feedback))
        if not handle.accepted:
            print('REJECTED 请查看 robot_api 拒绝原因与 /robot/get_status', file=sys.stderr)
            return 2
        f = handle.get_result_async()
        deadline = time.monotonic()+32.
        canceled = False
        while not f.done():
            if time.monotonic() > deadline:
                if not canceled:
                    wait(handle.cancel_goal_async())
                raise TimeoutError('结果超时，停止未确认')
            if began and delay is not None and time.monotonic()-began >= delay:
                ack = wait(handle.cancel_goal_async())
                canceled = any(g.goal_id == handle.goal_id for g in ack.goals_canceling)
                print('cancel_accepted', canceled, file=sys.stderr)
                delay = None
            rclpy.spin_once(node, timeout_sec=.01)
        status, result = f.result().status, f.result().result
        if action == PlanArm:
            print(result.code, result.detail, file=sys.stderr)
            if result.plan_id:
                print(result.plan_id, flush=True)
        else:
            print(json.dumps(dict(status=status, code=result.code, stop_confirmed=result.stop_confirmed,
                                  **json.loads(result.message))))
        if getattr(args, 'cancel_after', None) is not None:
            return 0 if canceled and status == 5 and getattr(result, 'stop_confirmed', True) else 1
        return 0 if status == 4 and result.code == 'OK' else 1
    except TimeoutError as exc:
        print(exc, file=sys.stderr)
        return 1


def permit(node, client, enabled: bool) -> bool:
    if not client.wait_for_service(timeout_sec=5.):
        print('未发现 /robot/set_enabled', file=sys.stderr)
        return False
    pending = client.call_async(SetBool.Request(data=enabled))
    rclpy.spin_until_future_complete(node, pending, timeout_sec=5.)
    if not pending.done():
        print('许可状态未知，请在另一终端检查 /robot/state 并禁用', file=sys.stderr)
        return False
    response = pending.result()
    print(response.message, flush=True)
    return response.success


def session(node, clients, samples) -> int:
    # 同一参与者复用服务和 Action 连接，减少 WSL 下反复发现引起的反馈断档。
    # 会话不保存可执行轨迹，也不根据客户端历史判断许可，每条命令仍由 robot_api 仲裁。
    service = node.create_client(SetBool, '/robot/set_enabled')
    print('逐条输入 scene、joint、pose、inspect、enable、execute 编号、disable、quit。'
          '退出前请先禁用。', flush=True)
    while rclpy.ok():
        try:
            line = input('arm_plan> ').strip()
        except EOFError:
            break
        if line == 'quit':
            break
        if not line:
            continue
        try:
            args, delay = parse(shlex.split(line))
        except (SystemExit, ValueError):
            print('命令未提交，输入 --help 查看格式', file=sys.stderr)
            continue
        if args.operation in ('enable', 'disable'):
            permit(node, service, args.operation == 'enable')
        else:
            run(node, args, delay, clients, samples)
    return 0


def main() -> int:
    args, delay = parse()
    isolate()
    rclpy.init()
    node = rclpy.create_node('arm_plan')
    clients = {}
    samples = deque(maxlen=1)
    try:
        # 在获取起点之前一次建立本次需要的连接，规划到下发之间不再增删端点。
        if args.operation in ('session', 'joint', 'pose', 'scene'):
            node.create_subscription(RobotState, '/robot/state', lambda msg: samples.append(msg), 1)
        single = ExecutePlan if args.operation == 'execute' else PlanArm
        actions = ACTIONS if args.operation == 'session' else [single]
        for action in actions:
            clients[action] = ActionClient(node, action, ACTIONS[action])
        if args.operation in ('session', 'scene'):
            clients[ManageScene] = node.create_client(ManageScene, '/robot/scene')
        if args.operation == 'session':
            return session(node, clients, samples)
        return run(node, args, delay, clients, samples)
    finally:
        for action, client in clients.items():
            if action != ManageScene:
                client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
