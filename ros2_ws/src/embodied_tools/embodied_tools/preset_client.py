"""只提交一次命名请求。取消时使用本次接单返回的句柄，不广播取消。"""
import argparse
import math
import time

from action_msgs.msg import GoalStatus
from embodied_control.isolation import isolate
from embodied_interfaces.action import MoveToPreset, SetGripperWidth
import rclpy
from rclpy.action import ActionClient


def gripper_main() -> int:
    return main(gripper=True)


def main(gripper: bool = False) -> int:
    parser = argparse.ArgumentParser()
    if gripper:
        parser.add_argument('width_m', type=float, help='两指净开口，单位 m')
    else:
        parser.add_argument('preset')
    parser.add_argument('--cancel-after', type=float, help='收到 MOVING 后等待的单调秒')
    args = parser.parse_args()
    if args.cancel_after is not None and not (math.isfinite(args.cancel_after)
                                              and 0 <= args.cancel_after <= 120):
        parser.error('取消延迟应在 0 到 120 秒内')
    isolate()
    rclpy.init()
    if gripper:
        action, topic = SetGripperWidth, '/robot/set_gripper_width'
        goal = action.Goal(width_m=args.width_m)
    else:
        action, topic = MoveToPreset, '/robot/move_to_preset'
        goal = action.Goal(preset_name=args.preset)
    node = rclpy.create_node('gripper_client' if gripper else 'preset_client')
    client = ActionClient(node, action, topic)
    moving = None

    def feedback(msg):
        nonlocal moving
        f = msg.feedback
        if moving is None and f.current_stage == 'MOVING':
            moving = time.monotonic()
        if gripper:
            print(f'{f.current_stage} width_m={f.actual_width_m:.6f}', flush=True)
            return
        print(f'{f.current_stage} progress={f.progress:.3f} '
              f'error_rad={f.max_joint_error_rad:.5f}', flush=True)

    def wait(future, seconds):
        rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        if not future.done():
            raise TimeoutError('应答超时，请查询状态，勿自动重发')
        return future.result()

    try:
        if not client.wait_for_server(timeout_sec=5):
            raise TimeoutError(f'未发现 {topic}')
        handle = wait(client.send_goal_async(goal, feedback_callback=feedback), 5)
        if not handle.accepted:
            print('Goal 被拒绝，请查看 /robot/get_status 和服务端日志')
            return 2
        result = handle.get_result_async()
        deadline = time.monotonic() + 145.
        requested = False
        while not result.done():
            if time.monotonic() >= deadline:
                if not requested:
                    wait(handle.cancel_goal_async(), 3)
                raise TimeoutError('等待结果超时，停止状态未知')
            if (not requested and args.cancel_after is not None and moving is not None
                    and time.monotonic() - moving >= args.cancel_after):
                ack = wait(handle.cancel_goal_async(), 4)
                requested = any(g.goal_id == handle.goal_id for g in ack.goals_canceling)
                if not requested:
                    print('取消未接受，继续查询原目标')
                    args.cancel_after = None
                else:
                    print('本目标取消已受理，等待停止确认', flush=True)
            rclpy.spin_once(node, timeout_sec=0.025)
        response = result.result()
        print(f'status={response.status} {response.result}', flush=True)
        if requested:
            return 0 if response.status == GoalStatus.STATUS_CANCELED and (
                response.result.stop_confirmed) else 1
        return 0 if response.result.success and args.cancel_after is None else 1
    except TimeoutError as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
