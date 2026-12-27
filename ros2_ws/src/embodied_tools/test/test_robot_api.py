"""独立域中的协议故障实验。所有输入、反馈和下游 Action 都使用专用名称。"""
from contextlib import ExitStack
import os
import signal
import subprocess
import time
import uuid

from action_msgs.msg import GoalStatus as S
from control_msgs.action import FollowJointTrajectory as Follow
from control_msgs.action import ParallelGripperCommand as Grip
from controller_manager_msgs.msg import HardwareComponentState
from controller_manager_msgs.srv import ListHardwareComponents
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus as D
from embodied_control.manager import ARM, ARM_ACTION, GRIP_ACTION, WHEELS
from embodied_interfaces.action import MoveToPreset as Move
from embodied_interfaces.action import SetGripperWidth as Width
from embodied_interfaces.msg import RobotState
from embodied_interfaces.srv import GetRobotStatus
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.task import Future
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool


def test_faults(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(112 + os.getpid() % 50))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('GZ_PARTITION', 'api_' + uuid.uuid4().hex)
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        n = rclpy.create_node('robot_spawn', namespace='/fixture')
        stack.callback(n.destroy_node)
        n.declare_parameter('world', 'empty_world')
        n.declare_parameter('use_control', True)
        sim = 1.
        ticking = healthy = feeding = True
        active, moving, complete = True, False, True
        obs = n.create_publisher(RobotState, '/fixture/obs', 3)
        diag = n.create_publisher(DiagnosticArray, '/fixture/health', 5)
        clock = n.create_publisher(Clock, '/fixture/time', 1)
        state = []
        n.create_subscription(RobotState, '/fixture/state', state.append, 10)
        enable = n.create_client(SetBool, '/fixture/enable')
        query = n.create_client(GetRobotStatus, '/fixture/status')
        clients = [ActionClient(n, Move, '/fixture/move') for _ in range(2)]

        grip = ActionClient(n, Width, '/fixture/width')
        stack.callback(grip.destroy)
        gripper_requests = []
        stalled = True

        async def run_grip(handle):
            gripper_requests.append(handle)
            if stalled:
                handle.abort()
                return Grip.Result(stalled=True)
            done = Future()
            children.append((handle, done))
            await done
            handle.canceled()
            return Grip.Result()

        def hardware(_, response):
            part = HardwareComponentState(name='EmbodiedBotSim')
            part.state.label = 'active'
            response.component = [part]
            return response

        n.create_service(ListHardwareComponents, '/fixture/hardware', hardware)

        def feed():
            nonlocal sim
            if ticking:
                sim += 0.04
            stamp = Time(seconds=sim).to_msg()
            clock.publish(Clock(clock=stamp))
            if feeding:
                m = RobotState(joints_valid=complete, odom_valid=True, time_consistent=True)
                m.header.stamp = m.joints.header.stamp = m.odometry.header.stamp = stamp
                m.joints_valid_until = m.odom_valid_until = Time(seconds=sim + 0.5).to_msg()
                m.joints.name = [*WHEELS, *ARM, 'left_finger_joint', 'right_finger_joint']
                m.joints.position = [0.] * 12
                m.joints.velocity = [0.] * 12
                m.odometry.twist.twist.linear.x = 0.2 if moving else 0.
                obs.publish(m)
            if healthy:
                msg = DiagnosticArray()
                msg.header.stamp = stamp
                msg.status = [D(name='embodiedos/system', level=D.OK if active else D.ERROR,
                                message='ok' if active else 'controllers=inactive'),
                              D(name='embodiedos/controllers', level=D.OK if active else D.ERROR,
                                message='ok' if active else 'inactive')]
                diag.publish(msg)

        received, cancels = [], []
        mode, release = 'normal', None

        async def goal(req):
            received.append(req)
            if mode == 'late':
                await release
            return GoalResponse.REJECT if mode == 'reject' else GoalResponse.ACCEPT

        def cancel(handle):
            cancels.append(bytes(handle.goal_id.uuid))
            return CancelResponse.REJECT if mode == 'ignore' else CancelResponse.ACCEPT

        children = []

        async def execute(handle):
            done = Future()
            children.append((handle, done))
            if mode == 'abort':
                handle.abort()
            elif mode in ('preempt', 'error', 'false_success'):
                if mode == 'preempt':
                    handle.abort()
                    return Follow.Result(error_string='preempted by new goal')
                handle.succeed()
                return Follow.Result(error_code=-1 if mode == 'error' else 0)
            elif mode == 'race':
                await done
                handle.succeed()
            else:
                await done
                if handle.is_cancel_requested:
                    handle.canceled()
                else:
                    handle.abort()
            return Follow.Result()

        server = ActionServer(n, Follow, '/fixture/arm', execute, goal_callback=goal,
                              callback_group=MutuallyExclusiveCallbackGroup(),
                              cancel_callback=cancel)
        stack.callback(server.destroy)
        gripper = ActionServer(n, Grip, '/fixture/finger', run_grip, cancel_callback=cancel)
        stack.callback(gripper.destroy)

        def finish_cancels():
            for handle, done in children:
                if not done.done() and handle.is_cancel_requested:
                    done.set_result(True)

        n.create_timer(0.02, finish_cancels)
        remaps = {'/clock': 'time', '/embodiedos/monitoring/observation': 'obs',
                  '/diagnostics': 'health', '/robot/state': 'state',
                  '/robot/get_status': 'status', '/robot/set_enabled': 'enable',
                  '/robot/move_to_preset': 'move', ARM_ACTION: 'arm',
                  '/robot/set_gripper_width': 'width', GRIP_ACTION: 'finger',
                  '/robot_spawn/get_parameters': 'robot_spawn/get_parameters',
                  '/controller_manager/list_hardware_components': 'hardware'}
        cmd = ['ros2', 'run', 'embodied_tools', 'robot_api', '--ros-args',
               '-p', 'use_sim_time:=true', '-p', 'accept_timeout_s:=0.45',
               '-p', 'stop_timeout_s:=0.9', '-p', 'execution_timeout_s:=1.2',
               '-p', 'health_timeout_s:=0.45', '-p', 'clock_timeout_s:=0.4']
        for src, dst in remaps.items():
            cmd.extend(['-r', f'{src}:=/fixture/{dst}'])
        log = tmp_path / 'api.log'
        output = stack.enter_context(log.open('w'))
        proc = subprocess.Popen(cmd, stdout=output, stderr=output, start_new_session=True)

        def close():
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=3)
                raise

        stack.callback(close)

        def wait(condition, seconds=6):
            deadline = time.monotonic() + seconds
            while not condition():
                assert proc.poll() is None and time.monotonic() < deadline, (
                    log.read_text()[-1400:], state[-1].reason if state else '')
                rclpy.spin_once(n, timeout_sec=0.03)

        def result(future):
            wait(future.done)
            return future.result()

        def permit(value):
            return result(enable.call_async(SetBool.Request(data=value)))

        def submit(name='ready', index=0):
            return clients[index].send_goal_async(Move.Goal(preset_name=name))

        def start():
            wait(lambda: state[-1].reason == 'DISABLED')
            assert permit(True).success
            handle = result(submit())
            assert handle.accepted
            return handle.get_result_async()

        def end(future, code):
            response = result(future)
            assert response.status == S.STATUS_ABORTED
            assert response.result.code == code, (response.result, log.read_text()[-900:])
            assert not response.result.success
            return response.result

        wait(lambda: state and all(c.server_is_ready() for c in clients)
             and enable.service_is_ready() and query.service_is_ready(), 12)
        assert not result(query.call_async(GetRobotStatus.Request())).has_snapshot
        assert not permit(True).success
        assert not result(submit()).accepted
        n.create_timer(0.02, feed)
        wait(lambda: state[-1].reason == 'DISABLED')
        assert permit(False).success and permit(False).success
        assert permit(True).success and permit(True).success
        assert not result(submit('../ready')).accepted and not received
        moving = True
        wait(lambda: not state[-1].enabled)
        assert not permit(True).success and not result(submit()).accepted and not received
        moving = False
        wait(lambda: state[-1].reason == 'DISABLED')
        assert permit(True).success
        pair = [submit(index=i) for i in range(2)]
        accepted = [h for h in map(result, pair) if h.accepted]
        assert len(accepted) == 1
        wait(lambda: children)
        assert len(received) == 1
        handle = accepted[0]
        assert result(handle.cancel_goal_async()).goals_canceling
        answer = result(handle.get_result_async())
        assert answer.status == S.STATUS_CANCELED and answer.result.stop_confirmed
        assert cancels == [bytes(children[0][0].goal_id.uuid)]

        # 上游先接受取消，下游刚好正常返回。终态不能被晚来的成功覆盖。
        mode = 'race'
        wait(lambda: state[-1].reason == 'DISABLED')
        assert permit(True).success
        handle = result(submit())
        wait(lambda: state[-1].execution_state == 'MOVING')
        response = handle.get_result_async()
        cancel_future = handle.cancel_goal_async()
        children[-1][1].set_result(True)
        assert result(cancel_future).goals_canceling
        race = result(response)
        assert race.status == S.STATUS_CANCELED and race.result.code == 'CANCELED'
        assert not race.result.success

        for mode, code in [('reject', 'CHILD_REJECTED'), ('abort', 'CHILD_ABORTED'),
                           ('preempt', 'CHILD_PREEMPTED'), ('error', 'CHILD_ERROR'),
                           ('false_success', 'EXECUTION_TIMEOUT'),
                           ('normal', 'EXECUTION_TIMEOUT')]:
            assert end(start(), code).stop_confirmed

        mode, release = 'late', Future()
        before = len(received)
        f = start()
        wait(lambda: len(received) > before)
        assert permit(False).success and not permit(True).success
        release.set_result(True)
        assert end(f, 'DISABLED').stop_confirmed
        assert cancels[-1] == bytes(children[-1][0].goal_id.uuid)
        release = Future()
        f = start()
        wait(lambda: state[-1].reason == 'ACCEPT_TIMEOUT')
        release.set_result(True)
        assert end(f, 'ACCEPT_TIMEOUT').stop_confirmed
        release = Future()
        f = start()
        assert not end(f, 'STOP_UNCONFIRMED').stop_confirmed
        assert not permit(True).success
        release.set_result(True)
        wait(lambda: state[-1].reason == 'DISABLED')
        assert cancels[-1] == bytes(children[-1][0].goal_id.uuid)

        mode = 'ignore'
        f = start()
        wait(lambda: state[-1].execution_state == 'MOVING')
        assert permit(False).success
        assert not end(f, 'STOP_UNCONFIRMED').stop_confirmed
        assert not permit(True).success
        children[-1][1].set_result(True)
        wait(lambda: state[-1].reason == 'DISABLED')
        assert permit(True).success
        handle = result(submit())
        wait(lambda: state[-1].execution_state == 'MOVING')
        assert result(handle.cancel_goal_async()).goals_canceling
        locked = result(handle.get_result_async())
        assert locked.status == S.STATUS_CANCELED
        assert locked.result.code == 'STOP_UNCONFIRMED' and not locked.result.stop_confirmed
        assert not permit(True).success
        children[-1][1].set_result(True)
        mode = 'normal'
        for fault, code in [('health', 'HEALTH_STALE'), ('joints', 'DATA_STALE'),
                            ('controller', 'CONTROLLER_UNAVAILABLE'), ('base', 'BASE_MOVING')]:
            f = start()
            wait(lambda: state[-1].execution_state == 'MOVING')
            healthy, complete = fault != 'health', fault != 'joints'
            active, moving = fault != 'controller', fault == 'base'
            wait(lambda: not state[-1].enabled)
            healthy = complete = active = True
            moving = False
            assert end(f, code).stop_confirmed

        f = start()
        wait(lambda: state[-1].execution_state == 'MOVING')
        ticking = False
        assert not end(f, 'STOP_UNCONFIRMED').stop_confirmed
        assert permit(False).success and not permit(True).success
        ticking = True
        f = start()
        wait(lambda: state[-1].execution_state == 'MOVING')
        sim = 0.2
        assert end(f, 'CLOCK_RESET').stop_confirmed
        wait(lambda: state[-1].reason == 'DISABLED')
        assert not state[-1].enabled

        # 空载堵转不能进入下一步。执行中丢反馈时撤销许可，按下游 UUID 取消。
        wait(grip.server_is_ready)
        for bad in (-.01, float('nan'), .081):
            assert not result(grip.send_goal_async(Width.Goal(width_m=bad))).accepted
        for error in ('STALLED', 'DATA_STALE'):
            wait(lambda: state[-1].reason == 'DISABLED')
            assert permit(True).success
            assert not result(grip.send_goal_async(Width.Goal(width_m=.081))).accepted
            before = len(gripper_requests)
            h = result(grip.send_goal_async(Width.Goal(width_m=.06)))
            assert h.accepted
            f = h.get_result_async()
            if not stalled:
                wait(lambda: state[-1].execution_state == 'MOVING')
                assert not result(submit()).accepted
                complete = False
                wait(lambda: not state[-1].enabled)
                assert not result(submit()).accepted
                complete = True
            assert end(f, error).stop_confirmed
            assert len(gripper_requests) == before + 1
            if not stalled:
                assert cancels[-1] == bytes(gripper_requests[-1].goal_id.uuid)
            stalled = False

        # Ctrl+C 不能只完成下游清理，还要让已等待结果的上游客户端收到终态。
        f = start()
        wait(lambda: state[-1].execution_state == 'MOVING')
        os.killpg(proc.pid, signal.SIGINT)
        assert end(f, 'SHUTDOWN').stop_confirmed
        assert proc.wait(timeout=5) == 0
