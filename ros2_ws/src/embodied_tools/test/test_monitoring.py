"""两个已安装的监控进程。合成输入全部重映射到独立域的 /fixture 下。"""

from contextlib import ExitStack
from pathlib import Path
import signal
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus as D
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

NAMES = ['rear_right_wheel', 'rear_left_wheel', 'front_right_wheel', 'front_left_wheel']
CONTROLLERS = ['arm_controller', 'base_controller', 'gripper_controller', 'joint_state_broadcaster']


def model():
    xml = '<robot name="fixture"><link name="root"/>'
    for name in NAMES + ['shoulder', 'finger']:
        kind = 'continuous' if name in NAMES else (
            'prismatic' if name == 'finger' else 'revolute')
        xml += (f'<link name="{name}"/><joint name="{name}" type="{kind}">'
                f'<parent link="root"/><child link="{name}"/>'
                '<limit lower="-1" upper="1" effort="1" velocity="1"/></joint>')
    return String(data=xml + '</robot>')


def transform(parent, child, stamp):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.header.stamp = stamp
    msg.transform.rotation.w = 1.
    return msg


def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=6)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=3)
    assert proc.returncode == 0


def test_faults(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_DOMAIN_ID', '103')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
    monkeypatch.setenv('GZ_PARTITION', 'test_' + uuid.uuid4().hex)
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        n = rclpy.create_node('fault_fixture')
        stack.callback(n.destroy_node)
        processes = []
        log = stack.enter_context((tmp_path / 'nodes.log').open('w'))

        def start(package, exe, params):
            path = Path(get_package_prefix(package)) / 'lib' / package / exe
            args = [path, '--ros-args', '-p', 'use_sim_time:=true']
            for name in ['clock', 'robot_description', 'joint_states', 'odom', 'tf', 'tf_static',
                         'controller_manager/list_controllers', 'diagnostics',
                         'embodiedos/monitoring/components']:
                dest = name
                if package == 'embodied_core' and name.endswith('/components'):
                    dest = 'raw_components'
                args.extend(['-r', f'/{name}:=/fixture/{dest}'])
            for assignment in params:
                args.extend(['-p', assignment])
            proc = subprocess.Popen(args, stdout=log, stderr=log, start_new_session=True)
            stack.callback(stop, proc)
            processes.append(proc)
            return proc

        core = start('embodied_core', 'robot_state_monitor', ['warmup_s:=0.5'])
        health = start('embodied_tools', 'system_health_monitor', [
            'warmup_s:=0.5', 'summary_hz:=10.0', 'controller_hz:=5.0', 'clock_timeout_s:=0.4',
            'component_timeout_s:=0.8', 'recovery_samples:=2'])
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        desc = n.create_publisher(String, '/fixture/robot_description', durable)
        static = n.create_publisher(TFMessage, '/fixture/tf_static', durable)
        tf = n.create_publisher(TFMessage, '/fixture/tf', 5)
        clock = n.create_publisher(Clock, '/fixture/clock', 1)
        joints = n.create_publisher(JointState, '/fixture/joint_states', 5)
        odom = n.create_publisher(Odometry, '/fixture/odom', 5)
        states, received = {}, []
        active = True

        skip_arm = False
        relay = n.create_publisher(DiagnosticArray, '/fixture/embodiedos/monitoring/components', 5)

        def forward(msg):
            if skip_arm:
                msg.status = [s for s in msg.status if s.name != 'embodiedos/arm']
            relay.publish(msg)

        n.create_subscription(DiagnosticArray, '/fixture/raw_components', forward, 5)
        delayed = None

        async def service(req, res):
            if delayed is not None and not delayed.done():
                # 单独挂起一次响应，其他输入与客户端的 steady timer 仍在运行。
                pending = delayed
                await pending
                return res
            res.controller = [ControllerState(name=k, state='active' if active else 'inactive')
                              for k in CONTROLLERS]
            return res

        def collect(msg):
            states.update({s.name.split('/')[-1]: s for s in msg.status})
            received.append(time.monotonic())

        n.create_service(ListControllers, '/fixture/controller_manager/list_controllers', service,
                         callback_group=ReentrantCallbackGroup())
        n.create_subscription(DiagnosticArray, '/fixture/diagnostics', collect, 5)
        desc.publish(model())
        sim, offset = 10., 0.
        advancing = ticking = include_arm = dynamic = True
        fixed_stamp = None

        def feed():
            nonlocal sim
            if advancing:
                sim += 0.025
            stamp = Time(seconds=sim).to_msg()
            if ticking:
                clock.publish(Clock(clock=stamp))
            if not advancing:
                return
            j = JointState()
            j.header.stamp = stamp
            j.name = ['finger'] + NAMES + (['shoulder'] if include_arm else [])
            j.position = [0.] * len(j.name)
            joints.publish(j)
            o = Odometry()
            o.header.frame_id, o.child_frame_id = 'odom', 'base_footprint'
            o.header.stamp = Time(seconds=fixed_stamp or sim - offset).to_msg()
            o.pose.pose.orientation.w = 1.
            odom.publish(o)
            if dynamic:
                edges = [transform('base_footprint', k, stamp) for k in
                         ['tool0'] + [i + '_link' for i in NAMES]]
                edges.append(transform('odom', 'base_footprint', stamp))
                tf.publish(TFMessage(transforms=edges))

        n.create_timer(0.025, feed)

        def wait(predicate, timeout=6):
            deadline = time.monotonic() + timeout
            while not predicate():
                assert all(p.poll() is None for p in processes)
                assert time.monotonic() < deadline, (
                    {k: v.message for k, v in states.items()},
                    (tmp_path / 'nodes.log').read_text()[-800:])
                rclpy.spin_once(n, timeout_sec=0.03)

        def reason(key, text):
            wait(lambda: key in states and states[key].message == text)

        def field(key, name):
            return {v.key: v.value for v in states[key].values}[name]

        reason('tf', 'unknown_frame')
        camera = transform('island', 'camera_optical_frame', Time().to_msg())
        static.publish(TFMessage(transforms=[camera]))
        reason('tf', 'disconnected')
        static.publish(TFMessage(transforms=[
            camera, transform('base_footprint', 'island', Time().to_msg())]))
        reason('system', 'ok')
        assert field('base', 'motion') == 'stationary'
        assert field('wheels', 'max_abs_rad_s') == 'unavailable'
        other = n.create_publisher(Odometry, '/fixture/odom', 1)
        reason('snapshot', 'multiple_publishers')
        assert states['system'].level == D.ERROR
        n.destroy_publisher(other)
        reason('system', 'ok')
        skip_arm = True
        reason('arm', 'component_missing')
        assert states['base'].level == states['wheels'].level == D.OK
        skip_arm = False
        reason('system', 'ok')
        delayed = Future()
        count = len(received)
        reason('controllers', 'timeout')
        assert len(received) - count >= 10
        delayed.set_result(True)
        delayed = None
        reason('system', 'ok')
        offset = 0.2
        reason('snapshot', 'unsynced')
        assert states['base'].level == states['arm'].level == D.OK
        params = AsyncParameterClient(n, '/robot_state_monitor')
        wait(params.services_are_ready)
        for value, valid in [(0.3, True), (0.6, False), (-1., False), (float('nan'), False)]:
            future = params.set_parameters([Parameter('max_skew_s', value=value)])
            wait(future.done)
            assert future.result().results[0].successful == valid
        future = params.get_parameters(['max_skew_s'])
        wait(future.done)
        assert future.result().values[0].double_value == 0.3
        reason('system', 'ok')
        offset = 0.
        include_arm = False
        reason('arm', 'stale')
        assert 'shoulder' in field('arm', 'stale') and states['wheels'].level == D.OK
        include_arm = True
        reason('system', 'ok')
        fixed_stamp = sim
        reason('base', 'stamp_stuck')
        assert states['base'].level == D.STALE
        fixed_stamp = None
        reason('system', 'ok')
        dynamic = False
        reason('tf', 'dynamic_stale')
        dynamic = True
        reason('system', 'ok')
        active = False
        reason('controllers', 'inactive')
        assert states['system'].level == D.ERROR
        active = True
        reason('system', 'ok')
        advancing = False
        reason('clock', 'clock_not_advancing')
        ticking = False
        reason('clock', 'clock_missing')
        fixed_stamp, sim, ticking, advancing = sim, 0.5, True, True
        reason('clock', 'reset')
        reason('base', 'future')
        assert states['system'].level != D.OK
        fixed_stamp = None
        reason('system', 'ok')
        stop(core)
        processes.remove(core)
        reason('arm', 'component_missing')
        start('embodied_core', 'robot_state_monitor', [])
        reason('system', 'ok')
        stop(health)
        processes.remove(health)
        start_at = time.monotonic()
        wait(lambda: time.monotonic() - start_at > 0.8)
        assert time.monotonic() - received[-1] > 0.5
