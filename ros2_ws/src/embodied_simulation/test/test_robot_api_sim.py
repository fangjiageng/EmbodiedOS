"""真实受控空场端到端验收。另用原始反馈和 Gazebo Link，独立于 API 的结论。"""
from collections import deque
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus as S, GoalStatusArray
from ament_index_python.packages import get_package_prefix
from embodied_control.client import stamp
from embodied_control.manager import ARM, ARM_ACTION, verify
from embodied_interfaces.action import MoveToPreset as Move
from embodied_interfaces.msg import RobotState
from embodied_interfaces.srv import GetRobotStatus
from embodied_tools.preset import GOAL, PRESETS, STOP_SPEED
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as Transport
import numpy as np
import pytest
from rclpy.action import ActionClient
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from test_control import ready, world_control
from test_monitoring_sim import MONITOR, Probe, process
from test_simulation import isolated, launch  # noqa: F401

pytestmark = pytest.mark.usefixtures('isolated')
API = ['ros2', 'launch', 'embodied_tools', 'robot_api.launch.py']
OBS = '/embodiedos/monitoring/observation'
LINKS = '/world/empty_world/pose/info'
TOOLS = Path(get_package_prefix('embodied_tools')) / 'lib/embodied_tools'


class Client(Probe):
    def __init__(self):
        super().__init__()
        n = self.node
        self.enable = n.create_client(SetBool, '/robot/set_enabled')
        self.status = n.create_client(GetRobotStatus, '/robot/get_status')
        self.client = ActionClient(n, Move, '/robot/move_to_preset')
        self.rows = []
        self.samples = deque(maxlen=150)
        self.goals = {}
        self.query_ms = []
        self.link = None
        self.forward = False
        n.create_subscription(RobotState, '/robot/state', self.rows.append, 10)
        n.create_subscription(JointState, '/joint_states', self.raw, 10)
        n.create_subscription(GoalStatusArray, ARM_ACTION + '/_action/status', self.track, 10)

    def raw(self, msg):
        order = [msg.name.index(k) for k in ARM]
        self.samples.append((stamp(msg), [msg.position[i] for i in order],
                             max(abs(msg.velocity[i]) for i in order)))

    def track(self, msg):
        for status in msg.status_list:
            key = bytes(status.goal_info.goal_id.uuid)
            sample = (time.monotonic(), self.samples[-1][0])
            self.goals.setdefault(key, {}).setdefault(status.status, sample)

    def pose(self, msg):
        for link in msg.pose:
            if link.name == 'arm_link_6':
                p = link.position
                self.link = (p.x, p.y, p.z)

    def get(self, future, timeout=5):
        self.until(future.done, 'ROS 应答', timeout)
        return future.result()

    def permit(self, value):
        return self.get(self.enable.call_async(SetBool.Request(data=value)))

    def connected(self):
        self.until(lambda: self.rows and self.enable.service_is_ready()
                   and self.status.service_is_ready() and self.client.server_is_ready(), '接口上线')

    def disabled(self):
        self.connected()
        self.until(lambda: self.rows[-1].reason == 'DISABLED', '等待静止与健康', 25)
        assert not self.rows[-1].enabled
        assert self.node.count_publishers('/robot/state') == 1

    def query(self):
        before = time.monotonic()
        r = self.get(self.status.call_async(GetRobotStatus.Request()))
        self.query_ms.append(1000 * (time.monotonic() - before))
        assert r.has_snapshot
        self.until(lambda: any(x.snapshot_id == r.state.snapshot_id for x in self.rows),
                   '查询对应的 Topic 帧')
        other = next(x for x in self.rows if x.snapshot_id == r.state.snapshot_id)
        # 全字段精确比较，允许同位置 NaN。CDR 对齐填充字节不属于字段。
        np.testing.assert_equal(message_to_ordereddict(other), message_to_ordereddict(r.state))
        return r.state

    def submit(self, name, feedback):
        return self.get(self.client.send_goal_async(
            Move.Goal(preset_name=name),
            feedback_callback=lambda f: feedback.append((time.monotonic(), f.feedback))))

    def move(self, name, change=True):
        before = self.link
        start, t = time.monotonic(), self.samples[-1][0]
        feedback = []
        h = self.submit(name, feedback)
        assert h.accepted
        future = h.get_result_async()
        self.until(lambda: any(f.current_stage == 'MOVING' for _, f in feedback), '运动反馈')
        mid = self.query()
        assert mid.active_preset == name and not mid.ready_for_preset
        result = self.get(future, 25)
        assert result.status == S.STATUS_SUCCEEDED and result.result.success, result
        assert result.result.code == 'OK' and result.result.stop_confirmed
        self.until(lambda: feedback[-1][1].progress == 1., '完成反馈')
        assert {f.current_stage for _, f in feedback} >= {'PREPARING', 'MOVING', 'VERIFYING'}
        assert all(0 <= f.progress <= 1 and f.error_valid for _, f in feedback)
        end, q, speed = self.samples[-1]
        errors = [abs(a - b) for a, b in zip(q, PRESETS[name])]
        assert all(e <= limit for e, limit in zip(errors, GOAL))
        assert speed <= STOP_SPEED
        displacement = math.dist(before, self.link)
        if change:
            assert displacement > 0.01
        print('move', name, 'wall/sim', time.monotonic() - start, end - t, 'feedback', len(feedback),
              'first_ms', (feedback[0][0] - start) * 1000, 'max_err', max(errors),
              'link_m', displacement, result.result.message, flush=True)

    def interrupt(self, event):
        feedback = []
        previous = set(self.goals)
        before = self.link
        h = self.submit('ready', feedback)
        assert h.accepted
        future = h.get_result_async()
        self.until(lambda: any(f.current_stage == 'MOVING' for _, f in feedback)
                   and self.samples[-1][2] > 0.25 and math.dist(before, self.link) > 0.045
                   and set(self.goals) - previous, '实际运动')
        child, = set(self.goals) - previous
        start, t = time.monotonic(), self.samples[-1][0]
        if event == 'CANCELED':
            assert self.get(h.cancel_goal_async()).goals_canceling
        elif event == 'DISABLED':
            reply = self.permit(False)
            assert reply.success and '正在确认停止' in reply.message
        else:
            self.forward = False
        upper = time.monotonic() - start
        self.until(lambda: self.rows[-1].execution_state == 'STOPPING', '停止中')
        assert not self.rows[-1].enabled and not self.permit(True).success
        if event == 'DATA_STALE':
            self.forward = True
        answer = self.get(future)
        assert answer.status == (S.STATUS_CANCELED if event == 'CANCELED' else S.STATUS_ABORTED)
        assert answer.result.code == event and answer.result.stop_confirmed, answer
        assert S.STATUS_CANCELED in self.goals[child]
        cancel, tc = self.goals[child][S.STATUS_CANCELED]
        end = self.samples[-1][0]
        assert end > t and all(v <= STOP_SPEED for s, _, v in self.samples if s >= end - 0.20)
        print('stop', event, answer.status, 'upper wall', upper, 'child terminal wall/sim',
              cancel - start, tc - t, 'confirmed wall/sim', time.monotonic() - start, end - t,
              flush=True)
        self.disabled()
        self.duration(0.3)
        assert set(self.goals) - previous == {child} and not self.rows[-1].enabled


@pytest.fixture
def api():
    p = Client()
    try:
        yield p
    finally:
        p.client.destroy()
        p.node.destroy_node()


def test_controlled_api(api):
    p = api
    with launch('empty_world', 'use_control:=true') as (proc, log):
        ready(p.node, proc, log)
        verify(p.node)
        gz = Transport()
        assert gz.subscribe(Pose_V, LINKS, p.pose)
        try:
            with process('monitor', MONITOR), process('api', API):
                p.disabled()
                p.until(lambda: p.link is not None, '独立 Link 位姿')
                state = p.query()
                print('snapshot', state.snapshot_id, stamp(state), stamp(state.joints),
                      stamp(state.odometry), state.reason, state.health_level, flush=True)
                assert state.joints_valid and state.odom_valid and state.time_consistent
                assert state.health_valid and state.health_level == 0 and state.base_stopped
                assert not p.submit('ready', []).accepted
                assert p.permit(True).success and p.permit(True).success
                assert not p.submit('unknown', []).accepted
                p.duration(0.25)
                print('rejected disabled/unknown child ids', len(p.goals), flush=True)
                assert not p.goals
                p.move('stowed')
                p.move('stowed', change=False)
                for _ in range(3):
                    p.move('ready')
                    p.move('stowed')
                print('query_ms', p.query_ms, flush=True)
                p.interrupt('CANCELED')
                assert p.permit(True).success
                p.move('stowed')
                p.interrupt('DISABLED')
                assert p.permit(True).success
                p.move('stowed')
                world_control(p.node, 'pause: true')
                p.until(lambda: not p.rows[-1].enabled, '暂停撤销')
                assert p.permit(False).success and not p.query().ready_for_preset
                world_control(p.node, 'pause: false')
                p.disabled()
                assert p.permit(True).success
            p.rows.clear()
            p.until(lambda: not p.node.count_publishers('/robot/state'), '旧 API 退出')
            # 只改变本次 API 的订阅路径，原始关节和真实控制器继续工作。
            relay = p.node.create_publisher(RobotState, '/test/observation', 3)
            p.forward = True
            p.node.create_subscription(RobotState, OBS,
                                       lambda m: relay.publish(m) if p.forward else None, 3)
            # 与测试中的 launch 一样，清理信号必须交给实际持有 ROS 资源的进程。
            cmd = [TOOLS / 'robot_api', '--ros-args', '-p',
                   'use_sim_time:=true', '-r', OBS + ':=/test/observation']
            with process('monitor2', MONITOR), process('restart', cmd):
                p.disabled()
                assert p.permit(True).success
                p.interrupt('DATA_STALE')
                assert p.permit(True).success
                p.move('stowed')
                cli = [TOOLS / 'preset_client', 'ready', '--cancel-after', '0.9']
                with process('preset_cli', cli) as client:
                    p.until(lambda: client.poll() is not None, '独立客户端取消', 20)
                cli_log = Path('preset_cli.log').read_text()
                assert 'MOVING' in cli_log and 'status=5' in cli_log
                p.disabled()
                assert p.permit(True).success
                world_control(p.node, 'pause: true, reset: {all: true}')
                p.until(lambda: proc.poll() is not None, '受控退出', 30)
                p.until(lambda: not p.rows[-1].enabled, 'reset 撤销')
                assert not p.permit(True).success
            for file in ('api.log', 'restart.log'):
                for line in Path(file).read_text().splitlines():
                    if '取消应答' in line:
                        print(line, flush=True)
        finally:
            gz.unsubscribe(LINKS)


def test_read_only_reset(api):
    p = api
    with launch('empty_world') as (_, log), process('read_only', API + ['mode:=passive']):
        p.connected()
        assert not p.permit(True).success
        with process('passive_mon', MONITOR + ['mode:=passive']):
            p.until(lambda: p.rows[-1].health_valid and p.rows[-1].health_level == 0
                    and p.rows[-1].joints_valid, '被动健康', 40)
            before = p.query()
            assert not before.odom_valid and not p.submit('ready', []).accepted
            world_control(p.node, 'pause: true, reset: {all: true}')
            p.until(lambda: 'ready, initial=False' in log.read_text(), '被动重建', 35)
            assert not p.permit(True).success
            world_control(p.node, 'pause: false')
            p.until(lambda: p.rows[-1].health_valid and p.rows[-1].health_level == 0
                    and p.rows[-1].joints_valid, '重新获取观测', 25)
            after = p.query()
            assert after.snapshot_id > before.snapshot_id and not after.enabled and not p.goals
            print('passive reset ids', before.snapshot_id, after.snapshot_id, flush=True)
