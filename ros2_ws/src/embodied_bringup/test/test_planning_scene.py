"""仅在测试自己创建的独立仿真中执行 E1 至 E4 和 E6。"""
from collections import Counter, deque
import gzip
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from embodied_control.manager import ARM, JOINTS
from embodied_interfaces.action import PlanArm
from embodied_interfaces.msg import RobotState
from embodied_interfaces.srv import ManageScene
from embodied_tools.arm_plan import wait_for_preview
from embodied_tools.lab_world import BLOCK_MARGIN, PREFIX
from embodied_tools.planning import request_scene
from embodied_tools.scene_geometry import BLOCK, FIXED, index
from embodied_tools.scene_path import Copy
from embodied_tools.system_health_monitor import seconds
from gz.msgs10.contacts_pb2 import Contacts
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
import numpy as np
import pytest
import rclpy
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState

from test_moveit import Bench
from test_scenes import process

START = [0.]*6
GOAL = [1.2, 0., 0., 0., 0., 0.]


def target(angles):
    req = PlanArm.Goal(operation='joint')
    req.joints.name = list(ARM)
    req.joints.position = angles
    return req


def state(msg):
    return dict(zip(msg.name, msg.position, strict=True))


class Lab(Bench):
    def __init__(self, directory):
        super().__init__('manipulation_lab')
        self.manage = self.node.create_client(ManageScene, '/robot/scene')
        self.get_scene = self.node.create_client(GetPlanningScene, '/get_planning_scene')
        self.apply = self.node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.file = directory / ('scene-'+uuid.uuid4().hex+'.jsonl.gz')
        self.contacts = Counter()
        self.floor = PREFIX+'model/ground/link/floor/sensor/floor_contacts/contact'
        self.gate = PREFIX+'model/test_obstacle/link/gate/sensor/gate_contacts/contact'
        assert self.gz.subscribe(Contacts, self.floor, self.contact)
        assert self.gz.subscribe(Contacts, self.gate, self.contact)
        self.states = deque(maxlen=1)
        self.node.create_subscription(RobotState, '/robot/state', lambda msg: self.states.append(msg), 1)
        self.record = []
        self.node.create_subscription(
            JointState, '/joint_states', self.record.append, 50)

    def contact(self, msg):
        for item in msg.contact:
            self.contacts[item.collision1.name+' / '+item.collision2.name] += 1

    def close(self):
        self.gz.unsubscribe(self.floor)
        self.gz.unsubscribe(self.gate)
        super().close()

    def save(self, **data):
        with gzip.open(self.file, 'at') as f:
            print(json.dumps(data), file=f)

    def load(self):
        return self.get(self.get_scene.call_async(request_scene())).scene

    def layout(self, operation):
        before = self.ids.copy()
        reply = self.get(self.manage.call_async(ManageScene.Request(operation=operation)), 16)
        assert reply.success, reply.detail
        detail = json.loads(reply.detail)
        print('scene', operation, detail['revision'], detail['diff'], flush=True)
        self.save(operation=operation, scene=detail)
        if operation != 'show':
            assert not detail['diff'] and not detail['reason']
            assert set(detail['objects']) == FIXED | ({BLOCK} if detail['layout'] != 'clear' else set())
        assert before == self.ids
        return detail

    def prepare(self):
        # 在启动阶段完成 MoveIt 日志节点发现，避免首次规划时增加 DDS 参与者。
        self.wait(lambda: self.xml, 'URDF')
        self.copy = Copy(self.xml)
        self.ready(enable=False)
        self.wait(lambda: all(c.service_is_ready() for c in (self.get_scene, self.apply, self.manage))
                  and self.planning.server_is_ready() and self.execution.server_is_ready(), 'scene')
        assert not self.ids and max(abs(state(self.joints[-1])[k]) for k in ARM) < .005
        # 高速记录接触和全部关节时给 WSL 的两个消息队列留出调度时间。
        # 物理步长和控制器周期不变，时间戳、停车与过期阈值也不放宽。
        result = subprocess.run(['gz', 'service', '-s', PREFIX+'set_physics',
                                 '--reqtype', 'gz.msgs.Physics', '--reptype', 'gz.msgs.Boolean',
                                 '--timeout', '4000', '--req',
                                 'real_time_factor: 0.65, max_step_size: 0.001'],
                                capture_output=True, text=True, timeout=8, check=True)
        assert 'data: true' in result.stdout
        # 从最新 Gazebo 帧开始，丢弃设置实时因子期间可能积压的 ROS 观测。
        stamp = self.poses[-1][0]*1.e-9
        self.wait(lambda: seconds(self.state.header.stamp) > stamp, 'fresh observation')
        wait_for_preview(self.node, self.states)
        assert set(self.layout('show')['diff']) == FIXED
        self.plan(target(GOAL), 'SCENE_INVALID')
        self.layout('sync')
        self.enable(True)
        assert not self.get(self.send('stowed')).accepted
        assert not self.get(self.send(.060)).accepted
        assert not self.ids

    def table(self):
        scene = self.load()
        q = state(scene.robot_state.joint_state)
        row = [0., .3, .15, 0., 0., 0.]
        self.copy.apply(scene)
        hit = self.copy.check(q, [row], [0.])
        assert 'workbench' in str(hit['pairs'])
        # 只在一次性副本删桌板，保留桌腿。按物理尺寸找桌板，不依赖消息顺序。
        table = index(scene.world.collision_objects)['workbench']
        i = next(i for i, p in enumerate(table.primitives) if p.dimensions[0] == .54)
        del table.primitives[i], table.primitive_poses[i]
        self.copy.apply(scene)
        free = self.copy.check(q, [row], [0.])
        assert 'index' not in free
        scene = self.load()
        assert len(index(scene.world.collision_objects)['workbench'].primitives) == 5
        self.copy.apply(scene)
        assert self.copy.check(q, [row], [0.]) == hit
        self.save(E1=hit, without_top=free)
        print('E1', hit, free, flush=True)

    def preview_path(self, label, goal):
        uid, detail = self.plan(target(goal))
        path = self.preview.trajectory[0].joint_trajectory
        q = state(self.preview.trajectory_start.joint_state)
        start = START if goal == GOAL else GOAL
        err = max(abs(np.subtract(detail['start'], start)))
        assert err < .005 and detail['target'] == goal
        self.save(label=label, uid=uid, summary=detail, start_error=err,
                  trajectory=message_to_ordereddict(path), q=q)
        return uid, path, q

    def run_checked(self, uid, goal):
        before = self.ids.copy()
        self.record.clear()
        self.contacts.clear()
        self.drift = 0.
        begin = time.monotonic()
        handle = self.execute(uid)
        assert handle.accepted
        result = self.get(handle.get_result_async(), 30).result
        out = json.loads(result.message)
        elapsed = time.monotonic()-begin
        contacts = dict(self.contacts)
        self.save(uid=uid, result=out, contacts=contacts, wall_s=elapsed, drift_mm=self.drift*1000,
                  actual=[[seconds(j.header.stamp), *[state(j)[k] for k in JOINTS]]
                          for j in self.record], joints=JOINTS)
        assert contacts and all('wheel_link' in pair and 'floor' in pair for pair in contacts), contacts
        assert result.success and result.stop_confirmed and out['identical'], result
        assert self.ids-before == {bytes.fromhex(out['controller_id'])}
        pose = self.model.pose(dict(zip(ARM, goal)))
        physical, dt = self.measured(out['stamp_s'], pose)
        assert physical[0] < 5 and physical[1] < 1 and self.drift < .001
        assert out['check']['step_s'] == .005
        self.copy.apply(self.load())
        # 按实测全关节逐点回放，不用命令轨迹冒充反馈。
        replay = self.copy.core.check(JOINTS, [[state(j)[k] for k in JOINTS] for j in self.record], True)
        self.save(uid=uid, replay=replay, physical=physical, dt_ms=dt)
        print('execution', uid, elapsed, physical, self.drift, replay, flush=True)
        assert 'index' not in replay
        self.wait(lambda: self.state.execution_state == 'IDLE', 'idle')

    def comparisons(self):
        self.table()
        for i in range(3):
            base = self.preview_path(f'E2.{i+1}', GOAL)
        self.run_checked(base[0], GOAL)
        self.run_checked(self.preview_path('return0', START)[0], START)
        # 已执行的编号本来就一次性失效。再生成一份未消费的预览，单独验证版本门控。
        stale, _, _ = self.preview_path('unspent', GOAL)
        v = self.layout('sync')['revision']
        assert self.plan(PlanArm.Goal(operation='inspect'))[0] == stale
        assert self.layout('detour')['revision'] > v
        assert not self.execute(stale).accepted and not self.execute(base[0]).accepted
        self.copy.apply(self.load())
        hit = self.copy.path(base[1], base[2], START, .005)
        assert BLOCK in str(hit['pairs'])
        assert 'index' not in self.copy.check(base[2], [START, GOAL], [0., 1.])
        # 再去掉规划裕量做只读对照，证明物理尺寸也截住原路径。
        physical = self.load()
        block = index(physical.world.collision_objects)[BLOCK]
        block.primitives[0].dimensions = [d-2*BLOCK_MARGIN for d in block.primitives[0].dimensions]
        self.copy.apply(physical)
        raw = self.copy.path(base[1], base[2], START, .005)
        assert BLOCK in str(raw['pairs'])
        self.save(E3=hit, physical_size=raw)
        print('E3 old', hit, flush=True)
        for i in range(3):
            bypass = self.preview_path(f'E3.{i+1}', GOAL)
        self.run_checked(bypass[0], GOAL)
        self.run_checked(self.preview_path('return1', START)[0], START)
        uid = self.preview_path('same_id', GOAL)[0]
        previous = self.ids.copy()
        self.layout('blocked')
        assert not self.execute(uid).accepted
        self.copy.apply(self.load())
        hit = self.copy.check(base[2], [START, [.6]+START[1:], GOAL], [0., .5, 1.])
        assert hit['index'] == 2 and BLOCK in str(hit['pairs'])
        for i in range(3):
            result = self.plan(target(GOAL), 'GOAL_COLLISION')
            assert BLOCK in result.code
            self.save(label=f'E4.{i+1}', rejection=result.code, initial=json.loads(result.detail))
        assert previous == self.ids
        self.save(E4=hit, attempts=3, dispatched=len(self.ids-previous))
        self.layout('wide')
        self.copy.apply(self.load())
        assert 'index' not in self.copy.check(base[2], [GOAL], [0.])
        assert BLOCK in str(self.copy.check(base[2], [[.6]+START[1:]], [0.])['pairs'])
        self.layout('clear')
        self.copy.apply(self.load())
        assert 'index' not in self.copy.path(base[1], base[2], START)
        self.layout('detour')
        self.layout('clear')
        self.enable(False)

    def external_change(self):
        # 只更改授权测试域的 MoveIt 方块副本，不在运动中操作物理世界。
        scene = self.load()
        cube = index(scene.world.collision_objects)['cube']
        cube.pose.position.y += .02
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        diff.world.collision_objects = [cube]
        return ApplyPlanningScene.Request(scene=diff)

    def faults(self, child, log):
        import re

        before = self.ids.copy()
        # 在处理 OMPL 后的检查阶段注入写入，迟到结果不能变成预览。
        change = self.external_change()
        writes = []

        def intervene(feedback):
            if feedback.feedback.stage == 'CHECKING' and not writes:
                writes.append(self.apply.call_async(change))

        h = self.get(self.planning.send_goal_async(target(GOAL), feedback_callback=intervene))
        assert h.accepted
        rejected = self.get(h.get_result_async(), 16).result
        assert writes and self.get(writes[0]).success
        assert 'SCENE_CHANGED' in rejected.code and not rejected.plan_id
        self.wait(lambda: not self.state.enabled, 'external invalidation')
        self.layout('sync')
        self.enable(True)
        stale, _, _ = self.preview_path('before_timeout', GOAL)
        # 仅暂停测试进程组内、由 launch 日志确认的唯一规划进程。无运动时才注入。
        pid = int(re.findall(r'\[move_group-\d+\]: process started with pid \[(\d+)\]',
                             log.read_text())[-1])
        assert os.getpgid(pid) == child.pid
        assert Path(f'/proc/{pid}/exe').resolve().name == 'move_group'
        os.kill(pid, signal.SIGSTOP)
        try:
            began = time.monotonic()
            failed = self.get(self.manage.call_async(ManageScene.Request(operation='sync')), 16)
            elapsed = time.monotonic()-began
            assert not failed.success and 'TIMEOUT' in failed.detail and elapsed < 15., failed
        finally:
            os.kill(pid, signal.SIGCONT)
        self.wait(lambda: not self.state.enabled, 'timeout revoke')
        self.layout('sync')
        self.enable(True)
        assert not self.execute(stale).accepted
        stale, _, _ = self.preview_path('before_restart', GOAL)
        assert os.getpgid(pid) == child.pid
        os.kill(pid, signal.SIGINT)
        self.wait(lambda: not self.get_scene.service_is_ready(), 'move_group down')
        self.wait(lambda: self.get_scene.service_is_ready() and self.apply.service_is_ready()
                  and not self.state.enabled and self.state.reason == 'DISABLED', 'move_group up')
        self.wait(lambda: len(self.load().robot_state.joint_state.position) == len(JOINTS),
                  'robot state restored')
        assert not self.load().world.collision_objects
        self.layout('sync')
        self.enable(True)
        assert not self.execute(stale).accepted and before == self.ids
        uid, _, _ = self.preview_path('after_restart', GOAL)
        change = self.external_change()
        h = self.execute(uid)
        assert h.accepted
        result = h.get_result_async()
        self.wait(lambda: self.state.execution_state == 'MOVING'
                  and abs(state(self.joints[-1])[ARM[0]]) > .03, 'motion')
        assert not self.get(self.manage.call_async(ManageScene.Request(operation='detour'))).success
        assert self.get(self.apply.call_async(change)).success
        reply = self.get(result).result
        assert 'SCENE_CHANGED' in reply.code and reply.stop_confirmed and not reply.success, reply
        report = json.loads(reply.message)
        assert report['controller_status'] == 5 and len(self.ids-before) == 1
        self.wait(lambda: not self.state.enabled and self.state.execution_state == 'IDLE', 'stopped')
        self.save(E6=dict(planning=rejected.code, timeout=failed.detail, elapsed=elapsed,
                          old=stale, new=uid, canceled=report))
        print('E6', rejected.code, failed.detail, elapsed, reply.code, flush=True)
        assert self.layout('show')['diff'] == ['cube']
        self.layout('sync')
        assert not self.state.enabled

    def reset(self, child, log):
        self.layout('detour')
        old, _ = self.plan(target(GOAL))
        assert not self.state.enabled
        out = subprocess.run(['gz', 'service', '-s', '/world/manipulation_lab/control',
                              '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
                              '--timeout', '6000', '--req', 'pause: true, reset: {all: true}'],
                             timeout=10, text=True, capture_output=True, check=True)
        assert 'data: true' in out.stdout
        self.wait(lambda: child.poll() is not None, 'controlled reset', 30)
        assert child.returncode == 0 and 'Controlled reset' in log.read_text()
        self.save(reset=old)
        return old


@pytest.mark.parametrize('case', ['comparison', 'recovery'])
@pytest.mark.skipif(os.getenv('EMBODIED_SCENE_EXECUTE') != '1', reason='需显式选择仿真运动')
def test_planning_scene(tmp_path, monkeypatch, case):
    monkeypatch.setenv('ROS_DOMAIN_ID', '101' if case == 'comparison' else '102')
    monkeypatch.setenv('GZ_PARTITION', 'lab_'+uuid.uuid4().hex)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
    for command in (['ros2', 'node', 'list', '--no-daemon', '--spin-time', '2'], ['gz', 'topic', '-l']):
        assert not subprocess.check_output(command, text=True, timeout=10).strip(), '域或分区已占用'
    directory = Path(os.environ.get('SCENE_RESULTS', tmp_path))
    directory.mkdir(parents=True, exist_ok=True)
    cmd = ['ros2', 'launch', 'embodied_bringup', 'bringup.launch.py',
           'world:=manipulation_lab', 'use_moveit:=true', 'use_sensors:=false']
    runs = ['comparison'] if case == 'comparison' else ['faults', 'restart']
    for mode in runs:
        log = tmp_path / (mode+'.log')
        with process(cmd, log, planning=True) as child:
            rclpy.init()
            trial = Lab(directory)
            try:
                trial.prepare()
                if mode == 'comparison':
                    trial.comparisons()
                elif mode == 'faults':
                    trial.faults(child, log)
                    old = trial.reset(child, log)
                else:
                    assert not trial.execute(old).accepted
                    trial.layout('detour')
                    trial.plan(target(GOAL))
                    trial.layout('clear')
                    trial.enable(False)
                    assert not trial.ids
            finally:
                trial.close()
                rclpy.try_shutdown()
        goals = {'comparison': 4, 'faults': 1, 'restart': 0}
        assert log.read_text().count('[arm_controller]: Received new action goal') == goals[mode]
