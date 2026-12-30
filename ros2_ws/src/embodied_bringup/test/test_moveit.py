"""真实 Gazebo 空场验收。测试独占域，物理取样复用 Task 09，不依赖 RViz 动画。"""
import json
import os
import subprocess
import time
import uuid

from action_msgs.msg import GoalStatusArray
from embodied_control.manager import ARM, ARM_ACTION
from embodied_interfaces.action import ExecutePlan, PlanArm
from embodied_tools.planned_path import error_pair
from embodied_tools.planning import pose_message
from embodied_tools.preset import PRESETS
from moveit_msgs.msg import DisplayTrajectory
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation

from test_arm_lab import Trial, physical_pose
from test_scenes import process


class Bench(Trial):
    def __init__(self, world='empty_world'):
        self.drift = 0.
        super().__init__(world)
        self.preview = None
        self.ids = set()
        self.planning = ActionClient(self.node, PlanArm, '/robot/plan_arm')
        self.execution = ActionClient(self.node, ExecutePlan, '/robot/execute_plan')
        durable = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(DisplayTrajectory, '/robot/preview',
                                      lambda msg: setattr(self, 'preview', msg), durable)
        self.node.create_subscription(GoalStatusArray, ARM_ACTION+'/_action/status',
                                      self.observe_ids, durable)

    def physics(self, msg):
        super().physics(msg)
        # 原环形缓存只保留最近 500 帧，另累计每次执行中相对初始世界位姿的最大平移。
        if hasattr(self, 'start') and self.poses:
            pos = self.poses[-1][1][0].position
            self.drift = max(self.drift, np.linalg.norm([pos.x, pos.y, pos.z]-self.start[:3, 3]))

    def observe_ids(self, msg):
        self.ids.update(bytes(s.goal_info.goal_id.uuid) for s in msg.status_list)

    def tcp(self, name):
        return self.model.pose(dict(zip(ARM, PRESETS[name])))

    def plan(self, goal, code='OK'):
        before = self.ids.copy()
        self.preview = None
        handle = self.get(self.planning.send_goal_async(goal))
        assert handle.accepted
        reply = self.get(handle.get_result_async(), 18)
        result = reply.result
        print('preview', code, result.code, result.plan_id, result.detail, flush=True)
        assert result.code.startswith(code), result
        if code == 'OK':
            assert result.plan_id and reply.status == 4
            self.wait(lambda: self.preview, 'trajectory preview')
            trajectory = self.preview.trajectory[0].joint_trajectory
            assert tuple(trajectory.joint_names) == ARM
            summary = json.loads(result.detail)
            assert len(trajectory.points) == summary['points'] > 1
            assert list(trajectory.points[-1].positions) == summary['end']
            assert self.ids == before
            return result.plan_id, summary
        assert not result.plan_id and reply.status == 6 and self.ids == before
        return result

    def execute(self, uid):
        return self.get(self.execution.send_goal_async(ExecutePlan.Goal(plan_id=uid)))

    def measured(self, stamp, goal):
        # SceneBroadcaster 的世界位姿与内部相对位姿必须来自同一帧。
        self.wait(lambda: self.poses and self.poses[-1][0] >= stamp*1.e9, 'Gazebo stamp')
        ns, links = min(list(self.poses), key=lambda p: abs(p[0]-stamp*1.e9))
        assert abs(ns-stamp*1.e9) <= 1.e7
        body, left, right, wrist = map(physical_pose, links)
        inv = np.linalg.inv(body @ self.base)
        points = [(inv @ body @ link @ pad)[:3] for link, pad in zip((left, right), self.pads)]
        actual = inv @ body @ wrist
        actual[:3, 3] = np.mean(points, axis=0)
        return error_pair(goal, actual), abs(ns-stamp*1.e9)/1.e6

    def run_plan(self, name, uid, summary):
        before = self.ids.copy()
        self.poses.clear()
        self.drift = 0.
        start = time.monotonic()
        h = self.execute(uid)
        assert h.accepted, self.state
        reply = self.get(h.get_result_async(), 28)
        wall = time.monotonic()-start
        result = reply.result
        assert reply.status == 4 and result.stop_confirmed and result.success, result
        out = json.loads(result.message)
        assert out['identical'] and out['controller_status'] == 4 and out['controller_code'] == 0
        assert out['q_error_rad'] <= .03 and self.ids-before == {bytes.fromhex(out['controller_id'])}
        physical, dt = self.measured(out['stamp_s'], self.tcp(name))
        drift = self.drift
        print('measured', json.dumps(dict(name=name, physical=physical, dt_ms=dt, drift_mm=drift*1000,
                                          wall_s=wall, plan=summary, result=out)), flush=True)
        assert physical[0] < 5. and physical[1] < 1. and drift < .005
        assert not self.execute(uid).accepted
        self.wait(lambda: self.state.execution_state == 'IDLE', 'idle')

    def joint(self, name):
        req = PlanArm.Goal(operation='joint')
        req.joints.name = list(ARM[::-1])
        req.joints.position = list(PRESETS[name][::-1])
        return req

    def pose(self, name):
        return PlanArm.Goal(operation='pose', tcp=pose_message(self.tcp(name)))

    def preview_checks(self):
        self.wait(lambda: self.planning.server_is_ready() and self.execution.server_is_ready()
                  and self.node.count_publishers(ARM_ACTION+'/_action/status') == 1, 'actions')
        self.wait(lambda: self.node.count_publishers('/monitored_planning_scene') == 1,
                  'MoveIt scene')
        assert not self.state.enabled and not self.ids
        # 自碰撞与超限仅调用只读服务。碰撞姿态来自离线状态采样。
        bad = self.joint('observe')
        bad.joints.position = [0.]*6
        self.plan(bad, 'ALREADY_THERE')
        bad.joints.position = [8.]*6
        self.plan(bad, 'JOINT_LIMIT')
        bad.joints.position = list(reversed([-.96, -.88, 1.55, .85, -.47, -.02]))
        self.plan(bad, 'GOAL_COLLISION')
        bad = self.pose('observe')
        bad.tcp.header.frame_id = 'missing'
        self.plan(bad, 'INVALID_FRAME')
        bad = self.pose('observe')
        bad.tcp.pose.position.x = 4.
        self.plan(bad, 'NO_VALID_IK')
        # 对齐 TCP 位置，将姿态绕工具自身 X 旋转 0.30 rad。
        rotated = self.tcp('observe')
        rotated[:3, :3] = rotated[:3, :3] @ Rotation.from_rotvec([.3, 0., 0.]).as_matrix()
        self.plan(PlanArm.Goal(operation='pose', tcp=pose_message(rotated)))
        uid, detail = self.plan(self.joint('stowed'))
        assert not self.execute(uid).accepted
        assert self.plan(PlanArm.Goal(operation='inspect'))[0] == uid
        assert not self.ids and max(abs(x) for x in detail['start']) < .001
        self.enable(True)
        self.run_plan('stowed', uid, detail)

    def stale_and_cancel(self):
        stale, _ = self.plan(self.joint('observe'))
        old = self.get(self.send('observe'))
        assert old.accepted and not self.execute(stale).accepted
        assert self.get(old.get_result_async(), 18).result.stop_confirmed
        before = self.ids.copy()
        assert not self.execute(stale).accepted and self.ids == before
        self.plan(self.joint('pre_grasp'))
        h = self.get(self.planning.send_goal_async(self.pose('pre_grasp')))
        assert h.accepted
        assert self.get(h.cancel_goal_async()).goals_canceling
        assert self.get(h.get_result_async()).status == 5
        self.plan(PlanArm.Goal(operation='inspect'), 'NO_PLAN')
        assert before == self.ids

    def interrupt_plan(self, name, disable):
        uid, _ = self.plan(self.joint(name))
        h = self.execute(uid)
        assert h.accepted
        f = h.get_result_async()
        self.wait(lambda: self.state.execution_state == 'MOVING', 'MOVING')
        assert not self.get(self.send('observe')).accepted
        assert not self.get(self.send(.03)).accepted
        self.wait(lambda: max(abs(self.joints[-1].velocity[self.joints[-1].name.index(k)])
                              for k in ARM) > .15, 'actual velocity', 6)
        assert not f.done()
        begin = time.monotonic()
        if disable:
            self.enable(False)
        else:
            assert self.get(h.cancel_goal_async()).goals_canceling
        ack = time.monotonic()
        reply = self.get(f)
        print('stop', uid, disable, ack-begin, time.monotonic()-begin, reply, flush=True)
        assert reply.status == (6 if disable else 5) and reply.result.stop_confirmed
        assert reply.result.code == ('DISABLED' if disable else 'CANCELED')
        report = json.loads(reply.result.message)
        assert report['first_cause'] == reply.result.code and report['controller_status'] == 5
        assert bytes.fromhex(report['controller_id']) in self.ids
        self.wait(lambda: self.state.execution_state == 'IDLE' and not self.state.enabled, 'disabled')
        self.enable(True)
        assert not self.execute(uid).accepted


def test_moveit(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(104 + os.getpid() % 6))
    monkeypatch.setenv('GZ_PARTITION', 'moveit_' + uuid.uuid4().hex)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
    existing = subprocess.run(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '2'],
                              capture_output=True, text=True, check=True, timeout=10)
    assert not existing.stdout.strip(), '域已占用'
    topics = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True,
                            check=True, timeout=10)
    assert not topics.stdout.strip(), 'Gazebo 分区已占用'
    log = tmp_path / 'moveit.log'
    cmd = ['ros2', 'launch', 'embodied_bringup', 'bringup.launch.py',
           'world:=empty_world', 'use_moveit:=true', 'use_sensors:=false']
    with process(cmd, log, planning=True):
        rclpy.init()
        trial = Bench()
        try:
            trial.ready(enable=False)
            trial.preview_checks()
            trial.stale_and_cancel()
            # 九次独立位姿请求。顺序变化确保同一目标从不同起点到达。
            for name in ('stowed', 'pre_grasp', 'observe', 'pre_grasp', 'stowed',
                         'observe', 'stowed', 'observe', 'pre_grasp'):
                uid, detail = trial.plan(trial.pose(name))
                assert detail['ik_code'] == 1
                trial.run_plan(name, uid, detail)
            trial.interrupt_plan('stowed', False)
            trial.interrupt_plan('observe', True)
            trial.enable(False)
        finally:
            trial.close()
            rclpy.try_shutdown()
    text = log.read_text()
    assert 'geometric::RRTConnect' in text and 'kdl_kinematics_plugin' in text
    assert text.count('预览与下发轨迹逐字段一致') == 12
    # 十次成功、两次中断及一次旧预设。只读预览和各类拒绝均不得增加 JTC 收件数。
    assert text.count('[arm_controller]: Received new action goal') == 13
    assert text.count('下游取消应答 accepted=True') == text.count('下游终态 status=5') == 2
