"""仅由测试启动自己的世界。实体位姿、机器人关节、TF 分开采集，按源时刻对账。"""
from collections import Counter, deque
import os
from tempfile import NamedTemporaryFile
import subprocess
import time
import uuid
from xml.etree import ElementTree as ET

from action_msgs.msg import GoalStatus as S
from embodied_control.manager import ARM, FINGERS
from embodied_interfaces.action import MoveToPreset, SetGripperWidth
from embodied_interfaces.msg import RobotState
from embodied_tools.arm_state import tf_pose
from embodied_tools.kinematics import BASE, TCP, Model, errors, matrix, sample
from embodied_tools.preset import PRESETS
from embodied_tools.sensor_checks import depth_view
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as Transport
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

from test_arm_geometry import test_clearance as check_paths
from test_scenes import process

# 静止时远低于半个指宽，运动时只统计，避免将采样不同步解释为结构误差。
STATIC_LIMITS = [5., 1., 5., 1., 3.]  # A-B mm/deg、A-C mm/deg、开口 mm
SYNC_NS = 10_000_000  # 至多一个 100 Hz 关节周期


def physical_pose(p):
    v, q = p.position, p.orientation
    return matrix([v.x, v.y, v.z], Rotation.from_quat([q.x, q.y, q.z, q.w]))


def physical_geometry(xml: str):
    # 独立解析固定关节合并后的碰撞体。底座用圆柱底面，指垫取盒内侧中心。
    with NamedTemporaryFile(mode='w', suffix='.urdf') as path:
        path.write(xml)
        path.flush()
        output = subprocess.run(['gz', 'sdf', '-p', path.name], text=True,
                                capture_output=True, timeout=12, check=True)
    root = ET.fromstring(output.stdout)
    body = next(c for c in root.findall('model/link/collision')
                if 'arm_base_link_collision' in c.get('name'))
    base = np.eye(4)
    base[:3, 3] = np.fromstring(body.findtext('pose'), sep=' ')[:3]
    base[2, 3] -= float(body.findtext('geometry/cylinder/length')) / 2
    pads = []
    for side, sign in [('left', 1), ('right', -1)]:
        c = root.find(f"model/link[@name='{side}_finger_link']/collision")
        center = np.fromstring(c.findtext('pose'), sep=' ')
        assert not center[3:].any()
        center[1] -= sign * float(c.findtext('geometry/box/size').split()[1]) / 2
        pads.append(np.r_[center[:3], 1.])
    return base, pads


class Trial:
    def __init__(self, world):
        self.node = n = rclpy.create_node('arm_trial')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, n)
        self.gz = Transport()
        self.topic = '/world/' + world + '/pose/info'
        self.world = world
        self.state = self.xml = None
        self.joints, self.poses = deque(maxlen=1000), deque(maxlen=500)
        self.images = {}
        assert self.gz.subscribe(Pose_V, self.topic, self.physics)
        n.create_subscription(String, '/robot_description', lambda m: setattr(self, 'xml', m.data),
                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        n.create_subscription(RobotState, '/robot/state', lambda m: setattr(self, 'state', m), 5)
        n.create_subscription(JointState, '/joint_states', lambda m: self.joints.append(m), 10)
        self.arm = ActionClient(n, MoveToPreset, '/robot/move_to_preset')
        self.grip = ActionClient(n, SetGripperWidth, '/robot/set_gripper_width')
        self.permit = n.create_client(SetBool, '/robot/set_enabled')

    def physics(self, msg):
        links = {p.name: p for p in msg.pose}
        names = ('embodied_bot', 'left_finger_link', 'right_finger_link', 'arm_link_6')
        if all(k in links for k in names):
            t = msg.header.stamp
            self.poses.append((t.sec * 10**9 + t.nsec, [links[k] for k in names]))

    def wait(self, condition, label, limit=35):
        until = time.monotonic() + limit
        while not condition():
            assert time.monotonic() < until, (label, self.state and self.state.reason)
            rclpy.spin_once(self.node, timeout_sec=.03)

    def get(self, future, timeout=8):
        self.wait(future.done, 'ROS response', timeout)
        return future.result()

    def enable(self, value):
        assert self.get(self.permit.call_async(SetBool.Request(data=value))).success
        self.wait(lambda: self.state.enabled == value, 'permit')

    def ready(self, enable=True):
        self.wait(lambda: self.xml and self.poses and self.joints and self.state and
                  self.state.reason == 'DISABLED' and self.arm.server_is_ready()
                  and self.grip.server_is_ready() and self.permit.service_is_ready(), 'ready', 65)
        assert not self.state.enabled and self.state.controllers_ready and self.state.base_stopped
        assert self.node.count_publishers('/joint_states') == self.node.count_publishers('/clock') == 1
        self.model = Model(self.xml)
        self.base, self.pads = physical_geometry(self.xml)
        self.start = physical_pose(self.poses[-1][1][0])
        assert np.linalg.norm(self.start[:3, 3]) < .005
        if enable:
            self.enable(True)

    def send(self, target):
        if isinstance(target, str):
            return self.arm.send_goal_async(MoveToPreset.Goal(preset_name=target))
        return self.grip.send_goal_async(SetGripperWidth.Goal(width_m=target))

    def motion(self, target):
        self.wait(lambda: self.state.reason == 'READY', '已启用且稳定', 5)
        self.poses.clear()
        self.joints.clear()
        handle = self.get(self.send(target))
        assert handle.accepted, (target, self.state.reason)
        reply = self.get(handle.get_result_async(), 30)
        assert reply.status == S.STATUS_SUCCEEDED and reply.result.stop_confirmed, reply
        self.measure(target, moving=True)
        self.poses.clear()
        self.joints.clear()
        self.wait(lambda: len(self.joints) >= 60, 'stable observations')
        self.measure(target, moving=False)

    def measure(self, target, moving):
        poses = list(self.poses)
        stamps = np.array([t for t, _ in poses])
        rows, skipped = [], Counter()
        for j in self.joints:
            when = Time.from_msg(j.header.stamp)
            t = when.nanoseconds
            velocities = dict(zip(j.name, j.velocity))
            if moving and max(abs(velocities[k]) for k in ARM + FINGERS) < .001:
                skipped['stationary'] += 1
                continue
            if not self.tf.can_transform(BASE, TCP, when):
                skipped['tf'] += 1
                continue
            if not poses or min(abs(stamps - t)) > SYNC_NS:
                skipped['sync'] += 1
                continue
            stamp, links = poses[np.argmin(abs(stamps - t))]
            q = sample(j.name, j.position, t * 1.e-9, t * 1.e-9)
            a, width, shift = self.model.read(q)
            match = self.tf.lookup_transform(BASE, TCP, when)
            assert Time.from_msg(match.header.stamp).nanoseconds == t
            b = tf_pose(match.transform)
            # SceneBroadcaster 给模型世界位姿及其内部 Link 相对位姿。先还原世界点。
            body, left, right, wrist = map(physical_pose, links)
            inv = np.linalg.inv(body @ self.base)
            l, r = [(inv @ body @ finger @ pad)[:3] for finger, pad in zip((left, right), self.pads)]
            c = inv @ body @ wrist
            c[:3, 3] = (l + r) / 2
            gap = (l - r) @ c[:3, 1]  # 闭合时直接取刚体方向，不归一化近零向量
            ab, ac = errors(a, b), errors(a, c)
            rows.append([ab[0]*1000, np.degrees(ab[1]), ac[0]*1000, np.degrees(ac[1]),
                         abs(gap-width)*1000, abs(stamp-t)/1.e6, errors(body, self.start)[0]*1000,
                         shift*1000, t*1.e-9])
            if not moving:
                if isinstance(target, str):
                    assert max(abs(q[k]-x) for k, x in zip(ARM, PRESETS[target])) < .03
                else:
                    assert abs(gap-target) < .003
                injected = a.copy()
                injected[:3, 3] += .01 * a[:3, 0]
                assert errors(injected, c)[0] > .005
        print(self.world, target, 'dynamic' if moving else 'static', 'n', len(rows), skipped, flush=True)
        assert len(rows) >= (3 if moving else 20)
        peak = np.max(rows, axis=0)
        print('columns: AB_mm AB_deg AC_mm AC_deg gap_error_mm dt_ms drift_mm shift_mm stamp_s')
        print('mean', np.mean(rows, axis=0), 'max', peak, 'xyz', a[:3, 3], 'gap', gap,
              'q_error', max(abs(q[k]-x) for k, x in zip(ARM, PRESETS[target]))
              if isinstance(target, str) else '-', flush=True)
        assert peak[6] < 5.
        if not moving:
            assert np.all(peak[:5] < STATIC_LIMITS)

    def view(self):
        # 两路图像按同一源时间配对。观察位只检查固定桌面区域的实际颜色与光轴深度。
        def receive(m):
            assert m.header.frame_id == 'wrist_optical_frame'
            ts = Time.from_msg(m.header.stamp).nanoseconds
            self.images.setdefault(ts, {})[m.encoding] = m
            if len(self.images) > 5:
                del self.images[min(self.images)]

        subs = [self.node.create_subscription(Image, key, receive, 5) for key in
                ('/camera/image_raw', '/camera/depth/image_raw')]
        try:
            self.wait(lambda: any(len(v) == 2 for v in self.images.values()), 'RGB-D', 8)
            pair = next(v for v in self.images.values() if len(v) == 2)
            image = pair['rgb8']
            rgb = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, 3)
            z = depth_view(pair['32FC1'])
            # 工作台上 60 mm 方块顶面中心投影，检查邻域和真实测距，避免以颜色单独判定。
            q = dict(zip(ARM, PRESETS['observe']))
            camera = self.model.pose(q, 'wrist_optical_frame', 'base_footprint')
            point = np.linalg.inv(camera) @ [.48, .10, .38, 1.]
            uv = np.rint([320, 240] + point[:2] * 554.256 / point[2]).astype(int)
            u, v = uv
            print('cube', uv, point, rgb[v, u], z[v, u], flush=True)
            assert 5 <= u < 635 and 5 <= v < 475
            assert abs(np.median(z[v-5:v+6, u-5:u+6]) - point[2]) < .015
            # 材质 diffuse 是线性光强，RGB8 是显示编码。先解码 sRGB，再比较整块区域。
            patch = rgb[v-5:v+6, u-5:u+6].astype(float) / 255
            linear = np.where(patch <= .04045, patch / 12.92, ((patch + .055) / 1.055)**2.4)
            assert np.all(linear[:, :, 0] > 2 * linear[:, :, 1])
        finally:
            for sub in subs:
                self.node.destroy_subscription(sub)

    def interrupt(self, target, disable=False):
        self.wait(lambda: self.state.reason == 'READY', 'ready for cancel')
        h = self.get(self.send(target))
        assert h.accepted
        result = h.get_result_async()
        self.wait(lambda: self.state.execution_state == 'MOVING', 'in motion')
        other = .03 if isinstance(target, str) else 'observe'
        assert not self.get(self.send(other)).accepted
        # 要求观测到真实位移且仍在运动中，不把已结束的请求当作取消成功。
        key = ARM[1] if isinstance(target, str) else FINGERS[0]
        self.wait(lambda: abs(self.joints[-1].velocity[self.joints[-1].name.index(key)]) >
                  (.15 if isinstance(target, str) else .01), 'actual velocity', 6)
        assert not result.done()
        start = time.monotonic()
        if disable:
            self.enable(False)
        else:
            assert any(item.goal_id == h.goal_id
                       for item in self.get(h.cancel_goal_async()).goals_canceling)
        ack = time.monotonic()
        response = self.get(result)
        print('stop', bytes(h.goal_id.uuid).hex(), target, disable, ack - start,
              time.monotonic() - start, response, flush=True)
        assert response.status == (S.STATUS_ABORTED if disable else S.STATUS_CANCELED)
        assert response.result.code == ('DISABLED' if disable else 'CANCELED')
        assert response.result.stop_confirmed
        self.wait(lambda: self.state.reason == 'DISABLED', 'locked after interruption')
        assert not self.get(self.send(other)).accepted
        self.enable(True)

    def close(self):
        self.gz.unsubscribe(self.topic)
        self.node.destroy_node()


def test_arm_lab(tmp_path, monkeypatch):
    check_paths()
    for index, world in enumerate(('empty_world', 'manipulation_lab')):
        monkeypatch.setenv('ROS_DOMAIN_ID', str(200 + (os.getpid() + index) % 20))
        monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
        monkeypatch.setenv('GZ_PARTITION', 'arm_' + uuid.uuid4().hex)
        existing = subprocess.run(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '2'],
                                  capture_output=True, text=True, check=True, timeout=10)
        assert not existing.stdout.strip(), '测试域已有节点，拒绝启动和运动'
        cmd = ['ros2', 'launch', 'embodied_bringup', 'bringup.launch.py',
               'world:=' + world, 'arm_lab:=true']
        with process(cmd, tmp_path / (world + '.log')):
            rclpy.init()
            trial = Trial(world)
            try:
                trial.ready()
                assert not trial.get(trial.send(.081)).accepted
                if index:
                    assert not trial.get(trial.send('ready')).accepted
                trial.motion('stowed')
                trial.motion('observe')
                if index:
                    trial.view()
                trial.motion('pre_grasp')
                trial.motion('stowed')
                for target in (.06, .03, 0., .06):
                    trial.motion(target)
                if not index:
                    trial.interrupt('observe')
                    trial.motion('stowed')
                    trial.interrupt(0.)
                    trial.interrupt('observe', disable=True)
                    trial.motion('stowed')
                trial.enable(False)
            finally:
                trial.close()
                rclpy.try_shutdown()
        if not index:
            # 除了上游停止确认，还必须有对应控制器接受取消且进入 CANCELED 的证据。
            log = (tmp_path / (world + '.log')).read_text().splitlines()
            stopped = [line.split('[robot_api]: ')[1].split()[0] for line in log
                       if '[robot_api]: ' in line and ' 停止 ' in line]
            assert len(stopped) == 3
            for uid in stopped:
                records = [line for line in log if uid in line]
                assert any('下游取消应答 accepted=True' in line for line in records), records
                assert any('下游终态 status=5' in line for line in records), records
