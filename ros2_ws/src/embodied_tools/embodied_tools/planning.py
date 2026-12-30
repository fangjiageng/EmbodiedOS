"""MoveIt 只读服务及一次性预览。所有调用均在 robot_api 的单线程执行器上异步推进。"""
from collections import deque
from copy import deepcopy
from dataclasses import dataclass
import json
import time
import uuid
from xml.etree import ElementTree as ET

from embodied_control.manager import ARM, FINGERS, JOINTS
from embodied_interfaces.action import PlanArm
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import (Constraints, DisplayTrajectory, JointConstraint, PlanningScene,
                             PlanningSceneComponents,
                             RobotState, RobotTrajectory)
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetPositionIK, GetStateValidity
import numpy as np
from rcl_interfaces.msg import ParameterEvent
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_parameter_events
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory

from .api_inputs import positive
from .arm_state import tf_pose
from .kinematics import BASE, FLANGE, TCP, Model, sample
from .planned_path import (ACCELERATION_SCALE, CONFIG, MIN_HEIGHT, Geometry, Path,
                           VELOCITY_SCALE, check_start,
                           error_pair, goal_matrix, ordered, pose_list)
from .system_health_monitor import seconds
from .tf_common import parameter


# 连初次规划也只接受安装的 SRDF 所声明的接触对，不能信任外部放宽过的场景。
CONTACTS = {frozenset((pair.get('link1'), pair.get('link2')))
            for pair in ET.parse(CONFIG / 'embodied_bot.srdf').findall('disable_collisions')}


def request_scene() -> GetPlanningScene.Request:
    c = PlanningSceneComponents
    flags = (c.SCENE_SETTINGS | c.ROBOT_STATE | c.ROBOT_STATE_ATTACHED_OBJECTS |
             c.WORLD_OBJECT_GEOMETRY | c.OCTOMAP | c.ALLOWED_COLLISION_MATRIX |
             c.LINK_PADDING_AND_SCALING)
    return GetPlanningScene.Request(components=c(components=flags))


def scene_signature(scene, state, lab=False, payload=None) -> PlanningScene:
    # 逐关节核对 move_group 内部状态。碰撞矩阵、几何和附着物在执行前必须保持一致。
    msg = scene.robot_state.joint_state
    current = dict(zip(msg.name, msg.position, strict=True))
    if scene.robot_model_name != 'embodied_bot' or msg.header.frame_id != 'base_footprint':
        raise ValueError('WRONG_ROBOT_MODEL')
    if (not lab and scene.world.collision_objects) or scene.world.octomap.octomap.data or (
            scene.robot_state.attached_collision_objects and payload is None):
        raise ValueError('UNSUPPORTED_SCENE')
    matrix = scene.allowed_collision_matrix
    allowed = {frozenset((a, b)) for a, row in zip(matrix.entry_names, matrix.entry_values, strict=True)
               for b, enabled in zip(matrix.entry_names, row.enabled, strict=True) if enabled}
    expected = CONTACTS
    if payload:
        from .payload import TOUCH
        payload.verify(payload.phase, scene)
        if payload.phase == 'touch':
            expected = CONTACTS | {frozenset(('cube', k)) for k in TOUCH}
    if (len(set(matrix.entry_names)) != len(matrix.entry_names)
            or matrix.default_entry_names or allowed != expected or
            any(x.scale != 1. for x in scene.link_scale) or any(x.padding for x in scene.link_padding)):
        raise ValueError('COLLISION_POLICY_CHANGED')
    if set(current) != set(JOINTS) or len(msg.name) != len(JOINTS):
        raise ValueError('INCOMPLETE_MOVEIT_STATE')
    if state is not None:
        check_start(state, current, [state[k] for k in ARM], 0.)
    if lab:
        return scene
    scene.robot_state = RobotState()
    scene.world.octomap.header.stamp = Time().to_msg()
    # CDR 对齐填充字节不稳定，比较 ROS 消息的全部业务字段。
    return scene


def robot_state(q: dict) -> RobotState:
    return RobotState(joint_state=JointState(name=list(JOINTS), position=[q[k] for k in JOINTS]))


def pose_message(pose) -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = BASE
    p, o = msg.pose.position, msg.pose.orientation
    p.x, p.y, p.z, o.x, o.y, o.z, o.w = pose_list(pose)
    return msg


def base_pose(state) -> np.ndarray:
    p = state.odometry.pose.pose
    return np.array([p.position.x, p.position.y, p.orientation.z])


@dataclass
class Preview:
    uid: str
    expires: float
    start: dict
    base: np.ndarray
    goal: np.ndarray
    path: Path
    scene: PlanningScene
    original: JointTrajectory
    summary: dict


class Planner:
    lab = None

    def __init__(self, api):
        self.api = api
        self.ttl = positive(api, 'plan_ttl_s', 120., 300.)
        self.recent = deque(maxlen=8)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, api)
        self.geometry = self.preview = self.pending = self.active = None
        self.discarded = ('', '')
        self.busy = False
        self.epoch = self.deadline = 0
        self.cause = ''
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        api.create_subscription(String, '/robot_description', self.model, latched)
        api.create_subscription(ParameterEvent, '/parameter_events', self.parameters,
                                qos_profile_parameter_events)
        self.display = api.create_publisher(DisplayTrajectory, '/robot/preview', latched)
        self.target = api.create_publisher(PoseStamped, '/robot/tcp_goal', latched)
        self.ik = api.create_client(GetPositionIK, '/compute_ik')
        self.validity = api.create_client(GetStateValidity, '/check_state_validity')
        self.ompl = api.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.scene = api.create_client(GetPlanningScene, '/get_planning_scene')
        if parameter(api, 'scene_lab', False):
            from .scene_manager import Manager
            self.lab = Manager(self)
        self.server = ActionServer(api, PlanArm, '/robot/plan_arm', self.plan,
                                   goal_callback=self.reserve, cancel_callback=self.cancel)

    request_scene = staticmethod(request_scene)

    def signature(self, msg, state, syncing=False):
        if self.lab and not syncing:
            self.lab.verify(msg)
        payload = self.lab.pick.payload if self.lab and self.lab.pick else None
        return scene_signature(msg, state, self.lab is not None, payload)

    def check_one(self, msg: PlanningScene, q: dict) -> None:
        self.copy.apply(msg)
        hit = self.copy.check(q, [[q[k] for k in ARM]], [0.])
        if 'index' in hit:
            raise ValueError('LAYOUT_COLLISION '+str(hit))

    def review(self, scene, path, q, step):
        from .scene_path import review
        j = self.api.inputs.obs.joints
        velocity = [j.velocity[j.name.index(k)] for k in ARM]
        return self.lab.worker.submit(review, self.xml, scene, path, q, velocity, step)

    def checked(self, result, path: Path) -> dict:
        path.min_height, hit = result
        if 'index' in hit:
            raise ValueError(f'PATH_COLLISION v{self.lab.revision} {hit}')
        return hit

    def parameters(self, event) -> None:
        if event.node in ('/move_group', '/robot_state_publisher', '/arm_controller'):
            self.invalidate('CONFIG_CHANGED')

    def model(self, msg) -> None:
        self.invalidate('MODEL_CHANGED')
        if self.lab:
            self.lab.lost('MODEL_CHANGED')
        self.geometry = Geometry(Model(msg.data))
        if self.lab:
            from .scene_path import Copy, warmup
            self.xml = msg.data
            self.copy = Copy(msg.data)
            # 在控制器就绪前启动工作进程并加载同一模型，避免首次预览阻塞发现。
            self.lab.warmup = self.lab.worker.submit(warmup, msg.data)

    def drop_preview(self, reason: str) -> None:
        if getattr(self, 'preview', None):
            self.discarded = self.preview.uid, reason
        self.preview = None

    def invalidate(self, cause: str) -> None:
        self.drop_preview(cause)
        self.epoch += 1
        if self.busy and not self.cause:
            self.cause = cause
        if cause == 'CLOCK_RESET':
            self.recent.clear()
            self.tf.clear()

    def reserve(self, request):
        if self.busy or self.api.task or self.api.closing or (self.lab and self.lab.pick):
            return GoalResponse.REJECT
        self.busy = True
        self.cause = ''
        self.deadline = time.monotonic() + 12.
        if request.operation != 'inspect':
            self.preview = None
        return GoalResponse.ACCEPT

    def cancel(self, handle):
        if not self.busy or (self.active and handle.goal_id != self.active.goal_id):
            return CancelResponse.REJECT
        self.invalidate('CANCELED')
        return CancelResponse.ACCEPT

    def tick(self, wall: float) -> None:
        # ROS 服务本身没有取消协议。移除本地等待并使本轮失效，迟到结果不会发布或入库。
        obs = self.api.inputs.obs
        if obs and obs.joints_valid and (not self.recent or self.recent[-1] is not obs.joints):
            self.recent.append(obs.joints)
        if self.lab:
            self.lab.tick(wall)
        if self.preview and wall >= self.preview.expires:
            self.drop_preview('PLAN_EXPIRED')
        if self.busy and wall >= self.deadline:
            self.invalidate('SCENE_TIMEOUT' if self.lab and self.lab.writing else 'PLAN_TIMEOUT')
        if self.cause and self.pending:
            client, future = self.pending
            if not future.done():
                client.remove_pending_request(future)
                future.set_exception(ValueError(self.cause))

    async def call(self, client, request):
        if self.cause:
            raise ValueError(self.cause)
        if not client.service_is_ready():
            raise ValueError('SERVICE_UNAVAILABLE ' + client.srv_name)
        future = client.call_async(request)
        self.pending = client, future
        try:
            result = await future
        finally:
            self.pending = None
        if self.cause or time.monotonic() >= self.deadline:
            raise ValueError(self.cause or 'PLAN_TIMEOUT')
        return result

    def snapshot(self):
        api = self.api
        state, fault = api.conditions(time.monotonic())
        if (fault or api.sim.lab != bool(self.lab)
                or not api.sim.profile or not self.geometry):
            raise ValueError(fault or 'WRONG_PLANNING_WORLD')
        if not api.inputs.arm.ready or not api.inputs.grip.ready:
            raise ValueError('NOT_STABLE')
        if api.count_publishers('/joint_states') != 1 or api.count_publishers('/clock') != 1:
            raise ValueError('SOURCE_CONFLICT')
        j = state.joints
        q = sample(j.name, j.position, seconds(j.header.stamp), api.inputs.clock.stamp)
        if set(q) != set(JOINTS):
            raise ValueError('INCOMPLETE_STATE')
        self.geometry.check([q[k] for k in ARM])
        # 首点前 0.25 s 预留给控制器插值。起始速度另收紧，避免小位差叠加残速。
        if any(abs(j.velocity[j.name.index(k)]) > .02 for k in ARM):
            raise ValueError('START_VELOCITY')
        self.verify_tf()
        return q, base_pose(state), seconds(j.header.stamp)

    def verify_tf(self) -> None:
        api = self.api
        # RSP 可能尚未广播最新一帧。只用近 120 ms 内有同戳 TF 的完整实测帧做交叉验证，
        # 计划和起点比较仍使用最新关节，绝不对任意时刻取 latest TF。
        for old in reversed(self.recent):
            t = seconds(old.header.stamp)
            if not -.05 <= api.inputs.clock.stamp-t <= .12:
                continue
            stamp = Time.from_msg(old.header.stamp)
            if self.tf.can_transform(BASE, TCP, stamp):
                paired = sample(old.name, old.position, t, api.inputs.clock.stamp)
                measured = tf_pose(self.tf.lookup_transform(BASE, TCP, stamp).transform)
                check_tcp(self.geometry.model.pose(paired), measured, 'TF_MISMATCH')
                return
        raise ValueError('TF_UNAVAILABLE')

    def verify(self, plan: Preview) -> None:
        if time.monotonic() >= plan.expires or self.epoch != plan.summary['epoch']:
            raise ValueError('PLAN_EXPIRED')
        q, base, _ = self.snapshot()
        check_start(plan.start, q, plan.path.message.points[0].positions, np.linalg.norm(base-plan.base))
        if self.lab:
            self.lab.require()
            if (plan.summary['session'], plan.summary['revision']) != (
                    self.lab.session, self.lab.revision):
                raise ValueError('SCENE_VERSION_CHANGED')
        if plan.path.message != plan.original:
            raise ValueError('PLAN_CHANGED')

    async def collision(self, q: dict, stage: str) -> None:
        # 空组检查整机，包含夹爪、车轮、底盘以及固定传感器碰撞体。
        req = GetStateValidity.Request(robot_state=robot_state(q))
        result = await self.call(self.validity, req)
        if not result.valid:
            pairs = [(c.contact_body_1, c.contact_body_2) for c in result.contacts]
            raise ValueError(stage + '_COLLISION ' + str(pairs))

    async def inverse(self, q: dict, goal, summary):
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name, ik.ik_link_name = 'arm', FLANGE
        ik.robot_state = robot_state(q)
        ik.avoid_collisions = True
        ik.pose_stamped = pose_message(self.geometry.flange(goal))
        ik.timeout.sec = 1
        result = await self.call(self.ik, req)
        summary['ik_code'] = result.error_code.val
        if result.error_code.val != 1:
            raise ValueError('NO_VALID_IK')
        joints = result.solution.joint_state
        solved = dict(zip(joints.name, joints.position, strict=True))
        if len(solved) != len(joints.name) or not set(ARM) <= solved.keys():
            raise ValueError('IK_JOINTS')
        target = np.array([solved[k] for k in ARM])
        self.geometry.check(target)
        summary['ik_error'] = check_tcp(goal, self.geometry.model.pose(solved), 'IK_FK_MISMATCH')
        return target

    async def compute(self, req, summary) -> Preview:
        start, base, stamp = self.snapshot()
        geometry = self.geometry
        summary.update(start=[start[k] for k in ARM], start_s=stamp, group='arm',
                       solver_tip=FLANGE, tcp=TCP, frame=BASE, planning_frame='base_footprint',
                       joints=list(ARM), planner='ompl/arm[RRTConnect]', epoch=self.epoch,
                       tool=pose_list(geometry.tool), width_m=sum(start[k] for k in FINGERS))
        if self.lab:
            self.lab.require()
            summary.update(session=self.lab.session, revision=self.lab.revision)
        scene = self.signature((await self.call(self.scene, request_scene())).scene, start)
        await self.collision(start, 'START')
        if req.operation == 'pose':
            goal = goal_matrix(req.tcp, self.api.inputs.clock.stamp)
            summary['goal'] = pose_list(goal)
            mm, deg = error_pair(goal, geometry.model.pose(start))
            if mm <= .01 and deg <= .001:
                raise ValueError('ALREADY_THERE')
            self.active.publish_feedback(PlanArm.Feedback(stage='IK'))
            target = await self.inverse(start, goal, summary)
        elif req.operation == 'joint':
            target = ordered(req.joints.name, req.joints.position)
            geometry.check(target)
            goal = geometry.model.pose(dict(zip(ARM, target)))
        else:
            raise ValueError('INVALID_OPERATION')
        summary.update(goal=pose_list(goal), target=target.tolist())
        if max(abs(target-summary['start'])) <= 1.e-4:
            raise ValueError('ALREADY_THERE')
        await self.collision({**start, **dict(zip(ARM, target))}, 'GOAL')
        # OMPL 的路径简化可能切过窄角。只在预览阶段、同一快照下丢弃不合格
        # 候选并有限重搜，记录每个失败。不重试下发，运动中绝不自动改路。
        rejected = summary['rejected_candidates'] = []
        for attempt in range(3 if self.lab else 1):
            try:
                return await self.candidate(summary, start, base, goal, target, scene)
            except ValueError as exc:
                if not self.lab or not str(exc).startswith('PATH_COLLISION'):
                    raise
                rejected.append(str(exc))
                if attempt == 2:
                    raise
                self.signature((await self.call(self.scene, request_scene())).scene, start)
                current, actual, _ = self.snapshot()
                check_start(start, current, summary['start'], np.linalg.norm(actual-base))

    async def candidate(self, summary, start, base, goal, target, scene) -> Preview:
        geometry = self.geometry
        self.active.publish_feedback(PlanArm.Feedback(stage='OMPL'))
        request = GetMotionPlan.Request()
        p = request.motion_plan_request
        p.group_name, p.pipeline_id, p.planner_id = 'arm', 'ompl', 'RRTConnect'
        p.allowed_planning_time, p.num_planning_attempts = 2., 2
        p.max_velocity_scaling_factor = VELOCITY_SCALE
        p.max_acceleration_scaling_factor = ACCELERATION_SCALE
        bounds = p.workspace_parameters
        bounds.header.frame_id = 'base_footprint'
        bounds.min_corner.x = bounds.min_corner.y = bounds.min_corner.z = -1.
        bounds.max_corner.x = bounds.max_corner.y = bounds.max_corner.z = 1.
        p.start_state = robot_state(start)
        p.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=k, position=float(x), weight=1.,
                            tolerance_above=1.e-5, tolerance_below=1.e-5)
            for k, x in zip(ARM, target)])]
        response = (await self.call(self.ompl, request)).motion_plan_response
        summary.update(moveit_code=response.error_code.val, planning_s=response.planning_time)
        if response.error_code.val != 1:
            timed_out = response.error_code.val == response.error_code.TIMED_OUT
            code = 'OMPL_TIMEOUT' if timed_out else 'OMPL_FAILED'
            raise ValueError(code + ' ' + response.error_code.message)
        if response.trajectory.multi_dof_joint_trajectory.points:
            raise ValueError('INVALID_GROUP')
        self.active.publish_feedback(PlanArm.Feedback(stage='CHECKING'))
        path = geometry.retime(response.trajectory.joint_trajectory, start, target)
        end = list(path.message.points[-1].positions)
        summary.update(end=end, points=len(path.message.points), duration_s=path.duration,
                       samples=len(path.samples),
                       raw_points=len(response.trajectory.joint_trajectory.points))
        summary['end_error'] = check_tcp(goal, geometry.model.pose(dict(zip(ARM, end))), 'END_FK')
        if self.lab:
            from .scene_path import STEP_S
            job = self.review(scene, path, start, STEP_S)
            summary['collision_check'] = self.checked(await self.lab.wait(job), path)
            self.signature((await self.call(self.scene, request_scene())).scene, start)
        else:
            for values in path.samples:
                state = {**start, **dict(zip(ARM, values))}
                path.min_height = min(path.min_height, geometry.height(state))
                if path.min_height < MIN_HEIGHT:
                    raise ValueError('GROUND_CLEARANCE')
                await self.collision(state, 'PATH')
        summary['min_height_m'] = path.min_height
        return Preview(uuid.uuid4().hex, time.monotonic()+self.ttl, start, base, goal, path,
                       scene, deepcopy(path.message), summary)

    async def plan(self, handle):
        self.active = handle
        detail = {}
        started = time.monotonic()
        try:
            if handle.request.operation == 'inspect':
                plan = self.preview
                if not plan:
                    raise ValueError('NO_PLAN')
            else:
                plan = await self.compute(handle.request, detail)
                detail['total_wall_s'] = time.monotonic()-started
            if self.cause or handle.is_cancel_requested:
                raise ValueError(self.cause or 'CANCELED')
            self.verify(plan)
            self.preview = plan
            self.target.publish(pose_message(plan.goal))
            self.display.publish(DisplayTrajectory(
                model_id='embodied_bot', trajectory_start=robot_state(plan.start),
                trajectory=[RobotTrajectory(joint_trajectory=plan.path.message)]))
            handle.succeed()
            return PlanArm.Result(code='OK', plan_id=plan.uid, detail=json.dumps(
                dict(plan.summary, remaining_s=plan.expires-time.monotonic())))
        except (ValueError, RuntimeError) as exc:
            self.preview = None
            self.api.get_logger().warning(f'规划未完成 {exc}')
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            return PlanArm.Result(code=str(exc), detail=json.dumps(detail))
        finally:
            self.busy = False
            self.active = None


def check_tcp(goal, actual, reason: str) -> list:
    err = error_pair(goal, actual)
    if not (err[0] <= 5. and err[1] <= 1.):
        raise ValueError(reason + str(err))
    return err
