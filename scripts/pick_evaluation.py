"""独立物理观测。只订阅 Gazebo，不创建 ROS 节点，不向运行中的任务提供结果。"""
import gzip
import json
from pathlib import Path
import signal
import sys
import threading

from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
import numpy as np
from scipy.spatial.transform import Rotation

from embodied_tools.kinematics import errors, matrix
from embodied_tools.pick_path import Recipe, corners

WORLD = '/world/manipulation_lab/'
POSE = WORLD+'pose/info'
TOUCH = WORLD+'model/cube/link/cube_body/sensor/touch/contact'
LEFT, RIGHT = 'left_finger_link_collision', 'right_finger_link_collision'
BOTTOM = 'bottom_collision'


def stamp(msg) -> float:
    t = msg.header.stamp
    return t.sec+t.nsec*1.e-9


def vector(p):
    x, q = p.position, p.orientation
    return [x.x, x.y, x.z, q.x, q.y, q.z, q.w]


def record(path: Path) -> None:
    done = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: done.set())
    frames, pairs = [], []

    def pose(msg):
        names = ('embodied_bot', 'left_finger_link', 'right_finger_link', 'tray')
        d = {p.name: p for p in msg.pose}
        if all(k in d for k in names):
            frames.append([stamp(msg), *(vector(d[k]) for k in names),
                           vector(d['cube']) if 'cube' in d else None])

    def touch(msg):
        others = set()
        for p in msg.contact:
            for obj in (p.collision1, p.collision2):
                name = obj.name.split('::')[-1]
                if name != 'cube_body_collision':
                    others.add(name)
        pairs.append([stamp(msg), sorted(others)])

    n = Node()
    if not n.subscribe(Pose_V, POSE, pose) or not n.subscribe(Contacts, TOUCH, touch):
        raise RuntimeError('物理测量订阅失败')
    done.wait(180.)
    n.unsubscribe(POSE)
    n.unsubscribe(TOUCH)
    with gzip.open(path, 'wt', compresslevel=3) as out:
        json.dump(dict(frames=frames, contacts=pairs), out)


def transform(row):
    return matrix(row[:3], Rotation.from_quat(row[3:]))


def projected(t, size):
    return corners(size) @ t[:3, :3].T+t[:3, 3]


def evaluate(path: Path, report: dict, cfg: Recipe) -> dict:
    with gzip.open(path, 'rt') as stream:
        raw = json.load(stream)
    stages = {row['stage']: row for row in report['stages']}
    result = dict(physical='UNCONFIRMED', checks={})
    checks = result['checks']
    frames = [r for r in raw['frames'] if report['start_s']-.3 <= r[0] <= report['end_s']+.1]
    if len(frames) < 3:
        return result
    times = np.array([r[0] for r in frames])
    dt = np.diff(times)
    checks['coverage'] = bool(times[0] <= report['start_s'] and times[-1] >= report['end_s']-.08
                              and min(dt) > 0 and max(dt) < .08)
    result.update(frames=len(times), gap_s=float(max(dt)))
    if not any(r[-1] for r in frames):
        result['physical'] = 'ABSENT' if checks['coverage'] and not raw['contacts'] else 'UNCONFIRMED'
        return result
    if not checks['coverage'] or not all(r[-1] for r in frames):
        return result
    bodies, objects, pads, bins = [], [], [], []
    for _, base, left, right, tray, cube in frames:
        b, l, r = map(transform, (base, left, right))
        # 独立从物理指碰撞面中点构造工具坐标，不使用规划目标或 TF。
        tool = l.copy()
        tool[:3, 3] = ((l @ [.0375, -.006, 0, 1])+(r @ [.0375, .006, 0, 1]))[:3]/2
        pads.append(b @ tool)
        bodies.append(b)
        objects.append(transform(cube))
        bins.append(transform(tray))
    xyz = np.array(objects)[:, :3, 3]
    local = np.linalg.inv(np.array(pads)) @ np.array(objects)
    velocities = np.linalg.norm(np.diff(xyz, axis=0), axis=1)/dt
    angular = (Rotation.from_matrix(np.array(objects)[1:, :3, :3]) *
               Rotation.from_matrix(np.array(objects)[:-1, :3, :3]).inv()).magnitude()/dt
    heights = np.array([min(projected(o, cfg.cube_size)[:, 2])-cfg.surface for o in objects])
    drift = np.linalg.norm(np.array(bodies)[:, :3, 3]-bodies[0][:3, 3], axis=1)
    checks['base'] = bool(max(drift) < .001)
    initial = times <= report['start_s']+.3
    checks['start'] = bool(np.max(abs(xyz[initial]-cfg.start)) < .001
                           and max(abs(heights[initial])) < .001
                           and max(velocities[initial[1:]]) < .003)
    initial_angle = max(errors(cfg.source, objects[i])[1] for i in np.flatnonzero(initial))
    checks['start'] &= bool(initial_angle < .01 and max(angular[initial[1:]]) < .03)
    result.update(start_angle_rad=initial_angle, initial_rad_s=max(angular[initial[1:]]),
                  start=xyz[0].tolist(), base_drift_mm=max(drift)*1000,
                  initial_speed=max(velocities[initial[1:]]), initial_bottom_mm=heights[0]*1000,
                  peak_mm=max(heights)*1000, final_xyz=xyz[-1].tolist())
    if 'TEST_LIFT' not in stages:
        return result
    begin = stages['TEST_LIFT']['start']
    end = stages.get('RELEASE', {}).get('start', report['end_s'])
    ids = np.flatnonzero((times >= begin) & (times < end))
    if len(ids) < 2:
        return result
    delta = np.array([errors(local[ids[0]], local[i]) for i in ids])
    result.update(slip_mm=max(delta[:, 0])*1000, slip_deg=float(np.degrees(max(delta[:, 1]))))
    checks['tracking'] = bool(result['slip_mm'] < 3 and result['slip_deg'] < 3)
    pairs = raw['contacts']
    result['contact_pairs'] = sorted({k for _, names in pairs for k in names})
    checks['contacts'] = all(set(names) <= {LEFT, RIGHT, BOTTOM, 'top_collision'}
                             for t, names in pairs if report['start_s'] <= t <= report['end_s'])

    def supported(a, b, expected):
        matched = [t for t, names in pairs if a <= t <= b and set(names) == expected]
        return bool(matched and max(np.diff([a, *matched, b])) < .035)

    if 'TRANSFER' not in stages:
        after = [(t, obj[2]) for t, *_, obj in raw['frames']
                 if t >= end and obj is not None]
        if after:
            result.update(passive_s=after[-1][0]-after[0][0],
                          passive_drop_mm=1000*(after[0][1]-after[-1][1]),
                          passive_contact=supported(after[0][0], after[-1][0], {LEFT, RIGHT}))
        return result
    transfer = stages['TRANSFER']['start']
    hold = (times >= transfer-1.06) & (times <= transfer)
    carry = (times >= transfer) & (times < end)
    if hold.sum() < 2 or carry.sum() < 2:
        return result
    result.update(lift_mm=min(heights[hold])*1000, clearance_mm=min(heights[carry])*1000,
                  hold_s=float(np.ptp(times[hold])))
    checks['lift'] = bool(result['lift_mm'] >= 30 and result['hold_s'] >= 1.
                          and np.ptp(heights[hold]) < .001)
    checks['carry'] = bool(result['clearance_mm'] > 8 and supported(transfer-1., end, {LEFT, RIGHT})
                           and all(set(names) == {LEFT, RIGHT}
                                   for t, names in pairs if transfer-1 <= t < end-.01))
    if 'VERIFY' not in stages:
        return result
    verify = stages['VERIFY']['start']
    # 只从执行完撤离之后计时。全部角点都在托盘里面、底板持续支撑、夹爪远离。
    last = np.flatnonzero(times >= verify)
    if len(last) < 2:
        return result
    projections = np.array([projected(np.linalg.inv(bins[i]) @ objects[i], cfg.cube_size)
                            for i in last])
    margin = np.min(np.array(cfg.interior)/2-abs(projections[:, :, :2]))
    speed = max(velocities[last[:-1]])
    omega = max(angular[last[:-1]])
    error = np.linalg.norm(xyz[-1]-cfg.goal)
    result.update(stable_s=float(np.ptp(times[last])), placement_mm=error*1000,
                  margin_mm=margin*1000, max_m_s=speed, max_rad_s=omega)
    checks['inside'] = bool(margin > .002 and error < .01 and
                            max(abs(projections[:, :, 2].min(axis=1)-cfg.floor_thickness)) < .001)
    checks['settled'] = bool(result['stable_s'] >= 2 and speed < .003 and omega < .03 and
                             min(np.linalg.norm(local[last, :3, 3], axis=1)) > .1 and
                             supported(verify, times[-1], {BOTTOM}))
    result['physical'] = 'PASS' if all(checks.values()) else 'FAIL'
    return result


if __name__ == '__main__':
    record(Path(sys.argv[1]))
