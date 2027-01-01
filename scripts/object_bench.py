"""Task 14 专用前桌夹具。仅该进程能读布局和 Gazebo，检测器在独立进程里运行。"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import subprocess
import time
from xml.etree import ElementTree as ET

from embodied_control.manager import ARM
from embodied_interfaces.msg import RobotState
from embodied_perception.frames import check_domain
from embodied_tools.lab_world import (Commands, Entity, EntityFactory, Node, Pose_V, PREFIX,
                                      SdfGeneratorConfig, StringMsg, transform)
from embodied_tools.preset import OBSERVE
import numpy as np
import rclpy
import yaml

SIM = Path(__file__).resolve().parents[1] / 'ros2_ws/src/embodied_simulation'
PLAN = yaml.safe_load((SIM / 'config/vision.yaml').read_text())
GROUPS = ('development', 'positions', 'controls')
CASES = {k: v for group in GROUPS for k, v in PLAN[group].items()}
TARGETS = {'cube', 'dark', 'gloss'}
PREFIX14 = 'vision_box_'
SHAPES = {'bar': (.115, .032, .060), 'patch': (.060, .060, .001),
          'screen': (.025, .052, .158)}
COLORS = {'blue': '.05 .18 .84', 'screen': '.10 .17 .21', 'dark': '.42 .018 .032',
          'gloss': '.91 .012 .06'}


def model(index: int, item: list) -> tuple[str, str]:
    """沿用原始方块质量、惯量和接触模型，从台面上方 5 mm 释放。干扰物固定。"""
    kind, x, y, *angle = item
    name = PREFIX14 + str(index)
    obj = ET.parse(SIM / 'worlds/manipulation_lab.sdf').find("world/model[@name='cube']")
    obj.set('name', name)
    link = obj.find('link')
    link.set('name', name + '_body')
    dims = SHAPES.get(kind, (.06,) * 3)
    if kind in SHAPES:
        ET.SubElement(obj, 'static').text = 'true'
        link.remove(link.find('inertial'))
    for size in link.findall('*/geometry/box/size'):
        size.text = ' '.join(map(str, dims))
    material = link.find('visual/material')
    for field in ('ambient', 'diffuse'):
        material.find(field).text = COLORS.get(kind, '.84 .028 .018') + ' 1'
    if kind == 'gloss':
        ET.SubElement(material, 'specular').text = '1 1 1 1'
    z = .32 + dims[2] / 2 + (0 if kind in SHAPES else .005)
    yaw = math.radians(angle[0]) if angle else 0.
    obj.find('pose').text = f'{x} {y} {z} 0 0 {yaw}'
    return name, '<sdf version="1.11">' + ET.tostring(obj, encoding='unicode') + '</sdf>'


def read_world(cmd: Commands) -> dict:
    cfg = SdfGeneratorConfig()
    cfg.global_entity_gen_config.expand_include_tags.data = True
    world = ET.fromstring(cmd.request('generate_world_sdf', cfg, StringMsg).data).find('world')
    models = {m.get('name'): m for m in world.findall('model')}
    allowed = {'vision_workbench', 'ground', 'tray', 'embodied_bot'}
    if (world.get('name') != 'manipulation_lab' or not allowed <= models.keys()
            or any(not k.startswith(PREFIX14) for k in models.keys() - allowed)):
        raise ValueError('不是专用 vision_lab 世界')
    return models


def idle(node, states: deque) -> None:
    # 每轮重新收取连续状态，拒绝旧许可、任务中或未到指定观察位的情况。
    states.clear()
    end = time.monotonic() + 8
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
        if len(states) < 4 or node.count_publishers('/robot/state') != 1:
            continue
        if all(s.base_stopped and not s.enabled and s.execution_state == 'IDLE'
               and s.controllers_ready and s.joints_valid and s.health_valid and not s.health_level
               and s.reason == 'DISABLED' and all(abs(s.joints.position[s.joints.name.index(k)]
                                                      - a) < .001 for k, a in zip(ARM, OBSERVE))
               for s in states) and states[-1].snapshot_id > states[0].snapshot_id:
            return
    raise RuntimeError('需要已停止、已撤权且健康的 observe 姿态')


def arrange(cmd: Commands, layout: list) -> None:
    for name in read_world(cmd):
        if name.startswith(PREFIX14):
            cmd.request('remove', Entity(name=name, type=Entity.MODEL))
    end = time.monotonic() + 4
    while any(k.startswith(PREFIX14) for k in read_world(cmd)):
        if time.monotonic() > end:
            raise TimeoutError('删除超时')
        time.sleep(.1)
    for i, item in enumerate(layout):
        name, sdf = model(i, item)
        cmd.request('create', EntityFactory(name=name, sdf=sdf, allow_renaming=False))
    time.sleep(PLAN['settle_s'])
    if {k for k in read_world(cmd) if k.startswith(PREFIX14)} != {
            PREFIX14 + str(i) for i in range(len(layout))}:
        raise RuntimeError('夹具模型不完整')


def capture(directory: Path, case: str) -> None:
    """评测端在两个真实物理样本间夹住每个拍摄时刻，指令坐标不参与计算。"""
    from camera_reference import sdf_pose

    models = read_world(Commands())
    bot = models['embodied_bot']
    mount = np.eye(4)
    parent = 'base_footprint'
    for name in ('base_footprint_joint', 'base_link', 'arm_mount_joint', 'arm_base_link'):
        frame = bot.find(f"frame[@name='{name}']")
        if frame.get('attached_to') != parent:
            raise ValueError('BASE_CHAIN_CHANGED')
        mount = mount @ sdf_pose(frame.find('pose'))
        parent = name
    bodies = {}
    for i, item in enumerate(CASES[case]):
        name = PREFIX14 + str(i)
        collision = models[name].find('link/collision')
        dims = np.fromstring(collision.findtext('geometry/box/size'), sep=' ')
        bodies[name] = (item[0], dims, sdf_pose(collision.find('pose')))
    samples = deque(maxlen=1800)

    def receive(msg):
        poses = {p.name: transform(p) for p in msg.pose
                 if p.name in ('embodied_bot', 'base_footprint') or p.name.startswith(PREFIX14)}
        if not all(key in poses for key in ('embodied_bot', 'base_footprint')):
            return
        if not all(k in poses and k + '_body' in poses for k in bodies):
            return
        wb = poses['embodied_bot'] @ poses['base_footprint'] @ mount
        matrices = [wb] + [poses[k] @ poses[k + '_body'] @ value[2]
                           for k, value in bodies.items()]
        stamp = msg.header.stamp
        samples.append((stamp.sec * 10**9 + stamp.nsec, np.stack(matrices)))

    gz = Node()
    topic = PREFIX + 'pose/info'
    if not gz.subscribe(Pose_V, topic, receive):
        raise RuntimeError('NO_WORLD_POSES')
    directory.mkdir()
    try:
        # 子进程拿不到布局、标签、目标坐标或参考文件。输入只来自只读 ROS 订阅。
        with (directory / 'stream.jsonl').open('w') as log:
            subprocess.run(['ros2', 'run', 'embodied_perception', 'objects', 'watch',
                            '--count', str(PLAN['frames']), '--timeout',
                            str(PLAN['frame_timeout_s']), '--out', 'frames'],
                           cwd=directory, stdout=log, timeout=40, check=True)
        time.sleep(.15)
    finally:
        gz.unsubscribe(topic)
    poses = list(samples)
    refs = {}
    for line in (directory / 'stream.jsonl').read_text().splitlines():
        row = json.loads(line)
        if 'stamp_ns' not in row:
            continue
        t = row['stamp_ns']
        left = max((s for s in poses if s[0] <= t), key=lambda s: s[0], default=None)
        right = min((s for s in poses if s[0] >= t), key=lambda s: s[0], default=None)
        if (not left or not right or right[0] - left[0] > 40_000_000
                or not np.allclose(left[1], right[1], atol=1.e-5, rtol=0)):
            raise RuntimeError(f'UNSTABLE_REFERENCE {case} {t} samples={len(poses)}')
        _, matrices = min((left, right), key=lambda s: abs(s[0] - t))
        inverse = np.linalg.inv(matrices[0])
        entities = [dict(kind=kind, size=size.tolist(), base=(inverse @ pose).tolist())
                    for (kind, size, _), pose in zip(bodies.values(), matrices[1:])]
        refs[row['frame_key']] = dict(bracket=[left[0], right[0]],
                                      world_base=matrices[0].tolist(), entities=entities)
    (directory / 'reference.json').write_text(json.dumps(refs, indent=2) + '\n')
    if len(refs) != PLAN['frames']:
        raise RuntimeError(f'INCOMPLETE_SEQUENCE {case} {len(refs)}')


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('case', choices=[*CASES, *GROUPS, 'validation'])
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    check_domain()
    if os.getenv('GZ_PARTITION') != 'eos14_' + os.environ['ROS_DOMAIN_ID']:
        raise ValueError('需要本次独占的 eos14_<ROS_DOMAIN_ID> 分区')
    cases = list(PLAN['positions']) + list(PLAN['controls']) if args.case == 'validation' else (
        list(PLAN[args.case]) if args.case in GROUPS else [args.case])
    if len(cases) > 1 and not args.out:
        parser.error('批量运行需要新的 --out 目录')
    if args.out:
        args.out.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('vision_fixture')
    states = deque(maxlen=4)
    node.create_subscription(RobotState, '/robot/state', lambda msg: states.append(msg), 1)
    cmd = Commands()
    try:
        for case in cases:
            idle(node, states)
            arrange(cmd, CASES[case])
            idle(node, states)
            print(case, 'ready', flush=True)
            if args.out:
                capture(args.out / case, case)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
