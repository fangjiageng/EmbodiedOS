"""验证专用。只在 capture 中读 Gazebo，参考不进入 Frame 或点选程序。"""
import argparse
from collections import deque
import json
import os
from pathlib import Path
import time
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def sdf_pose(element) -> np.ndarray:
    t = np.eye(4)
    if element is not None:
        p = np.fromstring(element.text, sep=' ')
        t[:3, 3] = p[:3]
        t[:3, :3] = Rotation.from_euler('xyz', p[3:]).as_matrix()
    return t


def read_layout(text: str) -> tuple:
    """从物理引擎生成的最终模型追溯合并固定关节，独立于被测 TF。"""
    world = ET.fromstring(text).find('world')
    bot = world.find("model[@name='embodied_bot']")
    mount = np.eye(4)
    parent = 'base_footprint'
    for name in ('base_footprint_joint', 'base_link', 'arm_mount_joint', 'arm_base_link'):
        frame = bot.find(f"frame[@name='{name}']")
        if frame.get('attached_to') != parent:
            raise ValueError('BASE_CHAIN_CHANGED')
        mount = mount @ sdf_pose(frame.find('pose'))
        parent = name
    sensor = bot.find("link[@name='arm_link_6']/sensor[@name='rgbd']")
    if (sensor.findtext('gz_frame_id') != 'wrist_optical_frame'
            or not np.allclose(sdf_pose(sensor.find('pose'))[:3, 3], [.035, 0, .095])
            or not np.allclose(sdf_pose(sensor.find('pose'))[:3, :3], np.eye(3))
            or not np.isclose(float(sensor.findtext('camera/horizontal_fov')), np.pi / 3)):
        raise ValueError('SDF_CAMERA_MISMATCH')
    board = world.find("model[@name='calibration_board']/link[@name='board']")
    points = {}
    for box in board.findall('collision'):
        name = box.get('name')
        if name.startswith('post'):
            continue
        size = np.fromstring(box.findtext('geometry/box/size'), sep=' ')
        normal = [-1, 0, 0] if name.startswith('H') else [0, 0, 1]
        points[name] = sdf_pose(box.find('pose')) @ np.r_[size / 2 * normal, 1.]
    if set(points) != {row + str(i) for row in 'HNMF' for i in range(3 if row == 'H' else 5)}:
        raise ValueError('BOARD_MISMATCH')
    return mount, points


def capture(directory: Path) -> None:
    import rclpy
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    from embodied_tools.lab_world import Commands, SdfGeneratorConfig, StringMsg
    from embodied_perception.frames import Reader, check_domain

    check_domain()
    if not os.getenv('GZ_PARTITION'):
        raise ValueError('需要隔离的 GZ_PARTITION')

    samples = deque(maxlen=500)

    def receive(msg):
        poses = {}
        for p in msg.pose:
            if p.name in ('embodied_bot', 'base_footprint', 'calibration_board', 'board'):
                a, q = p.position, p.orientation
                t = np.eye(4)
                t[:3, 3] = [a.x, a.y, a.z]
                t[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                poses[p.name] = t
        if len(poses) == 4:
            stamp = msg.header.stamp
            samples.append((stamp.sec * 10**9 + stamp.nsec,
                            poses['embodied_bot'] @ poses['base_footprint'],
                            poses['calibration_board'] @ poses['board']))

    cfg = SdfGeneratorConfig()
    cfg.global_entity_gen_config.expand_include_tags.data = True
    # 同步 SDF 请求在订阅高频 Python 回调之前完成，避免 GIL 竞争。
    commands = Commands()
    deadline = time.monotonic() + 6.
    while True:
        try:
            text = commands.request('generate_world_sdf', cfg, StringMsg).data
            break
        except ValueError:
            if time.monotonic() >= deadline:
                raise
    mount, points = read_layout(text)
    gz = Node()
    topic = '/world/manipulation_lab/pose/info'
    if not gz.subscribe(Pose_V, topic, receive):
        raise RuntimeError('NO_WORLD_POSES')
    rclpy.init()
    node = rclpy.create_node('reference_capture')
    try:
        frame = Reader(node).capture()
        stamp = frame.stamps[0]
        deadline = time.monotonic() + 2.
        while (not samples or samples[-1][0] < stamp) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
        rows = list(samples)
    finally:
        gz.unsubscribe(topic)
        node.destroy_node()
        rclpy.shutdown()
    # 静止基座才允许最近邻，要求前后各有一帧，位姿差 <0.01 mm / 1e-5 rad。
    left = max((s for s in rows if s[0] <= stamp), key=lambda s: s[0], default=None)
    right = min((s for s in rows if s[0] >= stamp), key=lambda s: s[0], default=None)
    if (not left or not right or right[0] - left[0] > 40_000_000
            or not np.allclose(left[1:], right[1:], atol=1.e-5, rtol=0)):
        raise ValueError('UNSTABLE_REFERENCE')
    _, base, board = min((left, right), key=lambda s: abs(s[0] - stamp))
    wb = base @ mount
    relative = np.linalg.inv(wb) @ board
    ref = {k: (relative @ v)[:3].tolist() for k, v in points.items()}
    path = frame.save(directory)
    path.with_suffix('.sdf').write_text(text)
    path.with_suffix('.ref.json').write_text(json.dumps(dict(
        frame_key=frame.key, bracket_ns=[left[0], right[0]], T_W_B=wb.tolist(),
        T_W_board=board.tolist(), points=ref), indent=2))
    print(path)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    capture(parser.parse_args().directory)
