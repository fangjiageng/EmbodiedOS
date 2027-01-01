"""单帧、批量或现场检测。标准输出是 JSON 行，ROS 只发短时标记。"""
import argparse
import json
import math
import signal
from pathlib import Path
import time

import cv2
import rclpy
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import MarkerArray

from .cube import CFG, detect
from .display import ResetWatch
from .frames import Reader, check_domain
from .geometry import BASE, Frame
from .object_view import TOPIC, markers, save_images


def reject(reason: str) -> dict:
    return dict(status=reason, localized=False, geometry_ok=False, executable=False)


class Observations:
    """每次观测整体替换前一帧，消费者必须再次提供当前仿真时间、会话和期望 ID。"""

    def __init__(self):
        self.last = reject('NO_FRAME')
        self.deadline = 0.
        self.session = ''

    def update(self, frame: Frame, replay: bool, now_ns: int, wall: float) -> tuple[dict, dict]:
        result, images = detect(frame)
        age = (now_ns - frame.stamps[0]) / 1.e6 + result['processing_ms']
        result.update(source='replay' if replay else 'live', age_ms=age,
                      finished_wall_ns=time.time_ns(),
                      expires_ns=frame.stamps[0] + CFG.ttl_ms * 10**6)
        self.session = frame.session
        self.deadline = wall + (CFG.ttl_ms - age) / 1000
        self.last = result
        if age < 0 or age >= CFG.ttl_ms:
            self.clear('STALE_FRAME')
        return self.last, images

    def clear(self, reason: str) -> dict:
        self.last = reject(reason)
        self.deadline = 0.
        return self.last

    def expire(self, now_ns: int, wall: float, session: str) -> str:
        if 'stamp_ns' not in self.last:
            return ''
        if session != self.session or now_ns < self.last['stamp_ns']:
            return 'CLOCK_RESET'
        if now_ns >= self.last['expires_ns'] or wall >= self.deadline:
            return 'EXPIRED'
        return ''

    def current(self, target: str, observation_id: str, now_ns: int, session: str) -> dict | None:
        row = self.last
        if (not row['geometry_ok'] or row['source'] != 'live' or row['frame_id'] != BASE
                or row['target'] != target or row['observation_id'] != observation_id
                or self.expire(now_ns, time.monotonic(), session)):
            return None
        return row['candidate']


def output(result: dict, frame: Frame, images: dict, directory: Path | None, save: bool) -> None:
    line = json.dumps(result, allow_nan=False)
    print(line, flush=True)
    if directory and 'frame_key' in result:
        dest = directory / frame.key
        dest.mkdir(parents=True, exist_ok=True)
        if save:
            frame.save(dest)
        save_images(dest, frame, result, images)
        (dest / 'result.json').write_text(line + '\n')


def watch(node, pub, args) -> int:
    reader = Reader(node)
    state = Observations()
    session = reader.pairs.session
    n = 0
    start = time.monotonic()
    deadline = start + args.timeout
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.01)
        wall = time.monotonic()
        pairs = reader.pairs
        reason = state.expire(pairs.now, wall, pairs.session)
        if session != pairs.session:
            session = pairs.session
            reason = 'CLOCK_RESET'
        if wall >= deadline:
            reason = 'NO_CLOCK' if not pairs.now else (
                'CLOCK_PAUSED' if wall - reader.last_tick > .5 else pairs.problem)
            raise TimeoutError(f'{reason} dropped={pairs.dropped}')
        if reason:
            pub.publish(markers(state.clear(reason)))
            print(json.dumps(dict(state.last, elapsed_s=wall - start)), flush=True)
        try:
            frame = reader.read()
        except ValueError as exc:
            pairs.problem = str(exc)
            if state.last['status'] != str(exc):
                pub.publish(markers(state.clear(str(exc))))
                print(json.dumps(state.last), flush=True)
            continue
        if frame is None:
            continue
        result, images = state.update(frame, reader.replay, pairs.now, time.monotonic())
        result.update(dropped=pairs.dropped, elapsed_s=time.monotonic() - start)
        pub.publish(markers(result))
        output(result, frame, images, args.out, True)
        n += 1
        if n == args.count:
            return 0
        deadline = time.monotonic() + args.timeout
    return 1


def run(args) -> int:
    historical = args.mode == 'inspect'
    if historical:
        for path in args.frames:
            frame = Frame.load(path)
            result, images = detect(frame)
            output(result, frame, images, args.out, False)
        if not args.markers:
            return 0
    check_domain()
    # 先结束 Python 主循环并撤销标记，再销毁 ROS 上下文。避免 SIGTERM
    # 由默认 rclpy 处理时提前关闭上下文并引发无效等待集异常。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('red_cube_reader')
    pub = node.create_publisher(MarkerArray, TOPIC, 1)
    previous = {sig: signal.signal(sig, signal.default_int_handler)
                for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        if not historical:
            return watch(node, pub, args)
        reset = ResetWatch(node)
        end = time.monotonic() + args.markers
        while rclpy.ok() and not reset.reset and time.monotonic() < end:
            pub.publish(markers(result, True))
            rclpy.spin_once(node, timeout_sec=.15)
        return 0
    finally:
        if rclpy.ok():
            pub.publish(markers({}, historical))
        node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def main() -> int:
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='mode', required=True)
    offline = sub.add_parser('inspect')
    offline.add_argument('frames', type=Path, nargs='+')
    offline.add_argument('--markers', type=float, default=0., help='只展示最后一帧，单位秒')
    live = sub.add_parser('watch')
    live.add_argument('--count', type=int, default=0)
    live.add_argument('--timeout', type=float, default=12.)
    for cmd in (live, offline):
        cmd.add_argument('--out', type=Path)
    args = parser.parse_args()
    if args.mode == 'watch':
        if args.count < 0 or (args.out and not args.count):
            parser.error('保存图像必须指定有限的正数 --count')
        if not math.isfinite(args.timeout) or args.timeout <= 0:
            parser.error('timeout 必须为有限正数')
    elif not math.isfinite(args.markers) or args.markers < 0:
        parser.error('markers 必须为非负有限秒数')
    try:
        return run(args)
    except (ValueError, OSError, RuntimeError, KeyError, cv2.error) as exc:
        print(json.dumps(reject(str(exc)), ensure_ascii=False), flush=True)
        return 1
    except KeyboardInterrupt:
        return 130
