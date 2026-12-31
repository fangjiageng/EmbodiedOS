"""冻结一组测量，命令行与交互窗口都只查询明确选择的同一帧。"""
import argparse
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from visualization_msgs.msg import MarkerArray

from .display import TOPIC, ResetWatch, annotated, markers, show_markers
from .frames import Reader, check_domain
from .geometry import Frame, locate_pixel

WINDOW = 'EmbodiedOS RGB-D | frozen'


def gui(node, args, stored: Frame | None) -> None:
    if not os.environ.get('DISPLAY'):
        raise RuntimeError('NO_DISPLAY 请使用 freeze 和 query')
    # 交互只针对冻结的不可变对象。N 先丢弃当前画面，后续完整帧才能响应点击。
    reader = None if stored else Reader(node)
    watch = ResetWatch(node) if stored else None
    pub = node.create_publisher(MarkerArray, TOPIC, 1)
    frame = stored
    session = reader.pairs.session if reader else None
    hit = None
    deadline = time.monotonic() + args.timeout
    last_publish = last_ui = 0.

    message = markers([], 0)

    def show():
        nonlocal message
        if frame:
            cv2.imshow(WINDOW, annotated(frame, hit))
        else:
            wait = np.full((556, 640, 3), (36, 29, 21), np.uint8)
            cv2.putText(wait, 'Waiting for synchronized RGB-D + TF...', (60, 280),
                        cv2.FONT_HERSHEY_SIMPLEX, .7, (231, 240, 245), 1)
            cv2.imshow(WINDOW, wait)
        message = markers([hit] if hit else [], frame.stamps[0] if frame else 0, frame)
        pub.publish(message)

    def mouse(event, x, y, flags, param):
        nonlocal hit
        if event == cv2.EVENT_LBUTTONDOWN and frame and y < frame.rgb.shape[0]:
            hit = locate_pixel(frame, x, y, radius=args.radius)
            print(json.dumps(hit), flush=True)
            show()

    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
    cv2.setMouseCallback(WINDOW, mouse)
    show()
    try:
        while rclpy.ok():
            # HighGUI 不参与订阅回调。每个刷新周期之间持续消费时钟和 TF。
            rclpy.spin_once(node, timeout_sec=.005)
            now = time.monotonic()
            if (watch and watch.reset) or (reader and session != reader.pairs.session):
                raise RuntimeError('CLOCK_RESET 旧快照已废弃，请重新取帧')
            if reader:
                if frame is None:
                    try:
                        frame = reader.read()
                    except ValueError as exc:
                        reader.pairs.problem = str(exc)
                    if frame:
                        print(frame.save(args.out), flush=True)
                        show()
                    elif now > deadline:
                        raise TimeoutError(reader.pairs.problem)
                elif reader.pairs.ready():
                    reader.pairs.consume(reader.pairs.ready()[0])
            if now - last_publish > .2:
                pub.publish(message)
                last_publish = now
            if now - last_ui < .03:
                continue
            last_ui = now
            key = cv2.waitKey(1) & 255
            if key in (27, ord('q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord('c'):
                hit = None
                show()
            if key == ord('n') and reader and frame:
                frame = hit = None
                reader.pairs.pending.clear()
                deadline = now + args.timeout
                show()
    finally:
        if rclpy.ok():
            pub.publish(markers([], 0))
        cv2.destroyAllWindows()


def main() -> int:
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='mode', required=True)
    for op in ('freeze', 'gui', 'query'):
        p = sub.add_parser(op)
        if op != 'query':
            p.add_argument('--timeout', type=float, default=15.)
            p.add_argument('--out', type=Path, default=Path('data/runs/task13/frames'))
        if op != 'freeze':
            p.add_argument('frame', type=Path, nargs='?' if op == 'gui' else None)
            p.add_argument('--radius', type=int, choices=[0, 2], default=2)
        if op == 'query':
            p.add_argument('u', type=int)
            p.add_argument('v', type=int)
            p.add_argument('--image', type=Path)
            p.add_argument('--markers', type=float, default=0., metavar='SECONDS')
    args = parser.parse_args()
    try:
        if args.mode != 'query' and (not np.isfinite(args.timeout) or args.timeout <= 0):
            raise ValueError('INVALID_TIMEOUT')
        frame = Frame.load(args.frame) if getattr(args, 'frame', None) else None
        if args.mode == 'query':
            hit = locate_pixel(frame, args.u, args.v, radius=args.radius)
            print(json.dumps(hit, allow_nan=False), flush=True)
            if args.image and not cv2.imwrite(str(args.image), annotated(frame, hit)):
                raise OSError(args.image)
            if args.markers > 0:
                show_markers([hit], frame, args.markers)
            return int(not hit['ok'])
        check_domain()
        rclpy.init()
        node = rclpy.create_node('surface_reader')
        try:
            if args.mode == 'gui':
                gui(node, args, frame)
            else:
                reader = Reader(node)
                frame = reader.capture(args.timeout)
                print(frame.save(args.out))
                print(f'stamps_ns={frame.stamps} dropped={reader.pairs.dropped}')
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
        return 0
    except (ValueError, RuntimeError, OSError, KeyError, cv2.error) as exc:
        print(json.dumps(dict(ok=False, reason=str(exc)), ensure_ascii=False))
        return 1
    except KeyboardInterrupt:
        return 130
