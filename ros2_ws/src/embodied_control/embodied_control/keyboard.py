"""短按续租式终端遥控，只向已核验的本地 Gazebo 空场发送带时间戳的速度。"""

import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from rclpy.signals import SignalHandlerOptions

from .isolation import isolate
from .client import Motion

KEYS = {'w': (0.15, 0.), 's': (-0.15, 0.), 'a': (0., 0.4), 'd': (0., -0.4)}
LEASE = 0.25  # 终端没有松键事件。按键重复才延长有效期，单位为墙钟秒。
PERIOD = 0.05


def drive_keys(node: Motion, fd: int) -> None:
    previous, advanced = node.now(), time.monotonic()
    intent = None
    expires = next_send = 0.
    print('W/S 前后 A/D 左右 空格停车 Q 退出', flush=True)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)
        if node.interrupted:
            break
        now, sim = time.monotonic(), node.now()
        if sim < previous or node.fault:
            raise RuntimeError('时间回退或状态异常，退出遥控')
        if sim > previous:
            previous, advanced = sim, now
        live = now - advanced < 0.15 and node.fresh()
        key = ''
        if select.select([fd], [], [], 0)[0]:
            key = os.read(fd, 1).decode('ascii', errors='ignore').lower()
            if key == 'q' or not key:
                break
        if key == ' ' or not live or (intent and now >= expires):
            if intent or key == ' ':
                node.send()
            intent = None
        if live and key in KEYS:
            if intent != KEYS[key]:
                next_send = now
            intent, expires = KEYS[key], now + LEASE
        if intent and now >= next_send:
            node.send(*intent)
            next_send = now + PERIOD


def main() -> None:
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    isolate()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = Motion('sim_keyboard')
    try:
        node.connect()
        node.handle_exit_signals()
        tty.setcbreak(fd)
        drive_keys(node, fd)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)
        node.close()
        rclpy.try_shutdown()
