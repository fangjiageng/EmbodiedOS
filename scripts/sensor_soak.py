#!/usr/bin/env python3
"""只读长测。等待整机就绪后计单调墙钟，以源时间统计各流，不缓存图像。"""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import time

from embodied_interfaces.msg import RobotState
from embodied_tools.sensor_checks import STREAMS
from embodied_tools.system_health_monitor import seconds
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class Stats:
    def __init__(self):
        self.n = self.duplicate = self.back = 0
        self.first = self.last = self.gap = 0.

    def feed(self, stamp: float) -> None:
        if self.n:
            self.gap = max(self.gap, stamp - self.last)
            self.duplicate += int(stamp == self.last)
            self.back += int(stamp < self.last)
        else:
            self.first = stamp
        self.last = stamp
        self.n += 1

    def row(self) -> list:
        span = self.last - self.first
        return [self.n, round(span, 3), round((self.n - 1) / span, 3) if span > 0 else 0,
                round(self.gap, 4), self.duplicate, self.back]


def memory(group: int) -> tuple[int, float]:
    # 只读指定 launch 进程组。RSS 可能重复计算共享页，用于观察趋势。
    rss = count = 0
    for path in Path('/proc').glob('[0-9]*/statm'):
        try:
            if os.getpgid(int(path.parent.name)) == group:
                rss += int(path.read_text().split()[1])
                count += 1
        except (ProcessLookupError, FileNotFoundError):
            continue
    return count, round(rss * os.sysconf('SC_PAGE_SIZE') / 2**20, 1)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=1800.)
    parser.add_argument('--group', type=int, help='setsid 启动的 launch PID')
    parser.add_argument('--no-sensors', action='store_true')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('需要正的墙钟时长')
    rclpy.init()
    n = rclpy.create_node('sensor_soak')
    streams = {} if args.no_sensors else dict(STREAMS)
    streams.update(joints=('/joint_states', JointState, '', 100),
                   odom=('/odom', Odometry, '', 50))
    stats = {key: Stats() for key in streams}
    health = Counter()
    state = None

    def summary(m):
        nonlocal state
        state = m
        health[(m.controllers_ready, m.reason)] += 1

    n.create_subscription(RobotState, '/robot/state', summary, 5)
    for key, (topic, kind, _, _) in streams.items():
        n.create_subscription(kind, topic, lambda m, k=key: stats[k].feed(seconds(m.header.stamp)),
                              5 if key in ('rgb', 'depth') else qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 90
        progress = time.monotonic() + 5
        while not (state and state.reason == 'DISABLED' and all(s.n >= 10 for s in stats.values())):
            if time.monotonic() > progress:
                print("Waiting", health, {k: s.n for k, s in stats.items()}, flush=True)
                progress += 10
            if time.monotonic() > deadline:
                raise TimeoutError((health, {k: s.row() for k, s in stats.items()}))
            rclpy.spin_once(n, timeout_sec=.2)
        stats = {key: Stats() for key in streams}
        health.clear()
        start = time.monotonic()
        next_report = min(10., args.seconds)
        while True:
            rclpy.spin_once(n, timeout_sec=.1)
            elapsed = time.monotonic() - start
            if elapsed < next_report:
                continue
            rows = {k: s.row() for k, s in stats.items()}
            print(json.dumps(dict(wall=round(elapsed, 3), rtf=round(rows['joints'][1] / elapsed, 4),
                                  streams=rows, health=str(health),
                                  resources=memory(args.group) if args.group else None)), flush=True)
            if elapsed >= args.seconds:
                break
            next_report = min(next_report + 60, args.seconds)
        if (not health or any(not ready for ready, _ in health)
                or any(row[2] < .9 * streams[k][3] or row[5] for k, row in rows.items())):
            raise SystemExit('控制器、时间或接收速率异常，检查上面的统计')
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
