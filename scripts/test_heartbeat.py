"""用已安装的发布程序和真实订阅节点验证跨语言通信。"""

import signal
import subprocess
import time
import uuid
from collections.abc import Iterator
from contextlib import contextmanager

import pytest
import rclpy
from ros2run.api import get_executable_path
from std_msgs.msg import UInt64

from embodied_tools.heartbeat_subscriber import HeartbeatSubscriber


@pytest.fixture(scope='module')
def publisher() -> str:
    # 直接启动 ros2 run 所指的程序，避免中间包装进程干扰信号和退出码。
    path = get_executable_path(
        package_name='embodied_core', executable_name='heartbeat_publisher'
    )
    assert path, '未安装 heartbeat_publisher'
    return path


class RecordingSubscriber(HeartbeatSubscriber):
    def __init__(self) -> None:
        self.samples: list[tuple[int, float]] = []
        super().__init__()

    def on_heartbeat(self, message: UInt64) -> None:
        self.samples.append((message.data, time.monotonic()))
        super().on_heartbeat(message)


@contextmanager
def running_publisher(command: list[str]) -> Iterator[subprocess.Popen]:
    process = subprocess.Popen(command)
    try:
        yield process
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise


@pytest.mark.parametrize('hz', [1.0, 4.0])
def test_delivery_and_rate(publisher: str, hz: float) -> None:
    # 独立话题隔离其他测试或手工运行的节点。只对非默认组传入参数。
    remap = f'/embodiedos/dev/heartbeat:=/embodiedos/test/h{uuid.uuid4().hex}'
    args = ['--ros-args', '-r', remap]
    command = [publisher, *args]
    if hz != 1.0:
        command.extend(['-p', f'frequency_hz:={hz}'])

    rclpy.init(args=args)
    try:
        node = RecordingSubscriber()
        try:
            with running_publisher(command) as process:
                # 以首条消息作为发现成功的证据，不将启动耗时计入频率。
                deadline = time.monotonic() + 15
                while len(node.samples) < 5 and time.monotonic() < deadline:
                    assert process.poll() is None, '发布端提前退出'
                    rclpy.spin_once(node, timeout_sec=0.2)
                assert node.received_count == len(node.samples) == 5
                sequences, times = zip(*node.samples)
                assert all(b > a for a, b in zip(sequences, sequences[1:]))
                measured = (len(times) - 1) / (times[-1] - times[0])
                print(f'预期 {hz:g} Hz，实测 {measured:.3f} Hz，收到 {sequences}')
                assert measured == pytest.approx(hz, rel=0.20)
            assert process.returncode == 0
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize('value', ['0.0', '-1.0'])
def test_invalid_frequency(publisher: str, value: str) -> None:
    result = subprocess.run(
        [publisher, '--ros-args', '-p', f'frequency_hz:={value}'],
        capture_output=True, text=True, timeout=5,
    )
    assert result.returncode == 1, result.stderr
    assert 'frequency_hz must be finite and positive' in result.stderr + result.stdout
