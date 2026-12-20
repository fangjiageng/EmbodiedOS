"""不依赖执行器调度顺序的健康判据，所有传入的 wall 都是单调秒。"""

from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticStatus as D


def worst(levels: list[bytes]) -> bytes:
    # STALE 的枚举值比 ERROR 大，但有效数据已明确报告的故障优先。
    return next((v for v in (D.ERROR, D.STALE, D.WARN) if v in levels), D.OK)


class Gate:
    def __init__(self, required: int):
        self.required = required
        self.count = 0
        self.previous = None

    def ready(self, healthy: bool, evidence: tuple) -> bool:
        if not healthy:
            self.count = 0
            self.previous = None
        elif self.previous is None or all(a != b for a, b in zip(evidence, self.previous)):
            self.count = min(self.required, self.count + 1)
            self.previous = evidence
        return self.count >= self.required


class ClockWatch:
    def __init__(self, timeout: float):
        self.timeout = timeout
        self.stamp = 0.
        self.received = self.changed = None

    def feed(self, stamp: float, wall: float) -> bool:
        reset = stamp < self.stamp
        if self.received is None or stamp != self.stamp:
            self.changed = wall
        self.stamp, self.received = stamp, wall
        return reset

    def state(self, wall: float) -> str:
        if self.received is None or wall - self.received > self.timeout:
            return 'clock_missing'
        if not self.stamp:
            return 'clock_zero'
        if wall - self.changed > self.timeout:
            return 'clock_not_advancing'
        return 'ok'


class ControllerWatch:
    """异步发送，下一次检查再读完成的 Future。旧请求不持有写回缓存的回调。"""

    def __init__(self, client, names: list[str], period: float,
                 timeout: float, max_age: float):
        self.client, self.names = client, names
        self.period, self.timeout, self.max_age = period, timeout, max_age
        self.pending = None
        self.reset()

    def reset(self) -> None:
        if self.pending is not None:
            self.client.remove_pending_request(self.pending)
            self.pending.cancel()
        self.pending = None
        self.sent = float('-inf')
        self.result_at = None
        self.states = {}
        self.fault = 'waiting'

    def poll(self, wall: float) -> tuple[bytes, str]:
        if not self.client.service_is_ready():
            self.reset()
            return D.STALE, 'service_unavailable'
        if self.pending is not None:
            if wall - self.sent >= self.timeout:
                self.reset()
                self.fault = 'timeout'
            elif self.pending.done():
                reply = self.pending
                self.pending = None
                if reply.exception() is not None:
                    self.fault = 'service_error'
                else:
                    self.result_at = wall
                    self.states = {c.name: c.state for c in reply.result().controller}
                    self.fault = ''
        if self.pending is None and wall - self.sent >= self.period:
            self.pending = self.client.call_async(ListControllers.Request())
            self.sent = wall
        if self.fault:
            return (D.WARN if self.fault == 'waiting' else D.STALE), self.fault
        if wall - self.result_at > self.max_age:
            return D.STALE, 'result_stale'
        if any(name not in self.states for name in self.names):
            return D.ERROR, 'missing'
        if any(self.states[name] != 'active' for name in self.names):
            return D.ERROR, 'inactive'
        return D.OK, 'ok'
