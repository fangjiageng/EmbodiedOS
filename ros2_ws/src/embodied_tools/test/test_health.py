"""无仿真的健康判据，输入和墙钟按测试指定的顺序推进。"""
from concurrent.futures import Future
from types import SimpleNamespace

from diagnostic_msgs.msg import DiagnosticStatus as D
from embodied_tools.health import ClockWatch, ControllerWatch, Gate, worst


def test_clock_missing_frozen_and_reset():
    clock = ClockWatch(0.6)
    assert clock.state(1.) == 'clock_missing'
    assert not clock.feed(0., 1.)
    assert clock.state(1.1) == 'clock_zero'
    assert not clock.feed(5., 1.2)
    assert clock.state(1.7) == 'ok'
    clock.feed(5., 1.9)
    assert clock.state(2.) == 'clock_not_advancing'
    assert clock.state(2.6) == 'clock_missing'
    assert clock.feed(0.2, 2.7)
    assert clock.state(2.75) == 'ok'


def test_priority_and_distinct_recovery():
    assert worst([D.STALE, D.ERROR, D.WARN]) == D.ERROR
    gate = Gate(3)
    for _ in range(5):
        assert not gate.ready(True, (1, 10))
    assert not gate.ready(True, (2, 10))
    assert not gate.ready(True, (2, 11))
    assert gate.ready(True, (3, 12))
    assert gate.ready(True, (3, 12))
    assert not gate.ready(False, (4, 13))
    assert not gate.ready(True, (4, 14))


class Service:
    available = False

    def __init__(self):
        self.pending = []

    def service_is_ready(self):
        return self.available

    def call_async(self, request):
        assert not self.pending
        f = Future()
        self.pending.append(f)
        return f

    def remove_pending_request(self, future):
        if future in self.pending:
            self.pending.remove(future)

    def respond(self, state):
        controllers = [SimpleNamespace(name='arm', state=state)] if state else []
        self.pending.pop().set_result(SimpleNamespace(controller=controllers))


def test_single_service_request_and_obsolete_reply():
    client = Service()
    w = ControllerWatch(client, ['arm'], 1., 1.5, 2.)
    assert w.poll(0)[1] == 'service_unavailable'
    client.available = True
    assert w.poll(1)[1] == 'waiting'
    old = client.pending[0]
    w.poll(2)
    assert len(client.pending) == 1
    assert w.poll(2.6)[1] == 'timeout'
    if not old.cancelled():
        old.set_result(SimpleNamespace(controller=[]))
    assert w.poll(2.7)[1] == 'timeout'
    client.respond('inactive')
    assert w.poll(3)[1] == 'inactive'
    w.poll(4)
    client.respond(None)
    assert w.poll(4.1)[1] == 'missing'
    w.poll(5.2)
    client.respond('active')
    assert w.poll(5.3)[0] == D.OK
    w.poll(6.3)
    assert w.poll(7.4)[1] == 'result_stale'
    w.reset()
    assert not client.pending
    assert w.poll(8)[1] == 'waiting'
