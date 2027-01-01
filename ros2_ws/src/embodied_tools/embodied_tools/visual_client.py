"""一次请求保留一个 GoalHandle。Ctrl+C 或指定反馈点只取消自己的 UUID。"""
import argparse
import json
from pathlib import Path
import signal
import time

from embodied_interfaces.action import PickAndPlace
import rclpy
from rclpy.action import ActionClient
from rosidl_runtime_py.convert import message_to_ordereddict

from .pick import Client

ACTION = '/robot/pick_and_place'
CANCEL_AT = {'PLAN': 'ENTER', 'APPROACH': 'MOVING', 'TEST_LIFT': 'HELD', 'RETREAT': 'MOVING'}


def send(c: Client, cancel='', hook=None, target='red_cube', destination='right_tray',
         events=None) -> dict:
    if cancel and cancel not in CANCEL_AT:
        raise ValueError('未知取消阶段 ' + cancel)
    client = ActionClient(c.node, PickAndPlace, ACTION)
    if not client.wait_for_server(timeout_sec=6.):
        raise TimeoutError('ACTION_UNAVAILABLE')
    events = [] if events is None else events
    request = PickAndPlace.Goal(object_id=target, destination_id=destination)
    state = dict(stage='', detail='', manual=False)

    def record(event, **kw):
        row = dict(wall=time.monotonic(), event=event, **kw)
        events.append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)

    def feedback(msg):
        data = message_to_ordereddict(msg.feedback)
        state.update(data)
        record('feedback', **data)

    def manual(*_):
        state['manual'] = True

    old = signal.signal(signal.SIGINT, manual)
    try:
        future = client.send_goal_async(request, feedback_callback=feedback)
        rclpy.spin_until_future_complete(c.node, future, timeout_sec=6.)
        if not future.done():
            raise TimeoutError('UNKNOWN_ACCEPTANCE')
        handle = future.result()
        uid = bytes(handle.goal_id.uuid).hex()
        record('goal', id=uid, accepted=handle.accepted, goal=message_to_ordereddict(request))
        if not handle.accepted:
            return dict(accepted=False, status='REJECTED', trace_id=uid)
        result = handle.get_result_async()
        ack = None
        moving_since = None
        start = time.monotonic()
        while not result.done():
            rclpy.spin_once(c.node, timeout_sec=.04)
            if result.done():
                break
            if hook:
                hook(state, uid)
            elapsed = time.monotonic() - start
            if elapsed > 165:
                raise TimeoutError('UNKNOWN_RESULT ' + uid)
            trigger = cancel == state['stage'] and state['detail'] == CANCEL_AT.get(cancel)
            if trigger and cancel in ("APPROACH", "RETREAT"):
                moving_since = moving_since or time.monotonic()
                trigger = time.monotonic() - moving_since >= .95
            if ack is None and (state['manual'] or trigger or elapsed > 153):
                record('cancel_requested', id=uid, stage=state['stage'])
                ack = handle.cancel_goal_async()
                ack.add_done_callback(lambda f: record('cancel_reply', accepted=any(
                    g.goal_id == handle.goal_id for g in f.result().goals_canceling)))
        reply = result.result()
        outcome = dict(accepted=True, status=reply.status, **message_to_ordereddict(reply.result))
        record('result', **outcome)
        return outcome
    finally:
        signal.signal(signal.SIGINT, old)
        client.destroy()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cancel', choices=CANCEL_AT, default='')
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    client = Client()
    try:
        result = send(client, args.cancel)
        if args.report and result['accepted']:
            args.report.write_text(json.dumps(client.call('report'), ensure_ascii=False))
        return 0 if result.get('success') or result.get('code') == 'CANCELED' else 1
    finally:
        client.close()
