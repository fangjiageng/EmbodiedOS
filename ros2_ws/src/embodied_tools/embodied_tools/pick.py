"""显式的一轮或单步客户端。服务无响应时不重发运动请求。"""
import argparse
from collections import deque
import json
from pathlib import Path
import time

from embodied_control.isolation import isolate
from embodied_interfaces.msg import RobotState
from embodied_interfaces.srv import ManageScene
import rclpy
from std_srvs.srv import SetBool

from .arm_plan import wait_for_preview


class Client:
    def __init__(self):
        isolate()
        rclpy.init()
        self.node = rclpy.create_node('pick_client')
        self.states = deque(maxlen=20)
        self.node.create_subscription(
            RobotState, '/robot/state', lambda msg: self.states.append(msg), 10)
        self.scene = self.node.create_client(ManageScene, '/robot/scene')
        self.pick = self.node.create_client(ManageScene, '/robot/pick')
        self.enable = self.node.create_client(SetBool, '/robot/set_enabled')

    def close(self):
        self.node.destroy_node()
        rclpy.try_shutdown()

    def call(self, op):
        client = self.pick
        req = ManageScene.Request(operation=op)
        if op in ('sync', 'show'):
            client = self.scene
        if op in ('enable', 'cancel'):
            client = self.enable
            req = SetBool.Request(data=op == 'enable')
        if not client.wait_for_service(timeout_sec=5.):
            raise RuntimeError('服务不可用 '+client.srv_name)
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=16.)
        if not future.done():
            raise TimeoutError('应答未知，禁止重发 '+op)
        res = future.result()
        detail = res.message if client is self.enable else res.detail
        if not res.success:
            raise RuntimeError(op+' '+detail)
        return detail if client is self.enable else json.loads(detail)

    def ready(self):
        until = time.monotonic()+45.
        while time.monotonic() < until:
            rclpy.spin_once(self.node, timeout_sec=.1)
            if self.states and self.states[-1].reason == 'DISABLED':
                wait_for_preview(self.node, self.states)
                return
        raise TimeoutError('未就绪 '+(self.states[-1].reason if self.states else 'NO_STATE'))

    def follow(self, status, interrupt=None):
        deadline = time.monotonic()+115.
        last = None
        while status['status'] == 'ACTIVE':
            if status['stage'] != last:
                print(status, flush=True)
                last = status['stage']
            if time.monotonic() >= deadline:
                self.call('cancel')
                raise TimeoutError('阶段超时，已撤销许可')
            if interrupt and interrupt(status):
                interrupt = None
            rclpy.spin_once(self.node, timeout_sec=.1)
            new = self.call('status')
            if new['run_id'] != status['run_id']:
                raise RuntimeError('会话已失效')
            status = new
        print(status, flush=True)
        return self.call('report')


OPERATIONS = ('sync', 'show', 'preview', 'enable', 'step', 'next', 'run', 'cancel', 'status',
              'report', 'disable')


def command(c: Client, operation: str, output: Path) -> int:
    op = operation
    if op == 'disable':
        print(c.call('cancel'))
        return 0
    if op in ('sync', 'show', 'preview', 'enable', 'run', 'step', 'next'):
        wait_for_preview(c.node, c.states)
    if op == 'cancel':
        op = 'cancel:'+c.call('status')['run_id']
    if op == 'next':
        state = c.call('status')
        op = 'next:'+state['run_id']+':'+state['stage']
    result = c.call(op)
    if operation in ('run', 'step', 'next', 'preview'):
        result = c.follow(result)
    elif op != 'report':
        print(result)
        return 0
    if not result.get('run_id'):
        raise ValueError('尚无任务记录')
    output.mkdir(exist_ok=True, parents=True)
    dest = output/(result['run_id']+'-'+result['stage']+'.json')
    dest.write_text(json.dumps(result, ensure_ascii=False))
    print(dest)
    return int(result['status'] == 'FAILED')


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=(*OPERATIONS, 'session'))
    parser.add_argument('--output', type=Path, default=Path('data/runs/task12'))
    args = parser.parse_args()
    c = Client()
    try:
        if args.operation != 'session':
            return command(c, args.operation, args.output)
        print('逐条输入', *OPERATIONS, 'quit')
        while True:
            op = input('pick> ').strip()
            if op == 'quit':
                c.call('cancel')
                return 0
            if op in OPERATIONS:
                try:
                    command(c, op, args.output)
                except (ValueError, RuntimeError) as exc:
                    print(exc)
    except (KeyboardInterrupt, EOFError, TimeoutError) as exc:
        print('中断，申请撤权并检查状态', exc)
        if c.enable.service_is_ready():
            c.call('cancel')
        return 1
    finally:
        c.close()


if __name__ == '__main__':
    raise SystemExit(main())
