"""独立侧桌试验夹具。仅在自建世界停车时放置动态方块，不向任务端传递坐标。"""
import argparse
import json
import os
from pathlib import Path
import time
from xml.etree import ElementTree as ET

from embodied_tools.lab_world import Commands, Entity, EntityFactory
from embodied_tools.pick import Client
import rclpy

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / 'ros2_ws/src/embodied_simulation'
LAYOUTS = {
    'dev': (.04, -.315), 'left': (.028, -.303), 'middle': (.060, -.324),
    'right': (.095, -.296), 'outside': (.218, -.35), 'blue': (.04, -.315),
    'pair': (.03, -.315), 'empty': None, 'tray': (-.155, -.325)
}


def spawn(cmd, name, xy, blue=False):
    obj = ET.parse(SIM / 'worlds/manipulation_lab.sdf').find("world/model[@name='cube']")
    obj.set('name', name)
    obj.find('pose').text = f'{xy[0]} {xy[1]} .21 0 0 0'
    link = obj.find('link')
    link.set('name', name + '_body')
    for part in ('ambient', 'diffuse'):
        link.find('visual/material/' + part).text = (
            '.05 .18 .84 1' if blue else '.84 .028 .018 1')
    sensor = ET.SubElement(link, 'sensor', name='touch', type='contact')
    ET.SubElement(ET.SubElement(sensor, 'contact'), 'collision').text = 'cube_body_collision'
    sdf = '<sdf version="1.11">' + ET.tostring(obj, encoding='unicode') + '</sdf>'
    cmd.request('create', EntityFactory(name=name, sdf=sdf, allow_renaming=False))


def arrange(c, name, barrier=False):
    if os.environ.get('GZ_PARTITION') != 'vp15_' + os.environ['ROS_DOMAIN_ID']:
        raise RuntimeError('仅在独立 vp15 仿真中运行')
    status = c.call('status')
    if (status['moving'] or status['stage'] != ('PLAN' if barrier else 'IDLE')
            or (barrier and not status.get('barrier'))):
        raise RuntimeError('夹具未获静止窗口')
    if barrier:
        wait_sim(c, .5)
    if len(c.states) < 3 or any(not s.base_stopped or not s.controllers_ready or
                           s.execution_state != 'IDLE' or s.enabled != barrier
                           for s in list(c.states)[-3:]):
        raise RuntimeError('未停车或许可状态异常')
    cmd = Commands()
    cmd.read(True)
    if barrier:
        cmd.request('remove', Entity(name='cube', type=Entity.MODEL))
        wait_sim(c, .32)
    xy = LAYOUTS[name]
    if xy:
        spawn(cmd, 'cube', xy, name == 'blue')
    if name == 'pair':
        spawn(cmd, 'duplicate', (.122, -.315))
    wait_sim(c, .85)


def wait_sim(c, seconds):
    stop = time.monotonic() + 3.
    while not c.states:
        if time.monotonic() > stop:
            raise TimeoutError("状态中断")
        rclpy.spin_once(c.node, timeout_sec=.1)
    def stamp():
        msg = c.states[-1].header.stamp
        return msg.sec + msg.nanosec * 1.e-9
    end = stamp() + seconds
    # 录包和软件渲染会使仿真慢于墙钟。布置阶段允许降速，仍须收到推进的源时间。
    stop = time.monotonic() + max(6., seconds * 5.)
    while stamp() < end:
        if time.monotonic() > stop:
            raise TimeoutError('仿真时钟未推进')
        rclpy.spin_once(c.node, timeout_sec=.1)


def run(args, path):
    import subprocess
    import sys
    from contextlib import ExitStack
    import yaml
    from embodied_tools.visual_client import send
    from embodied_tools.pick_path import Recipe
    from pick_bench import BAG, fingerprint, owned
    from pick_evaluation import evaluate

    os.environ.update(ROS_DOMAIN_ID=str(args.domain), GZ_PARTITION=f'vp15_{args.domain}',
                      ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    for cmd in (['ros2', 'node', 'list', '--no-daemon', '--spin-time', '2'], ['gz', 'topic', '-l']):
        if subprocess.check_output(cmd, text=True, timeout=12).strip():
            raise RuntimeError('域或分区已占用')
    launch = ['ros2', 'launch', 'embodied_bringup', 'bringup.launch.py',
              'world:=manipulation_lab', 'use_moveit:=true', 'pick_layout:=visual',
              'capture_dir:=' + str(path/'frames')]
    spec = dict(vars(args), fingerprint=fingerprint())
    (path/'fixture.json').write_text(json.dumps(spec))
    events = []
    with ExitStack() as stack:
        child = stack.enter_context(owned(launch, path/'simulation.log'))
        c = Client()
        stack.callback(c.close)
        c.ready()
        if child.poll() is not None:
            raise RuntimeError('启动失败')
        wait_sim(c, .55)
        arrange(c, args.layout)
        if args.bag:
            recorder = stack.enter_context(owned([str(BAG), 'record', str(path/'bags')],
                                                 path/'bag.log'))
            end = time.monotonic() + 16.
            while time.monotonic() < end and recorder.poll() is None:
                if "Subscribed to topic '/camera/image_raw'" in (path/'bag.log').read_text():
                    break
                rclpy.spin_once(c.node, timeout_sec=.1)
            else:
                raise TimeoutError('录制未就绪')
            # 录制订阅发现会短暂增加负载，重新积累连续停车窗口后再同步。
            c.ready()
        scene = c.call('sync')
        if 'cube' in scene['objects'] or scene['diff']:
            raise RuntimeError('非空初始场景')
        (path/'scene.json').write_text(json.dumps(scene))
        if not args.execute:
            return
        if not args.online:
            stack.enter_context(owned([sys.executable, str(Path(__file__).with_name(
                'pick_evaluation.py')), str(path/'physics.json.gz')], path/'observer.log'))
        if args.move:
            c.call('arm_barrier')
        wait_sim(c, 3.5 if args.bag else 1.5)
        c.call('enable')
        fired = set()

        def hook(state, uid):
            if args.move and 'move' not in fired and state['detail'] == 'BARRIER':
                fired.add('move')
                arrange(c, args.move, True)
                c.call('resume:' + uid)
            if args.revoke and 'disable' not in fired and state['stage'] == 'APPROACH' and (
                    state['detail'] == 'MOVING'):
                fired.add('disable')
                c.call('cancel')
            if args.concurrent and 'race' not in fired and state['stage'] == 'PLAN':
                fired.add('race')
                competition(c, path)

        try:
            outcome = send(c, args.cancel, hook, events=events)
            if not outcome['accepted']:
                # 已占用托盘会先触发底板接触保护。原生拒绝没有任务报告或普通 Result。
                status = c.call('status')
                c.call('cancel')
                (path/'rejection.json').write_text(json.dumps(status))
                (path/'result.json').write_text(json.dumps(outcome))
                print(outcome, status, flush=True)
                return (args.layout == 'tray' and status['contacts'] == 4
                        and not status['moving'] and status['status'] == 'IDLE')
            report = c.call('report')
            (path/'online.json').write_text(json.dumps(report, ensure_ascii=False))
            (path/'result.json').write_text(json.dumps(outcome, ensure_ascii=False))
            wait_sim(c, 1.4)
            if c.states[-1].enabled:
                raise RuntimeError('许可仍开启')
        except BaseException:
            c.call('cancel')
            raise
        finally:
            (path/'events.json').write_text(json.dumps(events, ensure_ascii=False))
    physics = dict(physical='NOT RUN')
    if not args.online:
        params = yaml.safe_load((SIM/'config/visual_pick.yaml').read_text())
        # 换位轮的评测从新布局已经停稳的第二次观测开始。原始全程记录另存。
        scored = report.copy()
        start = LAYOUTS[args.layout]
        if args.move and sum(s['stage'] == 'OBSERVE' for s in report['stages']) == 2:
            scored['start_s'] = [s['start'] for s in report['stages'] if s['stage'] == 'OBSERVE'][-1]
            start = LAYOUTS[args.move]
        cfg = Recipe(**params, start=[*start, .195] if start else None)
        physics = evaluate(path/'physics.json.gz', scored, cfg)
        (path/'physics.json').write_text(json.dumps(physics))
    print(outcome, physics, flush=True)
    if args.cancel:
        return (outcome['status'] == 5 and outcome['stop_confirmed']
                and outcome['failed_stage'] == args.cancel
                and any(e['event'] == 'cancel_reply' and e['accepted'] for e in events))
    if args.revoke or args.layout in ('empty', 'pair', 'blue', 'outside', 'tray') or args.move == 'outside':
        expected = {'empty': 'NO_RED', 'blue': 'NO_RED', 'pair': 'AMBIGUOUS',
                    'outside': 'OUTSIDE_WORKSPACE', 'tray': 'TRAY_OCCUPIED_OR_OCCLUDED'}
        reason = 'DISABLED' if args.revoke else expected[args.move or args.layout]
        return (outcome['status'] == 6 and outcome['stop_confirmed']
                and outcome['code'] == reason and report['attempts'] == 0)
    return outcome['success'] and (args.online or physics['physical'] == 'PASS')


def competition(c, path):
    from embodied_interfaces.action import MoveToPreset, SetGripperWidth, PickAndPlace
    from rclpy.action import ActionClient
    replies = {}
    for action, name, request in (
            (PickAndPlace, 'pick_and_place', PickAndPlace.Goal(
                object_id='red_cube', destination_id='right_tray')),
            (MoveToPreset, 'move_to_preset', MoveToPreset.Goal(preset_name='stowed')),
            (SetGripperWidth, 'set_gripper_width', SetGripperWidth.Goal(width_m=.076))):
        client = ActionClient(c.node, action, '/robot/' + name)
        if not client.wait_for_server(timeout_sec=2.):
            raise RuntimeError(name)
        f = client.send_goal_async(request)
        rclpy.spin_until_future_complete(c.node, f, timeout_sec=3.)
        if not f.done() or f.result().accepted:
            raise RuntimeError('未确认拒绝 ' + name)
        replies[name] = 'REJECTED'
        client.destroy()
    replies['original'] = c.call('status')
    (path/'competition.json').write_text(json.dumps(replies))


if __name__ == '__main__':
    import uuid
    parser = argparse.ArgumentParser()
    parser.add_argument('layout', choices=LAYOUTS)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--execute', action='store_true')
    group.add_argument('--arrange-only', action='store_true')
    parser.add_argument('--domain', type=int, default=222)
    parser.add_argument('--move', choices=('middle', 'outside'))
    parser.add_argument('--cancel', choices=('APPROACH', 'TEST_LIFT', 'RETREAT', 'PLAN'), default='')
    parser.add_argument('--bag', action='store_true')
    parser.add_argument('--concurrent', action='store_true')
    parser.add_argument('--revoke', action='store_true')
    parser.add_argument('--online', action='store_true')
    args = parser.parse_args()
    if not 1 <= args.domain <= 228:
        parser.error('domain 取 1 到 228')
    if args.arrange_only:
        if str(args.domain) != os.environ.get('ROS_DOMAIN_ID'):
            parser.error('请先核对本次 ROS_DOMAIN_ID 与 --domain')
        client = Client()
        try:
            client.ready()
            wait_sim(client, .6)
            arrange(client, args.layout)
        finally:
            client.close()
        raise SystemExit(0)
    path = ROOT/'data/runs/task15'/(args.layout+'-'+uuid.uuid4().hex[:10])
    path.mkdir(parents=True)
    print(path, flush=True)
    passed = run(args, path)
    raise SystemExit(int(passed is False))
