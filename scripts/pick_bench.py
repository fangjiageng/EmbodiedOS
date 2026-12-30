"""每轮冷启动隔离的已知几何夹具，先保存证据，再停止自己启动的世界。"""
import argparse
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from ament_index_python.packages import get_package_prefix, get_package_share_path
from embodied_tools.pick import Client
from embodied_tools.pick_path import Recipe
import rclpy

from pick_evaluation import evaluate

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT/'data/runs/task12'
CONFIG = get_package_share_path('embodied_simulation')/'config/pick.yaml'
BAG = Path(get_package_prefix('embodied_bringup'))/'lib/embodied_bringup/observation_bag'


def fingerprint() -> str:
    # 记录模型、控制器、规划、检查器和独立判据。排除日志、结果及动态运行编号。
    digest = hashlib.sha256()
    for tree in ('ros2_ws/src', 'scripts'):
        for f in sorted((ROOT/tree).rglob('*')):
            if f.suffix in ('.yaml', '.sdf', '.xacro', '.py', '.cpp', '.srdf'):
                digest.update(str(f.relative_to(ROOT)).encode())
                digest.update(f.read_bytes())
    return digest.hexdigest()


@contextmanager
def owned(command, log):
    with log.open('w') as stream:
        child = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        try:
            yield child
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=10)
                raise
            if child.returncode:
                raise RuntimeError(f'{log} exit {child.returncode}')


def drive(path, case):
    c = Client()
    try:
        c.ready()
        scene = c.call('sync')
        (path/'scene.json').write_text(json.dumps(scene))
        if scene['diff'] or scene['revision'] != 1 or c.call('status')['status'] != 'IDLE':
            raise RuntimeError('初始状态异常')
        if case == 'preview':
            return c.follow(c.call('preview'))
        c.call('enable')

        def interrupt(s):
            target = 'APPROACH' if case == 'cancel-approach' else 'TEST_LIFT'
            if case not in ('cancel-approach', 'cancel-hold', 'revoke') or s['stage'] != target:
                return False
            if not s['moving']:
                return False
            # 等到实际在途，再按本轮 UUID 取消或撤销许可，不停掉其他目标。
            if case == 'cancel-approach' and abs(c.states[-1].joints.position[
                    c.states[-1].joints.name.index('arm_joint_5')]-1.3875) < .025:
                return False
            if case != 'cancel-approach' and c.states[-1].joints.position[
                    c.states[-1].joints.name.index('arm_joint_5')] < 1.19:
                return False
            c.call('cancel' if case == 'revoke' else 'cancel:'+s['run_id'])
            return True

        report = c.follow(c.call('step' if case == 'steps' else 'run'), interrupt)
        while report['status'] == 'WAITING' and case == 'steps':
            report = c.follow(c.call('next:'+report['run_id']+':'+report['stage']))
        (path/'online.json').write_text(json.dumps(report, ensure_ascii=False))
        # 确认撤权和真实停止。迟到或停稳未确认不得进入下一轮。
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            rclpy.spin_once(c.node, timeout_sec=.1)
            if c.states and not c.states[-1].enabled and c.states[-1].execution_state == 'IDLE':
                break
        else:
            raise RuntimeError('停止未确认')
        if case in ('cancel-hold', 'revoke'):
            # 撤权后只监听状态，保留额外一秒物理样本，禁止重发夹爪保持命令。
            from embodied_tools.system_health_monitor import seconds
            deadline = time.monotonic()+5.
            while seconds(c.states[-1].header.stamp) < report['end_s']+1.2:
                if time.monotonic() > deadline or c.states[-1].enabled:
                    raise RuntimeError('撤权后观测中断')
                rclpy.spin_once(c.node, timeout_sec=.05)
        if not report['stopped']:
            raise RuntimeError('停止超时')
        return report
    except BaseException:
        if c.pick.service_is_ready() and c.enable.service_is_ready():
            c.call('cancel')
        raise
    finally:
        c.close()


def trial(path, case, domain, bag):
    from contextlib import ExitStack

    path.mkdir()
    os.environ.update(ROS_DOMAIN_ID=str(domain), GZ_PARTITION='pick_'+uuid.uuid4().hex,
                      ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    for cmd in (['ros2', 'node', 'list', '--no-daemon', '--spin-time', '2'], ['gz', 'topic', '-l']):
        if subprocess.check_output(cmd, text=True, timeout=10).strip():
            raise RuntimeError('域或 Gazebo 分区已占用')
    layout = 'empty' if case == 'empty' else 'cube'
    launch = ['ros2', 'launch', 'embodied_bringup', 'bringup.launch.py',
              'world:=manipulation_lab', 'use_moveit:=true', 'use_sensors:=false',
              'pick_layout:='+layout]
    with ExitStack() as stack:
        stack.enter_context(owned(launch, path/'simulation.log'))
        if case not in ('preview', 'online'):
            stack.enter_context(owned([sys.executable, str(Path(__file__).with_name(
                'pick_evaluation.py')), str(path/'physics.json.gz')], path/'observer.log'))
        if bag:
            stack.enter_context(owned([str(BAG), 'record', '--arm-only', str(path/'bags')],
                                      path/'bag.log'))
        report = drive(path, case)
        (path/'online.json').write_text(json.dumps(report, ensure_ascii=False))
    result = dict(run_id=report['run_id'], case=case, domain=domain,
                  partition=os.environ['GZ_PARTITION'], online=report['status'],
                  stage=report['stage'], reason=report['reason'], physical='NOT RUN')
    if (path/'physics.json.gz').is_file():
        result.update(evaluate(path/'physics.json.gz', report, Recipe.load(CONFIG)))
    result.update(elapsed_s=report['end_s']-report['start_s'], stages=report['stages'],
                  stopped=report['stopped'], phase=report['phase'],
                  possible_load=report['possible_load'])
    for name in ('CLOSE', 'RELEASE'):
        rows = [r for r in report['samples'] if r[1] == name]
        if rows:
            result[name] = dict(width_mm=rows[-1][2]*1000, bits=rows[-1][4])
    result['accepted'] = (result['physical'] == 'PASS'
                          and report['status'] == 'RELEASED_PENDING_EVALUATION')
    if case == 'empty':
        result['control_ok'] = (result['physical'] == 'ABSENT' and report['stage'] == 'CLOSE'
                                and report['reason'] == 'EMPTY' and report['phase'] == 'world')
    if case in ('cancel-approach', 'cancel-hold', 'revoke'):
        command = report['commands'][-1]
        result['control_ok'] = (report['reason'] == ('DISABLED' if case == 'revoke' else 'CANCELED')
                                and command['stop_confirmed']
                                and command['result']['controller_status'] == 5)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('case', choices=['preview', 'online', 'steps', 'trial', 'empty',
                                         'cancel-approach', 'cancel-hold', 'revoke', 'five'])
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--bag', action='store_true')
    parser.add_argument('--domain', type=int, default=221)
    args = parser.parse_args()
    if (args.case != 'preview' and not args.execute) or not 1 <= args.domain <= 228:
        parser.error('仿真运动需 --execute 和空闲非零域')
    batch = RUNS/(args.case+'-'+uuid.uuid4().hex[:10])
    batch.mkdir(parents=True)
    digest = fingerprint()
    (batch/'config.yaml').write_bytes(CONFIG.read_bytes())
    print(batch, digest, flush=True)
    for i in range(5 if args.case == 'five' else 1):
        path = batch/str(i+1)
        row = dict(configuration=digest, round=i+1, accepted=False)
        try:
            if fingerprint() != digest:
                raise RuntimeError('冻结配置有变化')
            row.update(trial(path, args.case, args.domain+i, args.bag))
            if fingerprint() != digest and args.case == 'five':
                row['accepted'] = False
                raise RuntimeError('冻结配置有变化')
        except BaseException as exc:
            row['error'] = repr(exc)
            raise
        finally:
            with (batch/'results.jsonl').open('a') as out:
                print(json.dumps(row, ensure_ascii=False), file=out)
            print(row, flush=True)
        if args.case in ('online', 'preview'):
            return int(row['online'] == 'FAILED')
        if not row.get('control_ok', row['accepted']):
            return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
