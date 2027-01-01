"""压缩已结束的请求记录，不连接 ROS 或 Gazebo。完整原帧、轨迹和物理流保留在运行目录。"""
import argparse
import json
from pathlib import Path

import numpy as np


def compact(path: Path) -> dict:
    def load(name):
        return json.loads((path / (name + '.json')).read_text())

    fixture = load('fixture')
    if not (path/'result.json').exists():
        incomplete = dict(directory=path.name, fixture=fixture, result='INCOMPLETE')
        if (path/'events.json').exists():
            events = load('events')
            if events:
                incomplete.update(first=events[0], last=events[-1])
        return incomplete
    result, events = load('result'), load('events')
    goal = next(e for e in events if e['event'] == 'goal')
    if not result['accepted']:
        return dict(directory=path.name, fixture=fixture, goal=goal['goal'], result=result,
                    rejection=load('rejection'))
    report = load('online')
    if not (goal['id'] == result['trace_id'] == report['run_id']):
        raise ValueError('请求编号不一致 ' + path.name)
    physics = load('physics') if (path/'physics.json').exists() else dict(physical='NOT RUN')
    data = dict(directory=path.name, fixture=fixture, goal=goal['goal'], result=result,
                physics=physics, attempts=report['attempts'], phase=report['phase'],
                stages=report['stages'], commands=[], timeline=[])
    data['control'] = [e for e in events if e['event'].startswith('cancel')]
    data['observations'] = sum(e['event'] in ('measurement', 'placement')
                               for e in report['timeline'])
    data['plans'] = sum(e['event'] == 'planned' for e in report['timeline'])
    if (path/'competition.json').exists():
        data['competition'] = load('competition')
    for event in report['timeline']:
        if event['event'] in ('enter', 'child_accepted'):
            continue
        entry = event.copy()
        if 'row' in entry and entry['row']:
            row = entry.pop('row')
            entry['evidence'] = {k: row[k] for k in ('status', 'quality', 'floor', 'face',
                                                       'tray', 'stamp_ns') if k in row}
        data['timeline'].append(entry)
    for cmd in report['commands']:
        if 'segment' in cmd:
            detail = cmd['result']
            data['commands'].append(dict(segment=cmd['segment'], plan=cmd['id'],
                                         child=detail.get('controller_id'), code=cmd['code'],
                                         status=detail.get('controller_status'), start=cmd['start'],
                                         end=cmd['end'], stop_confirmed=cmd['stop_confirmed'],
                                         cancel_ack=cmd.get('cancel_ack'),
                                         actual_B=detail.get('actual'), goal_B=detail.get('goal')))
        elif 'width' in cmd:
            data['commands'].append(dict(stage=cmd['stage'], target=cmd['width'],
                                         steps=len(cmd['steps']), last=cmd['steps'][-1:]))
    plans = [e for e in report['timeline'] if e['event'] == 'readback']
    if plans and 'start' in physics:
        p = plans[-1]
        data.update(center_P=p['center'], grasp_P=np.array(p['tcp'])[:3, 3].tolist(),
                    error_mm=float(np.linalg.norm(np.subtract(p['center'], physics['start']))*1000))
    discarded = {e['plan'] for e in report['timeline'] if e['event'] == 'discard'}
    sent = {c['id'] for c in report['commands'] if c.get('dispatched') and 'id' in c}
    if discarded & sent:
        raise ValueError('失效计划曾下发 ' + path.name)
    data['discarded'] = sorted(discarded)
    if data['control']:
        cancel = next((e for e in data['timeline'] if e['event'] == 'cancel_accepted'), None)
        if cancel:
            data.update(stop_latency_s=data['timeline'][-1]['wall'] - cancel['wall'],
                        stopped_joints=report['samples'][-1][5:])
            # 保存取消前与停稳后窗口内的最大单关节极差，避免只用终态判断运动。
            for key, end, window in [('before_cancel', cancel['sim'], .18),
                                     ('after_stop', report['samples'][-1][0], .21)]:
                samples = [s[5:] for s in report['samples'] if end-window < s[0] <= end]
                if len(samples) > 1:
                    data[key] = dict(samples=len(samples), window_s=window,
                                     max_range_rad=float(np.ptp(samples, axis=0).max()))
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('directories', nargs='+', type=Path)
    args = parser.parse_args()
    print(json.dumps([compact(d) for d in args.directories], allow_nan=False, indent=2))
