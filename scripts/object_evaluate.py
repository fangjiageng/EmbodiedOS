"""只读评分。通过物理盒的八个角独立生成二维参考，按首帧匹配，不向检测器回传。"""
import argparse
from itertools import product
import json
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
import yaml

from embodied_perception.geometry import Frame

PLAN = yaml.safe_load((Path(__file__).resolve().parents[1]
                       / 'ros2_ws/src/embodied_simulation/config/vision.yaml').read_text())


def reference_box(frame: Frame, entity: dict) -> list:
    """仅对完整且不相互遮挡的正常方块打框。相机投影模型共享，物体位姿独立。"""
    box = np.array(list(product((-.5, .5), repeat=3))) * entity['size']
    optical = np.linalg.inv(frame.bc) @ entity['base']
    uvz = (frame.k @ optical[:3] @ np.c_[box, np.ones(8)].T).T
    uv = uvz[:, :2] / uvz[:, 2:]
    return np.r_[uv.min(0), np.ptp(uv, axis=0)].tolist()


def iou(a: list, b: list) -> float:
    x, y, w, h = a
    u, v, p, q = b
    area = max(0, min(x + w, u + p) - max(x, u)) * max(0, min(y + h, v + q) - max(y, v))
    return area / (w * h + p * q - area)


def match(rows: list, boxes: list) -> dict:
    predicted = [row for row in rows if 'object' in row]
    scores = np.array([[iou(row['bbox'], box) for box in boxes] for row in predicted])
    if not predicted or not boxes:
        return {}
    return {predicted[i]['id']: (int(j), scores[i, j])
            for i, j in zip(*linear_sum_assignment(-scores)) if scores[i, j] >= PLAN['iou']}


def score(path: Path, primary: bool, performance: list) -> dict:
    refs = json.loads((path / 'reference.json').read_text())
    stream = [json.loads(line) for line in (path / 'stream.jsonl').read_text().splitlines()]
    rows = [r for r in stream if 'stamp_ns' in r]
    if len(rows) != PLAN['frames'] or len(refs) != len(rows):
        raise ValueError('INCOMPLETE ' + path.name)
    keys = [r['frame_key'] for r in rows]
    stamps = [r['stamp_ns'] for r in rows]
    if set(keys) != refs.keys() or sorted(set(stamps)) != stamps:
        raise ValueError('MISMATCH ' + path.name)
    performance.extend(rows)
    first = rows[0]
    key = keys[0]
    entities = [e for e in refs[key]['entities'] if e['kind'] in ('cube', 'gloss', 'dark')]
    frame = Frame.load(path / 'frames' / key / (key + '.npz'))
    expected = primary or path.name in PLAN['positive_controls']
    case = dict(name=path.name, frames=keys, status=first['status'], expected=expected,
                reasons=[c['reason'] for c in first['components']], matches=first['count'],
                accepted=first['geometry_ok'], consistent=all(
                    r['status'] == first['status'] for r in rows),
                dropped=rows[-1]['dropped'],
                events=[r['status'] for r in stream if 'stamp_ns' not in r],
                update_ms=first['age_ms'], startup_s=first['elapsed_s'],
                wall_span_s=rows[-1]['elapsed_s'] - first['elapsed_s'])
    case['period_ms'] = (np.diff(stamps) / 1.e6).tolist()
    if primary or path.name in PLAN['detection_controls']:
        boxes = [reference_box(frame, e) for e in entities] if path.name != 'gone' else []
        pairs = match(first['components'], boxes)
        case.update(boxes=boxes, tp=len(pairs), fn=len(boxes) - len(pairs),
                    fp=sum('object' in c for c in first['components']) - len(pairs))
        if expected and first.get('selected') in pairs:
            j, overlap = pairs[first['selected']]
            row = first['components'][first['selected']]
            ref = np.array(entities[j]['base'])[:3, 3]
            xyz = np.array(row['object']['xyz'])
            err = (xyz - ref) * 1000
            case.update(iou=overlap, reference=ref.tolist(), xyz=xyz.tolist(), bbox=row['bbox'],
                        top=row['top'], delta_mm=err.tolist(), planar_mm=np.linalg.norm(err[:2]),
                        normal_mm=abs(err[2]), closure_mm=abs(err[0]),
                        distance_mm=np.linalg.norm(err),
                        checks=first['checks'], candidate=first.get('candidate'))
            if row['box_sample'] is not None:
                case['box_error_mm'] = np.linalg.norm(row['box_sample'] - ref) * 1000
            case['top_error_mm'] = np.linalg.norm(row['top'] - ref - [0, 0, .030]) * 1000
            if all(r['localized'] for r in rows):
                locations = [r['components'][r['selected']]['object']['xyz'] for r in rows]
                case['jitter_mm'] = max(np.linalg.norm(locations - xyz, axis=1)) * 1000
    case['correct'] = ('distance_mm' in case and case['accepted'] if expected
                       else not case['accepted'])
    return case


def evaluate(path: Path) -> dict:
    perf = []
    normal = [score(path / name, True, perf) for name in PLAN['positions']]
    controls = [score(path / name, False, perf) for name in PLAN['controls']]
    cases = normal + controls
    tp, fp, fn = [sum(r.get(k, 0) for r in cases) for k in ('tp', 'fp', 'fn')]
    valid = [r for r in normal if 'distance_mm' in r]
    stats = dict(total=len(normal), detected=sum(r['tp'] for r in normal), localized=len(valid),
                 geometry=sum(r['correct'] for r in normal), tp=tp, fp=fp, fn=fn,
                 precision=tp / (tp + fp) if tp + fp else None,
                 recall=tp / (tp + fn) if tp + fn else None,
                 rejected=sum(not r['expected'] and not r['accepted'] for r in controls),
                 reject_total=sum(not r['expected'] for r in controls),
                 false_accept=[r['name'] for r in cases if r['accepted'] and not r['correct']],
                 false_reject=[r['name'] for r in cases if r['expected'] and not r['accepted']])
    if valid:
        err = np.array([r['distance_mm'] for r in valid])
        stats.update(mean_mm=err.mean(), rmse_mm=np.sqrt(np.mean(err**2)), maximum_mm=err.max(),
                     worst=valid[err.argmax()]['name'], bias_mm=np.mean(
                         [r['delta_mm'] for r in valid], axis=0).tolist(),
                     max_closure_mm=max(r['closure_mm'] for r in valid),
                     max_normal_mm=max(r['normal_mm'] for r in valid),
                     jitter_mm=max((r['jitter_mm'] for r in valid if 'jitter_mm' in r),
                                   default=None))
    duration = sum(r['wall_span_s'] for r in cases)
    periods = [d for r in cases for d in r['period_ms']]
    timing = {name: np.percentile([r[name] for r in perf], [50, 95, 100]).tolist()
              for name in ('processing_ms', 'age_ms')}
    timing.update(frames=len(perf), dropped=sum(r['dropped'] for r in cases),
                  observed_hz_sim=1000 / np.mean(periods),
                  processed_hz_wall=len(periods) / duration,
                  missing_intervals=sum(max(0, round(d * .015) - 1) for d in periods))
    passed = (all(r['correct'] and r['consistent'] for r in cases) and fp == fn == 0
              and len(valid) == len(normal) and all(r['distance_mm'] <= PLAN['max_error_mm']
              and r['closure_mm'] <= 1000 * perf[0]['config']['visual']
              and r['normal_mm'] <= 1000 * perf[0]['config']['vertical'] for r in valid))
    return dict(plan=PLAN['version'], config=perf[0]['config'], calibration=perf[0]['calibration'],
                summary=stats, timing=timing, positions=normal, controls=controls,
                passed=bool(passed))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    report = evaluate(args.directory)
    (args.directory / 'results.json').write_text(json.dumps(report, allow_nan=False,
                                                            indent=2) + '\n')
    print(report['summary'], report['timing'], 'PASS' if report['passed'] else 'FAIL')
    raise SystemExit(int(not report['passed']))
