"""离线比较可见面中心。颜色分组和对角线交点仅使用 RGB，独立于参考模型。"""
import argparse
from dataclasses import replace
import json
from pathlib import Path

import cv2
import numpy as np

from embodied_perception.geometry import Frame, apply, locate_pixel

# 固定工况先验门限，单位 mm。不要用评测残差改写相机内外参。
RMSE_LIMIT, MAX_LIMIT, VERTICAL_LIMIT = 2., 3., 2.
IDS = [r + str(c) for r in 'HNMF' for c in range(3 if r == 'H' else 5)]


def centers(mask: np.ndarray) -> list:
    """只取可见顶面或前面，透视四边形的对角线交点保持物理中心投影。"""
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    found = []
    for contour in contours:
        if cv2.contourArea(contour) < 100:
            continue
        corners = cv2.approxPolyDP(contour, 1., True).reshape(-1, 2)
        # 立靶背光时前面和侧面同色，形成带凹角的六边形。正面的两条
        # 水平边仍然完整，排除侧面后再找交点，不能对合并轮廓取中心。
        if len(corners) == 6:
            horizontal = [sorted([a.tolist(), b.tolist()]) for a, b in
                          zip(corners, np.roll(corners, 1, axis=0))
                          if abs(a[1] - b[1]) <= 1 and abs(a[0] - b[0]) >= 12]
            if len(horizontal) == 2:
                first, second = horizontal
                corners = np.array(first + second[::-1], dtype=np.int32)
        if len(corners) != 4 or not cv2.isContourConvex(corners):
            continue
        a, b, c, d = np.c_[corners, np.ones(4)]
        p = np.cross(np.cross(a, c), np.cross(b, d))
        if abs(p[2]) > 1.e-8:
            found.append((p[:2] / p[2]).tolist())
    return found


def detect(rgb: np.ndarray) -> dict:
    r, g, b = np.moveaxis(rgb, -1, 0)
    # 本场景由明亮洋红顶面和深青前表面组成。完整行才编号，缺块拒绝整行。
    elevated = centers((r < 15) & (g > 80) & (g < 115) & (b > 80))
    flat = centers((r > 180) & (b > 180) & (g < 15))
    result = {}
    if len(elevated) == 3:
        result.update({'H' + str(i): p for i, p in enumerate(sorted(elevated))})
    if len(flat) == 15:
        ordered = sorted(flat, key=lambda p: -p[1])
        for start, row in zip((0, 5, 10), 'NMF'):
            group = ordered[start:start + 5]
            if group[0][1] - group[-1][1] < 6:
                result.update({row + str(i): p for i, p in enumerate(sorted(group))})
    return result


def statistics(rows: list) -> dict:
    valid = [r for r in rows if r['ok']]
    result = dict(total=len(rows), valid=len(valid))
    if valid:
        e = np.array([r['delta_mm'] for r in valid])
        norm = np.linalg.norm(e, axis=1)
        result.update(bias_mm=e.mean(axis=0).tolist(), mae_mm=abs(e).mean(axis=0).tolist(),
                      rmse_mm=float(np.sqrt(np.mean(norm**2))), max_mm=float(max(norm)),
                      max_vertical_mm=float(max(abs(e[:, 2]))), worst=valid[np.argmax(norm)]['id'])
    result['pass'] = bool(valid and len(valid) == len(rows) and result['rmse_mm'] <= RMSE_LIMIT
                          and result['max_mm'] <= MAX_LIMIT
                          and result['max_vertical_mm'] <= VERTICAL_LIMIT)
    return result


def measure(frame: Frame, pixels: dict, ref: dict, names: list) -> dict:
    rows = []
    for name in names:
        row = dict(id=name, stamp_ns=frame.stamps[0], reference=ref[name], ok=False)
        rows.append(row)
        if name not in pixels:
            row['reason'] = 'FACE_NOT_DETECTED'
            continue
        hit = locate_pixel(frame, *pixels[name])
        fields = ('ok', 'uv', 'median_m', 'depth_m', 'fraction', 'mad_m', 'count',
                  'camera', 'base', 'reason', 'roundtrip_px')
        row.update({k: hit[k] for k in fields if k in hit})
        if not hit['ok']:
            continue
        delta = (np.array(hit['base']) - ref[name]) * 1000
        u, v = hit['uv']
        row.update(delta_mm=delta.tolist(), horizontal_mm=float(np.linalg.norm(delta[:2])),
                   vertical_mm=float(abs(delta[2])), distance_mm=float(np.linalg.norm(delta)),
                   region='edge' if abs(u - 320) >= 200 or abs(v - 240) >= 160 else 'center')
    return dict(rows=rows, summary=statistics(rows))


def edges(frame: Frame, pixels: dict) -> list:
    """同一扫描线的可见物体外边缘与深度阶跃，不把前面和侧面交界当遮挡轮廓。"""
    rgb, z = frame.rgb, frame.depth
    out = []
    for name, (u, v) in pixels.items():
        x, y = round(u), round(v)
        r, g, b = rgb[y].T
        active = (r < 15) & (g > 70) & (b > 70) if name[0] == 'H' else (
            (r > 70) & (g < 15) & (b > 70))
        for sign in (-1, 1):
            a = x
            while 0 < a < len(active) - 1 and active[a]:
                a += sign
            # 在 RGB 轮廓附近查最近的独立深度跳变，容许亚像素栅格差。
            edge = a - (sign > 0)
            start = max(0, edge - 4)
            depth = z[y, start:edge + 6]
            jumps = np.flatnonzero((np.abs(np.diff(depth)) > .008)
                                   & np.isfinite(depth[:-1]) & np.isfinite(depth[1:]))
            diff = None if not len(jumps) else int(start + jumps[np.argmin(
                abs(start + jumps - edge))] - edge)
            out.append(dict(id=name, v=y, rgb_u=edge + .5, offset_px=diff))
    return out


def overlay(frame: Frame, report: dict, dest: Path) -> None:
    image = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
    for row in report['nominal']['rows']:
        if 'uv' not in row:
            continue
        x, y = map(round, row['uv'])
        cv2.drawMarker(image, (x, y), (245, 255, 255), cv2.MARKER_CROSS, 9, 1)
        cv2.rectangle(image, (x - 2, y - 2), (x + 2, y + 2), (0, 255, 100), 1)
        cv2.putText(image, row['id'], (x - 11, y - 13), cv2.FONT_HERSHEY_SIMPLEX,
                    .45, (25, 30, 32), 1, cv2.LINE_AA)
    for e in report['edges']:
        if e['offset_px'] is not None:
            x, y = int(e['rgb_u']), e['v']
            a = x + e['offset_px']
            cv2.line(image, (x, y - 5), (x, y), (0, 255, 255), 2)
            cv2.line(image, (a, y + 1), (a, y + 6), (255, 70, 10), 2)
    if not cv2.imwrite(str(dest), image):
        raise OSError(dest)


def evaluate(path: Path, zero: Path) -> dict:
    frame, home = Frame.load(path), Frame.load(zero)

    def reference(f, file):
        data = json.loads(file.with_suffix('.ref.json').read_text())
        if f.key != data['frame_key']:
            raise ValueError('WRONG_REFERENCE')
        return data['points']

    pixels = detect(frame.rgb)
    ref = reference(frame, path)
    nominal = measure(frame, pixels, ref, IDS)
    rows = nominal['rows']
    groups = {key: statistics([r for r in rows if r['id'][0] == key or r.get('region') == key])
              for key in ['center', 'edge', 'N', 'M', 'F', 'H']}
    # 在 B 系平移，光心与场景的正式 TF 和图像全都保持原样。
    bc = frame.bc.copy()
    bc[1, 3] += .020
    shifted = measure(replace(frame, bc=bc), pixels, ref, IDS)
    restored = measure(Frame.load(path), pixels, ref, IDS)
    for a, b in zip(rows, shifted['rows']):
        if a['ok'] and b['ok']:
            b['change_mm'] = ((np.array(b['base']) - a['base']) * 1000).tolist()
    high = measure(home, detect(home.rgb), reference(home, zero), IDS[:3])
    for a, b in zip(rows[:3], high['rows']):
        if a['ok'] and b['ok']:
            # 故障对照只在评测副本误用另一拍摄姿态，不修改主 TF。
            erroneous = apply(home.bc, a['camera'])
            b['wrong_time_mm'] = float(np.linalg.norm(erroneous - a['reference']) * 1000)
            b['ray_m'] = float(np.linalg.norm(b['camera']))
            b['repeat_mm'] = float(np.linalg.norm(np.subtract(a['base'], b['base'])) * 1000)
    alignment = edges(frame, pixels)
    coverage = [e for e in alignment if e['offset_px'] is not None]
    aligned = (len(coverage) >= 9 and all(abs(e['offset_px']) <= 1 for e in coverage)
               and len({e['id'][0] for e in coverage}) >= 3)
    experiments = {str(uv): locate_pixel(frame, *uv)
                   for uv in [(320, 260), (330, 260), (320, 268), (290, 40), (303, 40), (320, 40)]}
    edge_test = (experiments['(303, 40)'].get('reason') == 'MIXED_DEPTH'
                 and experiments['(290, 40)']['ok'] and experiments['(320, 40)']['ok'])
    passed = (edge_test and nominal['summary']['pass'] and aligned and high['summary']['pass']
              and all(row.get('repeat_mm', np.inf) <= MAX_LIMIT
                      and row.get('wrong_time_mm', 0) > MAX_LIMIT for row in high['rows'])
              and not shifted['summary']['pass'] and restored == nominal
              and all(np.allclose(r['change_mm'], [0, 20, 0]) for r in shifted['rows']))
    return dict(frame_key=frame.key, calibration=frame.calibration, zero_key=home.key,
                nominal=nominal, edge_test=edge_test, groups=groups,
                shifted=shifted, restored=restored,
                zero=high, edges=alignment, aligned=aligned, examples=experiments, passed=passed)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('observe', type=Path)
    parser.add_argument('zero', type=Path)
    parser.add_argument('--markers', type=float, default=0., metavar='SECONDS')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    report = evaluate(args.observe, args.zero)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'results.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    overlay(Frame.load(args.observe), report, args.out / 'points.png')
    for case in ('nominal', 'shifted', 'restored', 'zero'):
        print(case, report[case]['summary'])
    print('registered', report['aligned'], 'PASS' if report['passed'] else 'FAIL')
    if args.markers > 0:
        from embodied_perception.display import show_markers
        rows = report['nominal']['rows']
        show_markers(rows, Frame.load(args.observe), args.markers)
    return int(not report['passed'])


if __name__ == '__main__':
    raise SystemExit(main())
