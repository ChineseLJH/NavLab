"""Audit the measured entrance path against three known v001 arch sections."""
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from grid import GROUND, read_map, check


def inspect(points, path, x, radius):
    # Compare with points in a slab around the 40 cm thick gate.
    q = points[(abs(points[:, 0] - x) <= .35) & (abs(points[:, 1]) < 1.6)].astype(float)
    ground = np.median(q[(abs(q[:, 1]) < .9) & (abs(q[:, 2] - GROUND) <= .09), 2])
    q[:, 2] -= ground
    segment = path[abs(path[:, 0] - x) < 1.]
    if not np.all(np.diff(segment[:, 0]) > 0) or not segment[0, 0] < x < segment[-1, 0]:
        raise ValueError('Expected a single forward crossing')
    y = np.interp(x, segment[:, 0], segment[:, 1])
    dist = np.full(len(q), np.inf)
    for a, b in zip(segment[:-1], segment[1:]):
        v = b - a
        u = q[:, :2] - a
        t = np.clip(u @ v / (v @ v), 0, 1)
        dist = np.minimum(dist, np.linalg.norm(u - t[:, None] * v, axis=1))
    sides = (q[:, 2] >= .12) & (q[:, 2] <= .92)
    low = q[sides & (q[:, 1] < 0), 1].max()
    high = q[sides & (q[:, 1] > 0), 1].min()
    overhead = (dist <= radius) & (q[:, 2] >= .12)
    if not np.isfinite(ground) or not overhead.any() or not low < y < high:
        raise ValueError('Insufficient ground, gate or overhead evidence')
    row = dict(x_m=x, path_y_m=y, ground_z_m=ground, observed_width_m=high - low,
               side_gap_m=dist[sides].min() - radius, overhead_points=int(overhead.sum()),
               lowest_return_m=q[overhead, 2].min())
    return q, overhead, row


def main(folder):
    root = Path('maps/building_full/v001')
    meta = json.loads((folder / 'grid.json').read_text())
    if check(root)['sha256'] != meta['sha256']:
        raise ValueError('Map mismatch')
    points = read_map(root)
    path = np.loadtxt(folder / 'entrance.csv', delimiter=',', skiprows=1)
    radius = json.loads((folder / 'paths.json').read_text())['radius_m']
    rows = []
    canvas = Image.new('RGB', (2760, 1190), '#f3f6fa')
    d = ImageDraw.Draw(canvas)
    ink, blue, orange = '#172d44', '#175bbf', '#bd4606'

    def label(x, y, text, size, color=ink, anchor='mm'):
        font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                                  size * 2, index=2)
        d.text((2*x, 2*y), text, color, font=font, anchor=anchor)

    label(38, 42, '穿过三座拱门时，路径上方还有多高？', 32, anchor='lm')
    label(1340, 43, '04  点云横截面     /     沿 +X 方向看，左侧为 +Y', 19, anchor='rm')
    for i, x in enumerate([5, 15, 25]):
        q, overhead, row = inspect(points, path, x, radius)
        rows.append(row)
        cx = 240 + 450 * i
        d.rounded_rectangle((2*cx-428, 170, 2*cx+428, 1040), 26, fill='white')
        label(cx, 117, f'拱门 {i+1}     ·     柱间观测宽度 {row["observed_width_m"]:.2f} m', 22)
        scale = 216
        base = 877
        mid = cx*2 - row['path_y_m']*scale
        left, right = mid - radius*scale, mid + radius*scale
        top = base - .92*scale
        bar = base - row['lowest_return_m']*scale
        d.rectangle((left, top, right, base), fill='#d6e8ff', outline=blue, width=4)
        d.line((left, bar, right, bar), orange, width=4)
        d.line((mid, bar, mid, top), orange, width=3)
        for mask, color in [(~overhead, '#425f75'), (overhead, orange)]:
            for _, y, z in q[mask]:
                px, py = 2*cx - y*scale, base - z*scale
                d.ellipse((px-2, py-2, px+2, py+2), color)
        label(mid/2, (base+top)/4, '0.92 m', 16, blue)
        label(cx, 485, f'上方最低回波 {row["lowest_return_m"]:.2f} m   ·   侧余量 {row["side_gap_m"]:.2f} m', 19, orange)
    label(38, 557, '蓝框表示规划假设的宽度和高度上限。橙色为路径扫过范围内的上方回波，按局部地面量高。侧余量已扣除 0.30 m 半径。', 20, anchor='lm')
    canvas.resize((1380, 595), Image.Resampling.LANCZOS).save(folder / 'arches.png')
    (folder / 'arches.json').write_text(json.dumps(rows, indent=2) + '\n')


if __name__ == '__main__':
    main(Path(sys.argv[1]))
