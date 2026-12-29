"""Independent geometry probes and data-only visualization of the 04 experiment."""
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from navlab_mapping.catalog import check, digest
from navlab_mapping.saved import read_map


def point_classes(folder, points, files):
    meta = json.loads((folder / 'summary.json').read_text())
    if meta['source']['files'] != files or meta['schema'] != 'navlab.terrain.v1':
        raise ValueError('Mismatched terrain')
    with np.load(folder / 'terrain.npz') as d:
        ix, iy = np.floor(points[:, :2].astype(float) / meta['settings']['cell_m']).astype(int).T
        order = np.lexsort((points[:, 2], iy, ix))
        ids = np.repeat(np.arange(len(d['count'])), d['count'])
        if not (np.array_equal(ix[order], d['ix'][ids]) and np.array_equal(iy[order], d['iy'][ids])
                and np.allclose(np.add.reduceat(points[order, 2].astype(float),
                                                np.cumsum(d['count']) - d['count']) / d['count'], d['z'])):
            raise ValueError('Wrong point order')
        result = np.empty(len(points), np.uint8)
        result[order] = d['kind'][ids]
        return meta['kinds'], result


def figure(points, kinds, result, file):
    canvas = Image.new('RGB', (2800, 1180), '#edf2f6')
    draw = ImageDraw.Draw(canvas)
    def text(x, y, label, size=20, color='#153049'):
        font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                                  size*2, index=2)
        draw.text((x*2, y*2), label, fill=color, font=font, anchor='lm')
    text(35, 42, '全图搜索后的楼梯候选', 31)
    text(35, 86, 'Point-LIO  04    /    地图系侧视剖面    /    沿上楼方向从左向右', 18)
    colors = {'others':'#a4b3c7', 'flat':'#256b9b', 'edge':'#bf650a', 'stairs':'#008567'}
    for i, (key, title) in enumerate(zip(colors, ['其他', '平面', '高差边缘', '楼梯候选'])):
        x = 792 + 138*i
        draw.rectangle((2*x, 76, 2*x+34, 110), colors[key])
        text(x+25, 47, title)
    x, y, z = points.T
    for col, (cx, sign, start, low, title) in enumerate([
            (33.7, -1, -.5, -.74, '一楼 → 二楼'),
            (47.7, 1, -10., .70, '二楼 → 三楼'),
            (47.7, 1, -10., 2.13, '三楼 → 四楼')]):
        left = 35 + col*450
        text(left, 143, title, 24)
        draw.rectangle((2*left, 360, 2*left+860, 1020), '#ffffff')
        u, v = (y*sign-start)/10.8, (z-low)/1.78
        ok = (abs(x-cx)<.85) & (u>=0) & (u<1) & (v>=0) & (v<1)
        for key, color in colors.items():
            keep = ok if key == 'others' else ok & (result == kinds.index(key))
            for a, b in zip(u[keep], v[keep]):
                i, j = int(2*left+860*a), int(1020-660*b)
                draw.rectangle((i-2, j-2, i+2, j+2), color)
    text(35, 550, '纵向放大以显示级差。剖面仅用于复核，绿色只覆盖检测到的局部踏面，灰色含缺乏支撑证据的回波。', 19)
    canvas.resize((1400, 590), Image.Resampling.LANCZOS).save(file)


def review(root, reference, out):
    folder = Path('maps/building_full/v001')
    points = read_map(folder)
    files = check(folder)['sha256']
    stats = dict(reference_sha256=digest(reference))
    out.mkdir(parents=True, exist_ok=False)
    with np.load(reference) as ref:
        if ref['map_sha256'] != files['map.pcd']:
            raise ValueError('Wrong reference')
        for method in ['view', 'pcl']:
            names, result = point_classes(root / method, points, files)
            stats[method] = {}
            for key in ref.files:
                if key != 'map_sha256':
                    counts = np.bincount(result[ref[key]], minlength=len(names))
                    stats[method][key] = dict(zip(names, counts.tolist()))
            if method == 'view':
                figure(points, names, result, out / 'stairs.png')
    (out / 'scores.json').write_text(json.dumps(stats, indent=2) + '\n')


if __name__ == '__main__':
    review(*(Path(arg) for arg in sys.argv[1:]))
