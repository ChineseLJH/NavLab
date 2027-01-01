"""Draw horizontal point-cloud sections and PCT masks on matching XY grids."""
import argparse
from functools import lru_cache
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import binary_fill_holes

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navlab_mapping'))
from navlab_mapping.catalog import digest
from navlab_mapping.saved import read_xyz


def load(folder):
    info = json.loads((folder / 'results.json').read_text())
    with np.load(folder / 'floors.npz') as data:
        masks = [data[f'f{i}'] for i in range(1, len(info['floors']) + 1)]
        return info, masks, data['center'], float(data['resolution'])


def holes(mask):
    return binary_fill_holes(mask, structure=np.ones((3, 3), bool)) & ~mask


def section(points, center, resolution, shape, height):
    xy = points[abs(points[:, 2] - height) <= .15, :2]
    delta = xy.astype('f2') - center.astype('f2')
    ij = (np.sign(delta) * np.floor(abs(delta.astype(float)) / resolution + .5)).astype(int)
    ij += np.array(shape) // 2
    ij = ij[((ij >= 0) & (ij < shape)).all(axis=1)]
    mask = np.zeros(shape, bool)
    mask[tuple(ij.T)] = True
    return mask


@lru_cache(None)
def font(size, bold):
    weight = 'Bold' if bold else 'Regular'
    return ImageFont.truetype(f'/usr/share/fonts/opentype/noto/NotoSansCJK-{weight}.ttc',
                              size * 2, index=2)


def render(folder, baseline=None):
    info, masks, center, r = load(folder)
    pcd = Path(info['source'])
    if digest(pcd) != info['sha256']:
        raise ValueError('Point cloud changed after floor extraction')
    points = read_xyz(pcd)
    old = []
    if baseline:
        ref, old, origin, scale = load(baseline)
        if (not np.array_equal(origin, center) or r != scale or len(old) != len(masks)
                or any(a.shape != b.shape for a, b in zip(old, masks))
                or any(abs(a['z_m'] - b['z_m']) > .15
                       for a, b in zip(ref['floors'], info['floors']))):
            raise ValueError('Comparison requires the same grid and paired heights')
    width = max(1030, 162 + len(masks) * 273)
    height = (1060 if old else 725) if masks else 180
    image = Image.new('RGB', (width * 2, height * 2), '#f3f6f9')
    draw = ImageDraw.Draw(image)
    ink, muted, green, orange = '#173248', '#4c657b', '#00866a', '#ce5126'

    def text(x, y, value, size=16, color=ink, bold=False, anchor='lm'):
        draw.text((x*2, y*2), value, font=font(size, bold), fill=color, anchor=anchor)

    text(24, 37, 'PCT 自动分层  /  孤立空格保点对照' if old else 'PCT 自动分层与水平截面', 26, bold=True)
    text(width-23, 39, f'{r*100:g} cm 栅格    ·    连通区外扩 1 m 裁剪    ·    同列同尺度，楼层间独立缩放', 16, muted, anchor='rm')
    if not masks:
        text(24, 116, '未找到满足条件的楼层候选')
    else:
        text(22, 224, '点云截面', 18, bold=True)
        text(22, 252, '层高 ±15 cm', 15, muted)
        text(22, 526, '原近距过滤' if old else '最大连通区', 18, bold=True)
        text(22, 554, '最大连通区' if old else '机身约束后', 15, muted)
    if old:
        text(22, 821, '孤立格保点', 18, bold=True)
        text(22, 850, '最大连通区', 15, muted)
        text(22, 1025, '■ 新增区域', 17, green, True)
        text(160, 1025, '■ 减少区域', 17, orange, True)
        text(310, 1025, '末行蓝色为两次都保留的区域。白色也可能是障碍物或未观测区。', 16, muted)
    for i, (level, mask) in enumerate(zip(info['floors'], masks)):
        x = 150 + i * 273
        z = level['z_m']
        text(x+7, 91, f'{i+1} 层', 21, bold=True)
        text(x+248, 91, f'Z = {z:.3f} m', 16, muted, anchor='rm')
        points_xy = section(points, center, r, mask.shape, z)
        previous = old[i] if old else mask
        xx, yy = np.where(mask | previous)
        pad = round(1/r)
        crop = np.s_[max(0, xx.min()-pad):xx.max()+pad+1, max(0, yy.min()-pad):yy.max()+pad+1]

        def panel(y, field, color, caption, diff=False):
            draw.rounded_rectangle((2*x, 2*y, 2*x+514, 2*y+558), radius=17, fill='white')
            rgb = np.full((*field[crop].shape, 3), 255, dtype=np.uint8)
            rgb[field[crop]] = color
            if diff:
                rgb[(mask & ~previous)[crop]] = [3, 192, 132]
                rgb[(previous & ~mask)[crop]] = [206, 81, 38]
            tile = Image.fromarray(rgb.transpose(1, 0, 2)[::-1])
            scale = min(468/tile.width, 436/tile.height)
            w, h = round(tile.width*scale), round(tile.height*scale)
            image.paste(tile.resize((max(w, 1), max(h, 1)), Image.Resampling.NEAREST),
                        (2*x+257-w//2, 2*y+240-h//2))
            text(x+128, y+256, caption, 16, ink, anchor='mm')

        panel(120, points_xy, [97, 117, 135], '该高度带内有回波的格子')
        panel(415, previous, [48, 98, 160], f'{previous.sum()*r*r:.2f} m²')
        if old:
            gain = (int(mask.sum()) - int(previous.sum())) * r*r
            panel(710, mask, [48, 98, 160], f'{mask.sum()*r*r:.2f} m²   ({gain:+.2f} m²)', True)
    name = 'comparison.png' if baseline else 'floors.png'
    with (folder / name).open('xb') as stream:
        image.save(stream, format='PNG')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--baseline', type=Path)
    args = parser.parse_args()
    render(args.folder, args.baseline)
