"""Vertical sections rendered from real map rows and their saved selection masks."""
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from navlab_mapping.catalog import check
from navlab_mapping.saved import read_map


def draw(folder):
    root = Path('maps/building_full/v001')
    info = json.loads((folder / 'summary.json').read_text())
    if info['files'] != check(root)['sha256']:
        raise ValueError('Wrong map')
    xyz = read_map(root)
    masks = np.load(folder / 'masks.npz')
    img = np.full((1580, 2800, 3), (242, 246, 249), np.uint8)
    green, grey = (0, 132, 102), (169, 181, 199)
    replay = 'patchwork' in masks
    if replay:
        panels = [('pcl', 'PCL RANSAC'), ('patchwork', 'Patchwork++'), ('csf', 'CSF')]
    else:
        panels = [('csf', 'CSF · 单张地表'), ('horizontal', '局部水平面'), ('view', '局部水平面 + 观测高度')]
    x, y, z = xyz.T
    for col, (key, title) in enumerate(panels):
        mask = masks[key]
        for row, (cx, low, high) in enumerate([(47.65, .3, 5.42), (33.7, -1., 1.2)]):
            left, top = 80 + col * 900, (304 if not row else 1090)
            bottom = (984 if not row else 1430)
            img[top:bottom, left:left+840] = 255
            take = (abs(x - cx) < .73) & (y > -12.3) & (y < .65) & (z > low) & (z < high)
            for group, color, size in [(take & ~mask, grey, 4), (take & mask, green, 5)]:
                layer = np.zeros((bottom-top, 840), np.uint8)
                u = np.floor((y[group]+12.3)*839/12.95).astype(int)
                v = np.floor((high-z[group])*(bottom-top-1)/(high-low)).astype(int)
                layer[v, u] = 1
                img[top:bottom, left:left+840][cv2.dilate(layer, np.ones((size, size), np.uint8)) > 0] = color

    canvas = Image.fromarray(img)
    d = ImageDraw.Draw(canvas)
    ink = '#142d49'

    def text(x, y, label, size=21, color=ink, anchor='lm'):
        font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                                  size*2, index=2)
        d.text((x*2, y*2), label, font=font, fill=color, anchor=anchor)

    text(40, 46, '逐帧分割后拼回地图' if replay else '完整点云中的楼梯与楼板', 34)
    text(480, 46, 'Point-LIO   /   building_full_04', 21, '#526b83')
    for cx, color, label in [(1050, green, '地面候选'), (1225, grey, '其余点')]:
        d.rectangle((cx*2, 76, cx*2+34, 110), fill=color)
        text(cx+26, 46, label)
    for i, (_, title) in enumerate(panels):
        text(250+i*450, 112, title, 24, ink, 'mm')
    text(40, 519, '上图为二至四楼的重叠楼梯，下图为一至二楼的楼梯。灰色区域保留原始观测。', 20)
    text(40, 753, '沿 X 轴取剖面，横轴为 Y，纵轴为高度。为看清台阶，纵向已放大。', 19, '#526b83')
    canvas.resize((1400, 790), Image.Resampling.LANCZOS).save(folder / 'sections.png')


if __name__ == '__main__':
    draw(Path(sys.argv[1]))
