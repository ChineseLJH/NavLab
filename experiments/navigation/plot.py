"""Plot the measured C4 paths over the uninflated Nav2 map (Pillow + Noto CJK)."""
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from grid import UNKNOWN, BLOCKED


def draw(folder):
    meta = json.loads((folder / 'grid.json').read_text())
    rows = json.loads((folder / 'paths.json').read_text())['paths']
    grid = np.asarray(Image.open(folder / 'ground.pgm'))
    ink, grey, red = '#172d44', '#4b6479', '#bc3040'
    colors = {'entrance': '#175bbf', 'detour': '#c05705', 'gicp': '#007765'}
    names = {'entrance': '固定起点 → 入口', 'detour': '固定起点 → 绕障目标',
             'gicp': '03 定位起点 → 入口'}
    scale = 2
    canvas = Image.new('RGB', (1400 * scale, 1040 * scale), '#f3f6fa')
    d = ImageDraw.Draw(canvas)

    def xy(x, y):
        return round(x * scale), round(y * scale)

    def pos(point):
        i, j = (np.array(point) - meta['origin']) / meta['resolution']
        return 40 + i * 2, 130 + (grid.shape[0] - j) * 2

    def label(x, y, text, size=21, color=ink, bold=False, halo=False, anchor='lm'):
        weight = 'Bold' if bold else 'Regular'
        font = ImageFont.truetype(f'/usr/share/fonts/opentype/noto/NotoSansCJK-{weight}.ttc',
                                  size * scale, index=2)
        d.text(xy(x, y), text, color, font=font, anchor=anchor,
               stroke_width=3 * scale if halo else 0, stroke_fill='white')

    label(40, 42, '同一张点云地图，按起点和目标重新规划', 34, bold=True)
    label(40, 93, 'Point-LIO  04   /   building_full/v001     ·     Nav2  SmacPlanner2D     ·     0.10 m / 格', 21, grey)
    for i, (name, color) in enumerate([('空闲', 'white'), ('障碍', ink), ('未知', '#c4d2de')]):
        x = 1020 + 120 * i
        d.rectangle([xy(x, 81), xy(x + 24, 105)], fill=color, outline=grey, width=scale)
        label(x + 34, 93, name)
    base = Image.fromarray(grid).convert('P')
    base.putpalette([v for i in range(256) for v in {
        UNKNOWN: (196, 210, 222), BLOCKED: (23, 45, 68)}.get(i, (255, 255, 255))])
    canvas.paste(base.convert('RGB').resize(xy(1320, 680), Image.Resampling.NEAREST), xy(40, 130))

    start = np.array(pos(rows['detour']['start']))
    delta = np.array(pos(rows['detour']['goal'])) - start
    for t in np.arange(0., 1., 0.025):
        d.line([xy(*(start + t * delta)), xy(*(start + (t + .013) * delta))], grey, 2 * scale)
    for name in rows:
        if name not in colors:
            continue
        path = np.loadtxt(folder / f'{name}.csv', delimiter=',', skiprows=1)
        points = [xy(*pos(p)) for p in path]
        d.line(points, 'white', 9 * scale, joint='curve')
        d.line(points, colors[name], 5 * scale, joint='curve')
    for key, field, title, dx, dy in [
            ('entrance', 'start', '固定起点', -54, -44),
            ('entrance', 'goal', '入口前', -66, -50),
            ('detour', 'goal', '绕障目标', 10, 28),
            ('gicp', 'start', '03 定位起点', -146, 10),
            ('unknown', 'goal', '未知区', 25, 0), ('pillar', 'goal', '障碍格', -40, -41)]:
        if key not in rows:
            continue
        x, y = pos(rows[key][field])
        color = colors.get(key, red)
        if key in colors:
            d.ellipse([xy(x - 9, y - 9), xy(x + 9, y + 9)], color, 'white', 2 * scale)
        else:
            for s in (-1, 1):
                d.line([xy(x - 8, y - s * 8), xy(x + 8, y + s * 8)], red, 5 * scale)
        label(x + dx, y + dy, title, 21, color, True, True)
    d.line([xy(1170, 755), xy(1170, 764), xy(1270, 764), xy(1270, 755)], ink, 3 * scale)
    label(1220, 735, '5 m', 20, ink, True, True, 'mm')
    for i, (key, color) in enumerate(colors.items()):
        if key not in rows:
            continue
        row = rows[key]
        x = 40 + 450 * i
        label(x, 855, names[key], 24, color, True)
        label(x + 416, 855, f"{row['length_m']:.2f} m", 27, color, True, anchor='rm')
        label(x, 905, f"最近障碍  {row['blocked_m']:.2f} m     最近未知格  {row['unknown_m']:.2f} m", 20, grey)
    d.line([xy(40, 947), xy(1360, 947)], '#c4d2de', scale)
    label(40, 988, '虚线为穿过障碍的直线，红叉为未返回路径的目标。距离从路径中心线采样点量至格子边界，未扣除机体半径。', 21, grey)
    canvas.resize((1400, 1040), Image.Resampling.LANCZOS).save(folder / 'routes.png')


if __name__ == '__main__':
    draw(Path(sys.argv[1]))
