"""One mark per measured 10 Hz frame, relative to the first ascending edge."""
import json
from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont

from summarize import summarize


def plot(rows, path):
    results = summarize(rows)
    archived = 'navlab' in results
    spacing = 211 if archived else 147
    height = 830 if archived else 638
    canvas = Image.new('RGB', (2500, height*2), '#f5f8fa')
    d = ImageDraw.Draw(canvas)
    def text(x, y, label, size=17, color='#17334e', anchor='lm'):
        f = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                               2*size, index=2)
        d.text((2*x, 2*y), label, font=f, fill=color, anchor=anchor)

    text(32, 38, '到达第一级台阶前，能连续看到楼梯吗？', 29)
    text(32, 79, '04 上行回放    /    每小格为 0.1 秒    /    各窗口最后一格是越过第一级前的最后一帧', 17)
    cases = [('adapted', 'one', '开源 · 单帧'), ('adapted', 'ten', '开源 · 最近 10 帧'),
             ('adapted', 'map', '开源 · 整图局部'), ('navlab', 'ten', 'NavLab · 最近 10 帧'),
             ('navlab', 'map', 'NavLab · 整图局部')]
    if not archived:
        cases = cases[:3]
    for j, name in enumerate(('12', '23', '34')):
        y = 124 + j*spacing
        text(32, y, ['一楼 → 二楼', '二楼 → 三楼', '三楼 → 四楼'][j], 19)
        for i in range(-6, 1):
            x = 308 + (i+6)*118
            text(x, y, f'{i} s' if i else '到达', 15, '#5e6f85', 'mm')
        text(1146, y, '连续确认提前量', 15, '#5e6f85', 'mm')
        for k, (method, mode, label) in enumerate(cases):
            v = y + 34 + k*32
            info = results[method][mode][name]
            text(32, v, label)
            for item in rows:
                t = round((item['t'] - info['entry_s'])*10)
                if (item['name'], item['method'], item['mode']) != (name, method, mode) or not -68 <= t < 0:
                    continue
                x = 308 + (t+60)*11.8
                color = ('#057963' if method == "navlab" else '#2563aa') if item['match'] else '#dce4ec'
                d.rectangle((x*2, v*2-18, x*2+20, v*2+18), fill=color)
            lead = info['lead_s']
            text(1146, v, f'{lead:.1f} 秒' if lead else '未连续确认', 16,
                 '#17334e' if lead else '#934923', 'mm')
    legend = '蓝色为适配参数后的 staircase_autonomy，'
    if archived:
        legend += '绿色为 NavLab 地形分析，'
    text(32, height-54, legend + '灰色为未匹配。提前量从首次连续命中第 3 帧算起。', 16)
    text(32, height-26, '单次仿真航迹，不含定位延迟、检测耗时、制动时间。整图包含先前建图时从其他位置取得的观测。', 16, '#54677b')
    canvas.resize((1250, height), Image.Resampling.LANCZOS).save(path)


if __name__ == '__main__':
    plot(json.loads(Path(sys.argv[1]).read_text()), Path(sys.argv[2]))
