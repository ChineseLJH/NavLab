"""Common-pose trajectory metrics, map agreement and portable benchmark reports."""
import base64
import csv
from html import escape
from io import BytesIO
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

ROUTES = {'pointlio': 'Point-LIO', 'fastlio2': 'FAST-LIO2', 'dlio': 'DLIO',
          'glim': 'GLIM', 'kiss_slam': 'KISS-SLAM'}
STAGES = {'front': '前端', 'back': '后端', 'direct': '仅接 HBA', 'final': '后端 + HBA'}
BACKENDS = {'glim': 'Global Mapping GPU', 'kiss_slam': '原生图优化'}
MAP_VIEWS = (
    ('2', 'Floor 2', '二楼', 'map_2f.png'),
    ('4', 'Floor 4', '四楼', 'map_4f.png'),
    ('side', 'Side view', '侧视', 'map_side_view.png'),
)


def slices(points, tag):
    """Use fixed world-frame crop bounds for all building_full recordings."""
    x, y, z = points.T
    for view, horizontal, vertical, mask, box in [
        ('2', x, y, (z >= 1.9) & (z <= 2.45), (7, 23, -6, 7)),
        ('4', x, y, (z >= 4.85) & (z <= 5.45), (7, 23, -6, 7)),
        ('side', y, z, (x >= 7) & (x <= 23), (-6, 7, -0.5, 6.5)),
    ]:
        a, b, c, d = box
        mask &= (horizontal > a) & (horizontal < b) & (vertical > c) & (vertical < d)
        pixels = np.zeros((int((d-c)*48), int((b-a)*48)), dtype=np.uint8)
        u = ((horizontal[mask]-a)*48).astype(int).clip(0, pixels.shape[1]-1)
        v = ((vertical[mask]-c)*48).astype(int).clip(0, pixels.shape[0]-1)
        pixels[v, u] = 1
        pixels = (pixels | np.pad(pixels[:-1], ((1, 0), (0, 0)))
                  | np.pad(pixels[:, :-1], ((0, 0), (1, 0))))
        image = Image.fromarray(pixels[::-1]).convert('P')
        image.putpalette([245, 248, 250, 12, 74, 91] + [0]*762)
        buf = BytesIO()
        image.save(buf, format='PNG', optimize=True)
        yield f'{tag}_{view}', base64.b64encode(buf.getvalue()).decode()


def within(target, source):
    distance = target.query(source, distance_upper_bound=0.1, workers=3)[0]
    return float(np.mean(np.isfinite(distance)))


def rms(values):
    return float(np.sqrt(np.mean(values**2)))


class Evaluator:
    def __init__(self, truth, reference):
        self.truth = truth
        self.rotations = Rotation.from_quat(truth[:, 3:])
        self.reference = reference
        self.tree = cKDTree(reference)
        self.images = dict(slices(reference, 'ref'))

    def score(self, name, stage, poses, cloud):
        if poses.shape != self.truth.shape or not len(cloud):
            raise ValueError('Expected matching poses and a nonempty point cloud')
        rotation = Rotation.from_quat(poses[:, 3:])
        align = self.rotations[0] * rotation[0].inv()

        def project(points):
            return align.apply(points - poses[0, :3]) + self.truth[0, :3]

        error = np.linalg.norm(project(poses[:, :3]) - self.truth[:, :3], axis=1) * 100
        angle = np.degrees((self.rotations.inv() * align * rotation).magnitude())
        points = project(cloud)
        precision = within(self.tree, points)
        coverage = within(cKDTree(points), self.reference)
        f1 = 2*precision*coverage/(precision+coverage) if precision+coverage else 0.0
        tag = f'{name}_{stage}'
        self.images.update(slices(points, tag))
        return dict(id=tag, route=ROUTES[name], stage=STAGES[stage],
                    backend=BACKENDS.get(name, 'RTAB-Map'), rmse_cm=rms(error),
                    peak_cm=float(error.max()), end_cm=float(error[-1]), angle_deg=rms(angle),
                    precision_pct=100*precision, coverage_pct=100*coverage, f1_pct=100*f1,
                    points=len(points), error=error.round(4).tolist())


def export_csv(out, stamps, rows):
    with (out / 'metrics.csv').open('x', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, ['route', 'backend', 'stage', 'rmse_cm', 'peak_cm', 'end_cm',
                                    'angle_deg', 'precision_pct', 'coverage_pct', 'f1_pct',
                                    'points', 'file'], extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)
    with (out / 'errors.csv').open('x', encoding='utf-8-sig', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['time_s', *[row['id'] + '_cm' for row in rows]])
        for stamp, errors in zip(stamps, zip(*(r['error'] for r in rows), strict=True), strict=True):
            sec, ns = divmod(stamp, 10**9)
            writer.writerow([f'{sec}.{ns:09d}', *errors])


def charts(out, elapsed, rows, images):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    by_id = {r['id']: r for r in rows}
    labels = ['Odometry', 'Backend', 'Direct HBA', 'Backend + HBA']
    colors = ['#58647a', '#00867f', '#8163bd', '#d55a26']
    fig, axes = plt.subplots(5, 1, figsize=(12, 11), layout='constrained', sharex=True)
    for ax, (name, title) in zip(axes, ROUTES.items()):
        for i, stage in enumerate(STAGES):
            row = by_id.get(f'{name}_{stage}')
            if row:
                ax.plot(elapsed, row['error'], color=colors[i], lw=1.6,
                        ls='--' if i % 2 else '-', label=f"{labels[i]}   {row['rmse_cm']:.2f}")
        ax.set_title(title, loc='left', fontsize=13)
        ax.set(xlim=(0, elapsed[-1]), ylabel='Error (cm)')
        ax.set_ylim(bottom=0)
        ax.grid(alpha=.2)
        ax.legend(loc='lower right', bbox_to_anchor=(1, 1), ncol=4, frameon=False, fontsize=9)
    axes[-1].set_xlabel('Elapsed time (s)')
    fig.suptitle('3D position error   /   RMSE in cm, independent vertical scales')
    fig.savefig(out / 'curves.png', dpi=140)
    plt.close(fig)

    for view, title, _, filename in MAP_VIEWS:
        fig, axes = plt.subplots(5, 4, figsize=(13, 9 if view == 'side' else 13))
        fig.subplots_adjust(left=.1, right=.99, bottom=.02, top=.92, hspace=.08, wspace=.04)
        for i, (name, route) in enumerate(ROUTES.items()):
            for j, stage in enumerate(STAGES):
                ax = axes[i, j]
                if i == 0:
                    ax.set_title(labels[j])
                if j == 0:
                    ax.set_ylabel(route, rotation=0, ha='right', va='center', labelpad=8)
                tag = f'{name}_{stage}'
                row = by_id.get(tag)
                if not row and name in BACKENDS and stage == 'direct':
                    tag = 'ref'
                image = Image.open(BytesIO(base64.b64decode(images[f'{tag}_{view}'])))
                ax.imshow(image.convert('RGB'), interpolation='lanczos')
                ax.set_xticks([])
                ax.set_yticks([])
                for spine in ax.spines.values():
                    spine.set_visible(False)
                text = f"F1  {row['f1_pct']:.1f}%" if row else 'Reference'
                ax.text(.03, .05, text, transform=ax.transAxes, fontsize=9, color='white',
                        bbox=dict(fc='#263d57' if row else '#116b64', lw=0, pad=3))
        fig.suptitle(f'{title}   /   full map F1 at 10 cm', y=.99)
        fig.savefig(out / filename, dpi=140, bbox_inches='tight')
        plt.close(fig)


def publish(out, batch, stamps, rows, details, images):
    """Keep HTML and CSV in the same order and independent of the source bag."""
    export_csv(out, stamps, rows)
    elapsed = [(t - stamps[0]) / 1e9 for t in stamps]
    charts(out, elapsed, rows, images)
    bag = Path(batch['bag']).name
    closures = '、'.join(f"{ROUTES[key]} {value['closures']} 条"
                        for key, value in details.items() if key not in BACKENDS)
    kiss, glim = details['kiss_slam'], details['glim']
    best_pos = min(rows, key=lambda row: row['rmse_cm'])
    best_map = max(rows, key=lambda row: row['f1_pct'])
    notes = [
        f"最低位置 RMSE 为 {best_pos['rmse_cm']:.2f} cm（{best_pos['route']} · {best_pos['stage']}），"
        f"最高地图 F1 为 {best_map['f1_pct']:.2f}%（{best_map['route']} · {best_map['stage']}）。",
        f"共同时间戳 {batch['shared']} 个，每 {batch['stride']} 帧取一个，"
        f"评估 {len(stamps)} 帧（{stamps[0]/1e9:g}–{stamps[-1]/1e9:g} s）。",
        f"RTAB-Map 闭合边数为 {closures}。",
        f"GLIM 子地图数为 {glim.get('num_submaps', '未记录')}，几何匹配因子数为 "
        f"{glim.get('num_matching_cost_factors', '未记录')}。KISS-SLAM 子地图数为 "
        f"{kiss.get('submaps', '未记录')}，回环数为 {kiss.get('closures', '未记录')}。",
        '原生系统按原始频率运行。外接 RTAB-Map 与 HBA 使用共同帧集。仅接 HBA 表示从前端位姿直接精化。',
        '各轨迹仅按首个共同位姿对齐，位置误差越小越好。地图由同一批原始点云按 5 cm 体素重建。',
        '地图 F1 为估计图与真值拼图双向 10 cm 近邻覆盖率的调和平均，越高越好。'
        '切片范围固定在建筑巡航场景。原生路线在静态图第三列展示真值拼图。',
    ]
    # HTML is self-contained. User-supplied paths never enter executable script text.
    template = Path(__file__).with_name('benchmark.html').read_text()
    html = (template.replace('@@DATA@@', json.dumps(rows, ensure_ascii=False).replace('<', r'\u003c'))
            .replace('@@IMGS@@', json.dumps(images)).replace('@@TIME@@', json.dumps(elapsed))
            .replace('@@NOTES@@', ''.join(f'<p>{escape(s)}</p>' for s in notes))
            .replace('@@BAG@@', escape(bag)))
    (out / 'index.html').write_text(html)
    lines = ['# 五条建图路线的后端测试', '', escape(bag), '',
             '[交互对比](index.html) · [各阶段指标](metrics.csv) · [逐帧位置误差](errors.csv)', '',
             *notes, '', '| 路线 | 阶段 | 位置 RMSE (cm) | 最大 (cm) | 末帧 (cm) | 姿态 RMSE (°) | 地图 F1 (%) |',
             '| --- | --- | ---: | ---: | ---: | ---: | ---: |']
    for r in rows:
        lines.append(f"| {r['route']} | {r['stage']} | {r['rmse_cm']:.2f} | {r['peak_cm']:.2f} | "
                     f"{r['end_cm']:.2f} | {r['angle_deg']:.3f} | {r['f1_pct']:.2f} |")
    lines.extend(['', '![位置误差](curves.png)', ''])
    for _, _, caption, filename in MAP_VIEWS:
        lines.extend([f'![{caption}]({filename})', ''])
    (out / 'README.md').write_text('\n'.join(lines))
    (out / 'evaluation.json').write_text(json.dumps(dict(batch=batch, details=details,
        timestamps_ns=stamps, metrics=rows), ensure_ascii=False, indent=2) + '\n')
