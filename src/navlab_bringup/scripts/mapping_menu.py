"""Choose a mapping launch from the workspace root, before starting ROS."""
import os
import runpy
from pathlib import Path


def choose(label, options):
    if len(options) == 1:
        print(f'{label} · {options[0]}')
        return options[0]
    print(label)
    for index, name in enumerate(options, 1):
        print(f'  {index}. {name}')
    while True:
        answer = input('编号 [1]，q 退出 > ').strip() or '1'
        if answer.lower() == 'q':
            raise SystemExit
        if answer in map(str, range(1, len(options) + 1)):
            return options[int(answer) - 1]


def main():
    print('NavLab · 建图')
    registry = Path(__file__).resolve().parents[2] / 'navlab_localization/navlab_localization/frontends.py'
    frontends = runpy.run_path(str(registry))['FRONTENDS']
    frontend = choose('前端', list(frontends))
    print('基础拼图 · 无后端 · RViz 显示累计地图与最近 5 秒点云')
    bag_mode = 'rosbag 建图'
    mode = choose('数据源', [bag_mode, 'Gazebo 实时巡航'])
    if mode == bag_mode:
        bags = sorted(str(p.parent) for p in Path('bags').glob('*/metadata.yaml')
                      if any(p.parent.glob('*.mcap')))
        if not bags:
            raise SystemExit('bags/ 下没有找到 MCAP 数据包目录')
        args = ['source:=bag', 'bag:=' + choose('数据包', bags)]
        playback = choose('处理模式', ['offline 离线处理', 'realtime 实时回放'])
        args.append('mode:=' + playback.split()[0])
    else:
        args = ['source:=sim', 'follow:=true']
    print(f'保存目录 · data/{frontend}/<时间戳>/', flush=True)
    os.execv('./navlab.sh', ['./navlab.sh', frontend, *args, 'rviz:=true'])


if __name__ == '__main__':
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        print()
