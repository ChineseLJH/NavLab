#!/usr/bin/env bash
# Available before ROS, Docker or the workspace has been built.
set -e
if [[ $1 == localize ]]; then
    cat <<'HELP'
在线定位 · 需要同域前端发布 /lio/odom 和 /lio/cloud_body，默认 3D-BBS 全图搜索 + GICP 精配准
  ./navlab.sh localize --ros-args -p map_id:=building_full/v001
可选 -p bbs_config:=路径。显式传入 initial_map_odom 将跳过搜索，以下单位初值仅适合原点与朝向一致时
  ./navlab.sh localize --ros-args -p map_id:=building_full/v001 -p method:=gicp -p initial_map_odom:="[0.0,0.0,0.0,0.0,0.0,0.0,1.0]"
离线复测 · 独立前端归档，需要两次录制的真值。默认 3d_bbs，同起点可选 identity
  ./navlab.sh localize --replay MAP QUERY OUTPUT [--init 3d_bbs|identity] [--bbs-config PATH] [--methods gicp vgicp ndt] [--stride 10]
HELP
    exit 0
fi
cat <<'HELP'
NavLab · ./navlab.sh 打开建图、地图管理与定位菜单
  无录包时先看 README.md 的快速开始，完整操作手册见 docs/workflows.md
  ./navlab.sh simulation [launch arguments...] | record NAME | follow | check-bag BAG
  ./navlab.sh mapping --bag BAG --frontend FRONTEND [--backend rtabmap|glim|kiss_slam] [--refine hba]
  ./navlab.sh mapping --archive RUN [--backend rtabmap] [--refine hba]
  ./navlab.sh mapping --help  查看实时模式及其他参数
  ./navlab.sh maps [list | runs [关键词 ...]]
  ./navlab.sh maps export RUN NAME [--allow-partial]
  ./navlab.sh maps {info|check|view} NAME[/v001]
  ./navlab.sh localize --help  在线定位与离线复测
  ./navlab.sh view [RUN]  默认打开最新完成的实验
HELP
python3 src/navlab_localization/navlab_localization/frontends.py --help
cat <<'HELP'
  ./navlab.sh prepare-backend [rtab|hba|glim_native|kiss_slam|all]
  ./navlab.sh backend INPUT [--backend rtabmap | --native glim|kiss_slam] [--hba]
  ./navlab.sh benchmark BAG [--stride 10] [--frames N] [--output DIR]
  ./navlab.sh report BENCHMARK_DIR
  ./navlab.sh test  在 Jazzy 容器内运行工程和独立实验的单元测试
  ROS 域默认 168，根脚本可用 NAVLAB_DOMAIN_ID 覆盖
HELP
