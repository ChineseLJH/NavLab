"""Help available on the host before building ROS packages."""
import sys

from mapping import FRONTENDS
from navlab_mapping.i18n import tr


def help_text(command):
    if command == 'floors':
        return (
            '  ./navlab.sh floors MAP.pcd OUTPUT',
            tr('  Run PCT on the host to separate floors and pick endpoints. Writes a new directory with floors.png.'),
            tr('  Requires an NVIDIA GPU. NAVLAB_PCT_ROOT defaults to data/navigation/20261230_pct'),
            tr('  and must contain venv/bin/python, deps/pct and astar.so. See docs/reports/auto_floors/README.md (Chinese).'),
        )
    if command == 'localize':
        return (
            tr('Online localization · run a frontend publishing /lio/odom and /lio/cloud_body in the same ROS domain. Defaults to 3D-BBS global search and GICP refinement.'),
            '  ./navlab.sh localize --ros-args -p map_id:=building_full/v001',
            tr('Optional: -p bbs_config:=PATH. Setting initial_map_odom skips global search. Use this identity transform only if origins and axes match.'),
            '  ./navlab.sh localize --ros-args -p map_id:=building_full/v001 -p method:=gicp -p initial_map_odom:="[0.0,0.0,0.0,0.0,0.0,0.0,1.0]"',
            tr('Offline replay · use a separate frontend archive and ground truth for both runs. Default: 3d_bbs. Use identity for aligned starts.'),
            '  ./navlab.sh localize --replay MAP QUERY OUTPUT [--init 3d_bbs|identity] [--bbs-config PATH] [--methods gicp vgicp ndt] [--stride 10]',
        )
    frontends = '|'.join(FRONTENDS)
    return (
        tr('NavLab · ./navlab.sh opens the mapping, map management and localization menu'),
        tr('  ./navlab.sh [--lang en|zh] [command]  Language: --lang > NAVLAB_LANG > system locale'),
        tr('  New here? Start with README.md. See docs/en/workflows.md for commands.'),
        tr('  ./navlab.sh prepare-scene [--download | --source LEGBOT_DIR | --check]  Prepare or verify scene assets on the host'),
        tr('  ./navlab.sh record-preset --list | NAME [NAME ...] [--dry-run]  Record in one terminal with noisy IMU'),
        '  ./navlab.sh simulation [launch arguments...] | record NAME | follow | check-bag BAG',
        '  ./navlab.sh simulation control:=platform follow:=false  # docs/platform_interface.md',
        tr('  New simulations default to 180° inverted mounting at 0.50 m with a noisy IMU. Existing bags retain their frames.'),
        '  ./navlab.sh mapping --bag BAG --frontend FRONTEND [--backend rtabmap|glim|kiss_slam] [--refine hba]',
        '  ./navlab.sh mapping --archive RUN [--backend rtabmap] [--refine hba]',
        '  ./navlab.sh mapping --bag BAG --frontend pointlio --fusion multiframe',
        '  ./navlab.sh mapping --archive RUN --fusion multiframe',
        tr('  Offline LIO without a backend or HBA supports --fusion first (default), multiframe or near20.'),
        tr('  Multi-frame fusion needs every scan. The near20 filter may remove stair treads and obstacles.'),
        tr('  ./navlab.sh mapping --help  Real-time mode and more options'),
        tr('  ./navlab.sh maps [list | runs [KEYWORD ...]]'),
        '  ./navlab.sh maps export RUN NAME [--allow-partial]',
        '  ./navlab.sh maps {info|check|view} NAME[/v001]',
        tr('  ./navlab.sh floors MAP.pcd OUTPUT  Separate floors, plot sections and check paths in both directions on the host'),
        tr('  ./navlab.sh localize --help  Online localization and offline replay'),
        tr('  ./navlab.sh view [RUN]  Open the latest completed run by default'),
        f'  ./navlab.sh {{{frontends}}} [launch arguments...]',
        '  ./navlab.sh prepare-backend [rtab|hba|glim_native|kiss_slam|all]',
        '  ./navlab.sh backend INPUT [--backend rtabmap | --native glim|kiss_slam] [--hba]',
        '  ./navlab.sh benchmark BAG [--stride 10] [--frames N] [--output DIR]',
        '  ./navlab.sh report BENCHMARK_DIR',
        tr('  ./navlab.sh test  Run workspace and experiment tests in the Jazzy container'),
        tr('  ROS domain: 168 by default. Override with NAVLAB_DOMAIN_ID.'),
    )


if __name__ == '__main__':
    for line in help_text(sys.argv[1] if len(sys.argv) > 1 else None):
        print(line)
