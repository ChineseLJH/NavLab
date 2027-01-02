"""Record one independent BuildingFull ascent or descent in a sourced workspace."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
import yaml

from mounting import DEFAULT_PITCH, add_mount, coefficients
from route import DEFAULT_HEIGHT, add_height, flight_route

HERE = Path(__file__).resolve().parent
SIM = HERE.parents[1] / 'src/navlab_simulation'
TOPICS = ['/clock', '/tf', '/ground_truth/odom', '/lidar/points', '/lidar/imu', '/cmd_vel']


def prepare(work, direction, pitch_deg=DEFAULT_PITCH, height_m=DEFAULT_HEIGHT, route_name='north'):
    route = flight_route(route_name, direction, height_m)
    points = route['waypoints']
    (work/'route.yaml').write_text(yaml.safe_dump(route))
    x, y, z = points[0]
    yaw = math.atan2(points[1][1]-y, points[1][0]-x)
    world = ET.parse(SIM/'worlds/building_full.sdf')
    scene = world.find('world')
    include, = [e for e in scene.findall('include') if e.findtext('uri') == 'model://lidar_platform']
    scene.remove(include)
    model = ET.parse(SIM/'models/lidar_platform/model.sdf').find('model')
    scene.append(model)
    ET.SubElement(model, 'pose').text = f'{x} {y} {z} 0 0 {yaw}'
    sensor = model.find("link/sensor[@name='lidar']")
    pitch = math.radians(pitch_deg)
    c, s = coefficients(pitch_deg)
    sensor.find('pose').text = f'0 0 0 0 {pitch} 0'
    housing = f'{-.06*s} 0 {-.06*c}'
    model.find("link/visual[@name='housing']/pose").text = f'{housing} 0 {pitch} 0'
    world.write(work/'scene.sdf')
    (work/'bridge.yaml').write_bytes((SIM/'config/bridge.yaml').read_bytes())


def route_complete(log):
    # Older installed followers only emit the Chinese completion message.
    return '[navlab:route_complete]' in log or '全部航点完成' in log


def record(direction, bag, work, pitch_deg=DEFAULT_PITCH, height_m=DEFAULT_HEIGHT, route_name='north'):
    if bag.exists() or bag.is_symlink():
        raise FileExistsError(bag)
    work.mkdir(parents=True, exist_ok=False)
    prepare(work, direction, pitch_deg, height_m, route_name)
    prefix = Path(get_package_prefix('navlab_simulation'))
    env = dict(os.environ, GZ_PARTITION=f'north_{os.getpid()}',
               GZ_SIM_SYSTEM_PLUGIN_PATH=str(prefix/'lib'), NAVLAB_IMU_PROFILE='noisy',
               FASTRTPS_DEFAULT_PROFILES_FILE=str(SIM.parent/'navlab_bringup/config/fastdds.xml'))
    processes = {}

    def start(name, *args):
        with (work/name).open('x') as out:
            processes[name] = subprocess.Popen(args, env=env, stdout=out,
                                               stderr=subprocess.STDOUT, start_new_session=True)

    def wait_for(name, test, timeout):
        end = time.monotonic()+timeout
        last = ''
        while time.monotonic() < end:
            for tag, p in processes.items():
                if p.poll() is not None:
                    raise RuntimeError(f'{tag} exited: {(work/tag).read_text()[-800:]}')
            log = (work/name).read_text()
            if log and log.splitlines()[-1] != last:
                last = log.splitlines()[-1]
                print(last, flush=True)
            if test(log):
                return
            time.sleep(.25)
        raise TimeoutError(name)

    def sensors_ready(log):
        # The follower is the first cmd_vel publisher. Wait only for sensors here.
        inputs = [topic for topic in TOPICS if topic != '/cmd_vel']
        return (all(f"Subscribed to topic '{topic}'" in log for topic in inputs)
                and any(p.stat().st_size > 60_000_000 for p in bag.glob('*.mcap')))

    try:
        start('gazebo.log', 'gz', 'sim', '-s', '-r', '--headless-rendering', str(work/'scene.sdf'))
        start('bridge.log', 'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args',
              '-p', 'config_file:='+str(work/'bridge.yaml'))
        options = ['--pitch-deg', str(pitch_deg)]
        start('points.log', sys.executable, str(HERE/'points.py'), *options)
        time.sleep(6)
        start('bag.log', 'ros2', 'bag', 'record', '--use-sim-time', '-s', 'mcap',
              '-o', str(bag), '--qos-profile-overrides-path', str(SIM/'config/record_qos.yaml'),
              '--topics', *TOPICS)
        wait_for('bag.log', sensors_ready, 90)
        start('route.log', str(prefix/'lib/navlab_simulation/follow_waypoints'),
              str(work/'route.yaml'), '--ros-args', '-p', 'use_sim_time:=true')
        wait_for('bag.log', lambda log: "Subscribed to topic '/cmd_vel'" in log, 20)
        wait_for('route.log', route_complete, 1200)
        time.sleep(5)
    finally:
        for p in reversed(list(processes.values())):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGTERM)
                    p.wait(timeout=10)
    info = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    recorded = {t['topic_metadata']['name'] for t in info['topics_with_message_count']
                if t['message_count'] > 0}
    if set(TOPICS) != recorded:
        raise ValueError(f'Unexpected topic set: {recorded}')
    subprocess.run([sys.executable, str(SIM/'test/check_bag.py'), str(bag)], check=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('direction', choices=['ascent', 'descent'])
    parser.add_argument('bag', type=Path)
    parser.add_argument('work', type=Path)
    add_mount(parser)
    add_height(parser)
    args = parser.parse_args()
    record(args.direction, args.bag.absolute(), args.work.absolute(), args.pitch_deg, args.height_m)
