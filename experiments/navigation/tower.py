"""Follow the frozen north loops PCT route in a fresh, headless Gazebo world."""
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from control_options import parse_options

MAP = 'north_loops_50/v001'
PCT = Path('data/navigation/20270102_north_loops_v2/pct')
PATH_HASH = '5fbc1790387ce107ae35dea7fcc41a124522b6ae9ab228f2465d7bdbfe2ca2d0'
SIM = Path('src/navlab_simulation')
HEIGHT = .50


def load_route():
    path = PCT/'1to4.csv'
    meta = json.loads((PCT/'results.json').read_text())
    catalog = json.loads((Path('maps')/MAP/'run.json').read_text())
    if (sha256(path.read_bytes()).hexdigest() != PATH_HASH or catalog['id'] != MAP
            or catalog['map_from_source_xyz_xyzw'] != [0, 0, 0, 0, 0, 0, 1]
            or catalog['sha256']['map.pcd'] != meta['sha256']):
        raise ValueError('Expected north_loops_50 v2 and its original 1to4 path')
    return np.loadtxt(path, delimiter=',', skiprows=1) + [0., 0., HEIGHT]


class Tracker:
    def __init__(self, path):
        self.path = path
        self.progress = 0.
        self.v = np.diff(path, axis=0)
        self.ds = np.linalg.norm(self.v, axis=1)
        self.s = np.r_[0., np.cumsum(self.ds)]

    def project(self, pose):
        # The route can pass over itself. Restrict projection to the current arc.
        ids = np.flatnonzero((self.s[1:] > self.progress-.30) & (self.s[:-1] < self.progress+.75))
        d = pose[:3]-self.path[ids]
        t = np.clip(np.sum(d*self.v[ids], axis=1)/self.ds[ids]**2, 0., 1.)
        err = np.linalg.norm(d-t[:, None]*self.v[ids], axis=1)
        i = err.argmin()
        if err[i] > .60 or not np.isfinite(pose).all():
            raise ValueError('Outside tracking corridor')
        self.progress = max(self.progress, self.s[ids[i]]+t[i]*self.ds[ids[i]])
        remain = self.s[-1]-self.progress
        arrived = remain < .20 and np.linalg.norm(self.path[-1]-pose[:3]) < .075
        return float(err[i]), arrived

    def command(self, pose):
        error, arrived = self.project(pose)
        return np.zeros(4) if arrived else self.lookahead(pose), error, arrived

    def lookahead(self, pose):
        """Compute the original 3-D velocity after projecting once for this tick."""
        remain = self.s[-1]-self.progress
        target = np.array([np.interp(self.progress+.48, self.s, a) for a in self.path.T])
        delta = target-pose[:3]
        dist = np.linalg.norm(delta)
        rot = Rotation.from_quat(pose[3:])
        yaw = rot.as_euler('ZYX')[0]
        angle = math.atan2(delta[1], delta[0])-yaw
        turn = math.atan2(math.sin(angle), math.cos(angle)) if remain > .25 else 0.
        speed = min(.80, 1.65*dist, 1.15*remain+.05) * max(.25, math.cos(turn))
        cmd = np.r_[rot.inv().apply(delta*speed/max(dist, 1e-9)), np.clip(1.8*turn, -.75, .75)]
        return cmd


def run(out, *, controller='mppi', smooth=True, legacy_costs=False):
    if controller not in ('mppi', 'lookahead') or (controller == 'mppi' and not smooth):
        raise ValueError('Tower MPPI requires a checked, smoothed reference')
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from live import ns, pose

    if not os.getenv('ROS_DOMAIN_ID') or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise RuntimeError('Use a private local ROS domain')
    raw = load_route()
    out.mkdir(parents=True, exist_ok=False)
    plugins = None
    world = ET.parse(SIM/'worlds/building_full.sdf')
    link, = [m for m in world.findall('world/include') if m.findtext('uri') == 'model://lidar_platform']
    link.find('pose').text = '3.21 8.45 0.50 0 0 -0.257'
    world.write(out/'world.sdf')
    os.environ.update(GZ_PARTITION=f'tower_{os.getpid()}', NAVLAB_SIM_CONTROL='direct',
                      GZ_SIM_SYSTEM_PLUGIN_PATH=str(Path(get_package_prefix('navlab_simulation'))/'lib'),
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(Path('src/navlab_bringup/config/fastdds.xml').resolve()))
    if smooth:
        from tower_plugins import TowerPlugins, measured_speed
        plugins = TowerPlugins(raw, HEIGHT, Path('maps')/MAP, PCT/'grid.npz', out,
                               mppi=controller == 'mppi', legacy_costs=legacy_costs)
    tracker = Tracker(plugins.path if plugins else raw)
    rclpy.init()
    node = rclpy.create_node('tower_trial')
    pub = node.create_publisher(Twist, '/cmd_vel', 1)
    truth, matches, rows, jobs = [], [], [], []
    latest = None
    next_tick = still = 0
    start = None

    previous = None
    speeds = {}

    def odometry(msg):
        nonlocal previous
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            raise ValueError('Unexpected odometry frame')
        current = ns(msg), pose(msg.pose.pose)
        if previous is not None:
            speeds[current[0]] = measured_speed(previous, current)
            if len(speeds) > 16:
                del speeds[min(speeds)]
        previous = current

    def position(msg):
        nonlocal latest
        if msg.header.frame_id != 'map':
            raise ValueError('Unexpected pose frame')
        latest = ns(msg), pose(msg.pose)

    def match(msg):
        matches.append([ns(msg), msg.status[0].message])
        if len(matches) < 4 or matches[-1][1] != 'accepted':
            print('match', matches[-1], flush=True)

    def tick(clock):
        nonlocal next_tick, still, start
        now = clock.clock.sec*10**9+clock.clock.nanosec
        if now < next_tick:
            return
        next_tick = now+50_000_000
        ready = (latest is not None and matches and matches[-1][1] == 'accepted'
                 and 0 <= now-latest[0] < 350_000_000 and 0 <= now-matches[-1][0] < 1_600_000_000)
        cmd, err, arrived = np.zeros(4), np.nan, False
        if ready and plugins:
            ready = speeds.get(latest[0]) is not None
        if ready:
            if plugins:
                err, arrived = tracker.project(latest[1])
                if not arrived:
                    cmd = plugins.command(latest[1], speeds[latest[0]], now, tracker)
            else:
                cmd, err, arrived = tracker.command(latest[1])
            if start is None:
                start = now
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z = cmd.tolist()
        pub.publish(msg)
        still = still+1 if arrived else 0
        if start is not None:
            rows.append([now, latest[0], *latest[1], tracker.progress, err, *cmd, int(ready)])
            if len(rows)%100 == 1:
                print('track', round((now-start)*1e-9, 2), round(tracker.progress, 2),
                      latest[1][:3].round(3), round(err, 3), flush=True)
            if now-start > 220_000_000_000:
                raise TimeoutError('Exceeded simulated time budget')

    if plugins:
        node.create_subscription(Odometry, '/lio/odom', odometry, 16)
    node.create_subscription(Clock, '/clock', tick, 2)
    node.create_subscription(PoseStamped, '/localization/pose', position, 8)
    node.create_subscription(DiagnosticArray, '/localization/status', match, 16)
    node.create_subscription(Odometry, '/ground_truth/odom',
                             lambda m: truth.append([ns(m), *pose(m.pose.pose)]), 128)

    def spawn(name, *args):
        with (out/(name+'.log')).open('x') as stream:
            jobs.append((name, subprocess.Popen(args, stdout=stream, stderr=subprocess.STDOUT,
                                                start_new_session=True)))

    try:
        spawn('localization', 'ros2', 'run', 'navlab_localization', 'localization_node',
              '--ros-args', '-p', 'map_id:='+MAP)
        spawn('frontend', 'ros2', 'run', 'navlab_localization', 'frontend_node', '--ros-args',
              '-p', 'frontend:=pointlio', '-p', 'live:=true', '-p', 'folder:='+str(out))
        spawn('bridge', 'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args',
              '-p', 'config_file:='+str((SIM/'config/bridge.yaml').resolve()))
        spawn('gazebo', 'gz', 'sim', '-s', '-r', '--headless-rendering', str(out/'world.sdf'))
        begin = time.monotonic()
        mounted = False
        while still < 20:
            if not mounted and next_tick > 2_000_000_000:
                # Start forwarding scans after the live IMU bridge has warmed up.
                spawn('mount', 'ros2', 'run', 'navlab_simulation', 'lidar_mount')
                mounted = True
            rclpy.spin_once(node, timeout_sec=.1)
            for name, proc in jobs:
                if proc.poll() is not None:
                    raise RuntimeError(name+' exited')
            if time.monotonic()-begin > (45 if start is None else 420):
                raise TimeoutError('No initialization or arrival')
        print('arrived', latest, flush=True)
    finally:
        pub.publish(Twist())
        for name, proc in reversed(jobs):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()
        if plugins:
            plugins.close(out)
        for name, data in [('control', rows), ('truth', truth), ('matches', matches)]:
            np.savetxt(out/(name+'.csv'), data, fmt='%s', delimiter=',')


if __name__ == '__main__':
    args = parse_options(tower=True)
    run(args.out.resolve(), controller=args.controller, smooth=args.smooth, legacy_costs=args.legacy_costs)
