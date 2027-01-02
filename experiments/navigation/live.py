"""One BuildingFull-only closed-loop test. Run inside Jazzy on a private ROS domain."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from avoidance import GOAL, frozen_route, obstacles, plan, track
from control_options import parse_options
from grid import BLOCKED, ORIGIN, RES, generate
from navlab_mapping.recorder import transform, xyz


def ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def pose(msg):
    p, q = msg.position, msg.orientation
    return np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])


class Controller:
    def __init__(self, node, grid, plugins=None, planner='astar', references=None):
        self.planner = planner
        self.references = references
        self.grid = grid
        self.plugins = plugins
        self.timing = []
        self.route = None
        self.matches = []
        self.poses = {}
        self.scans = {}
        self.history = []
        self.plans = []
        self.hits = []
        self.feedback = None
        self.status = None
        self.paired = 0
        self.start = None
        self.done = False
        self.still = 0
        self.next_send = 0
        self.pub = node.create_publisher(TwistStamped, '/platform/cmd_vel', 1)
        node.create_subscription(TwistStamped, '/platform/applied_velocity', self.applied, 1)
        node.create_subscription(String, '/platform/status', self.state, 1)
        node.create_subscription(DiagnosticArray, '/localization/status', self.match, 16)
        node.create_subscription(PoseStamped, '/localization/pose', self.position, 8)
        node.create_subscription(PointCloud2, '/lidar/points', self.scan, 4)

    def state(self, msg):
        self.status = msg.data

    def match(self, msg):
        self.matches.append((ns(msg), msg.status[0].message))

    def position(self, msg):
        if msg.header.frame_id != 'map':
            raise ValueError('Expected map')
        self.poses[ns(msg)] = pose(msg.pose)
        self.pair()

    def scan(self, msg):
        if msg.header.frame_id != 'lidar_link':
            raise ValueError('Expected lidar_link coincident with base_link')
        self.scans[ns(msg)] = msg
        self.pair()

    def pair(self):
        for cache in (self.scans, self.poses):
            while len(cache) > 12:
                del cache[min(cache)]
        common = self.scans.keys() & self.poses.keys()
        if not common or not self.feedback or not self.matches:
            return
        t = max(common)
        if (t <= self.paired or ns(self.feedback) - t > 300000000 or
                self.matches[-1][1] != 'accepted'):
            return
        p = self.poses.pop(t)
        cloud = xyz(self.scans.pop(t))
        if len(cloud) < 100 or not np.isfinite(p).all():
            return
        self.paired = t
        self.pos = p[:2]
        self.yaw = Rotation.from_quat(p[3:]).as_euler('ZYX')[0]
        keys = obstacles(transform(cloud, p), self.grid.shape)
        fresh = keys[self.grid.flat[keys] != BLOCKED]
        self.grid.flat[fresh] = BLOCKED
        if len(fresh):
            xy = (np.column_stack(np.unravel_index(fresh, self.grid.shape))[:, ::-1]+.5)*RES+ORIGIN
            self.hits.append(np.column_stack((np.full(len(xy), t, dtype=np.int64), xy)))
            if self.route is not None:
                near = np.linalg.norm(self.route - self.pos, axis=1).argmin()
                if cKDTree(xy).query(self.route[near:])[0].min() < .72:
                    self.route = None
        if self.plugins and len(fresh):
            self.plugins.update(self.grid)
        if self.route is None:
            if self.references is None:
                self.route = plan(self.grid, self.pos, GOAL, self.planner)
            else:
                self.route = frozen_route(self.references, len(self.plans), self.grid, self.pos)
            if self.route is not None:
                if self.plugins:
                    self.route = self.plugins.prepare(self.route, t)
                self.plans.append(dict(stamp=t, xy=self.route.tolist()))
                print('plan', len(self.plans), t, self.pos, len(self.route), flush=True)

    def send(self, command):
        msg = TwistStamped()
        msg.header = self.feedback.header
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = command
        self.pub.publish(msg)

    def applied(self, msg):
        if msg.header.frame_id != 'base_link':
            raise ValueError('Expected base_link feedback')
        t = ns(msg)
        if self.feedback and t <= ns(self.feedback):
            raise RuntimeError('Invalid feedback time')
        self.feedback = msg
        if not self.status or not self.pub.get_subscription_count():
            return
        if self.start is None:
            if self.route is None:
                return
            self.start = t
        if t < self.next_send:
            return
        # Alternate 40/60 ms on 50 Hz feedback, without catching up after a gap.
        if t - self.next_send >= 20000000:
            self.next_send = t
        self.next_send += 50000000
        ready = (self.route is not None and 0 <= t-self.paired < 350000000
                 and self.matches[-1][1] == 'accepted' and t-self.matches[-1][0] < 1600000000
                 and self.status in ('active', 'waiting'))
        v, w = msg.twist.linear, msg.twist.angular
        cmd = (0., 0., 0.)
        arrived = np.linalg.norm(GOAL - self.pos) < .075
        if ready and not arrived:
            start = time.perf_counter_ns()
            cpu = time.process_time_ns()
            if self.plugins and self.plugins.mppi:
                cmd = self.plugins.command(self.pos, self.yaw, (v.x, v.y, w.z), t)
            else:
                cmd = track(self.route, self.pos, self.yaw)
            self.timing.append((t, time.perf_counter_ns()-start, time.process_time_ns()-cpu))
        self.send(cmd)
        self.history.append([t, self.paired, *self.pos, self.yaw, *cmd, v.x, v.y, w.z,
                             len(self.plans), int(ready), self.status])
        if len(self.history) % 50 == 1:
            print('control', round((t-self.start)*1e-9, 2), self.pos, self.status, ready, flush=True)
        stopped = ready and arrived and max(abs(v.x), abs(v.y), abs(w.z)) < .001
        self.still = self.still+1 if stopped else 0
        self.done = self.still >= 10


def run(out, baseline=False, *, controller='mppi', smooth=None, params=None, planner='astar', replay=None):
    if controller not in ('mppi', 'lookahead'):
        raise ValueError('Unknown controller')
    mppi = controller == 'mppi'
    if smooth is None:
        smooth = replay is None
    references = None
    if replay is not None:
        if baseline or smooth or planner != 'astar':
            raise ValueError('Replay replaces planning and smoothing in the crate trial')
        references = json.loads(replay.read_text())
    if not os.getenv('ROS_DOMAIN_ID') or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise RuntimeError('Choose an unused ROS_DOMAIN_ID and LOCALHOST discovery')
    os.environ.update(GZ_PARTITION=f'avoid_{os.getpid()}',
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(Path('src/navlab_bringup/config/fastdds.xml').resolve()))
    grid, metadata = generate(out)
    rclpy.init()
    node = rclpy.create_node('avoidance_trial')
    plugins = None
    if mppi or smooth:
        from plugins import Plugins
        plugins = Plugins(grid, mppi, smooth, params)
    control = Controller(node, grid, plugins, planner, references)
    settings = dict(controller=controller, mppi=mppi, smooth=smooth, baseline=baseline, planner=planner)
    if replay is not None:
        settings.update(planner='replay', replay_plans=str(replay))
    (out/'settings.json').write_text(json.dumps(settings))
    truth = []
    node.create_subscription(Odometry, '/ground_truth/odom',
                             lambda m: truth.append([ns(m), *pose(m.pose.pose)]), 128)
    processes = []

    def spawn(name, args):
        with (out / (name + '.log')).open('w') as f:
            process = subprocess.Popen(args, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, process))
        return process

    box = None
    try:
        spawn('localization', ['ros2', 'run', 'navlab_localization', 'localization_node', '--ros-args',
                               '-p', 'map_id:=' + metadata['map']])
        spawn('frontend', ['ros2', 'run', 'navlab_localization', 'frontend_node', '--ros-args',
                           '-p', 'frontend:=pointlio', '-p', 'live:=true', '-p', 'folder:='+str(out)])
        spawn('gazebo', ['ros2', 'launch', 'navlab_simulation', 'simulation.launch.py',
                         'headless:=true', 'rviz:=false', 'control:=platform'])
        deadline = time.monotonic() + 150
        while not control.done:
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic() > deadline:
                raise TimeoutError(f'No arrival: {control.matches[-3:]}')
            for name, proc in processes:
                if name != 'box' and proc.poll() is not None:
                    raise RuntimeError(name + ' exited')
            if not baseline and control.start and not box and ns(control.feedback) - control.start >= 4000000000:
                shape = '<geometry><box><size>1.4 1.4 1.2</size></box></geometry>'
                sdf = ('<sdf version="1.9"><model name="crate"><static>true</static>'
                       '<pose>-16.6 0.1 0.6 0 0 0</pose><link name="box">'
                       f'<collision name="solid">{shape}</collision><visual name="body">{shape}</visual>'
                       '</link></model></sdf>')
                (out/'crate.sdf').write_text(sdf)
                (out/'request_ns.txt').write_text(str(ns(control.feedback)))
                box = spawn('box', ['gz', 'service', '-s', '/world/tower/create', '--reqtype',
                                    'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
                                    '--timeout', '4000', '--req', f'sdf_filename: "{out}/crate.sdf"'])
            if box and box.poll() is not None and 'true' not in (out/'box.log').read_text():
                raise RuntimeError('Could not insert obstacle')
    finally:
        if control.feedback:
            control.send((0., 0., 0.))
        for name, proc in reversed(processes):
            if proc.poll() is None:
                if name == 'gazebo':
                    proc.send_signal(signal.SIGINT)
                else:
                    os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=5)
        node.destroy_node()
        rclpy.try_shutdown()
        for name, data in [('truth', truth), ('control', control.history), ('matches', control.matches),
                           ('timing', control.timing)]:
            np.savetxt(out/(name+'.csv'), data, delimiter=',', fmt='%s')
        (out/'plans.json').write_text(json.dumps(control.plans))
        if control.hits:
            np.savetxt(out/'hits.csv', np.vstack(control.hits), delimiter=',', fmt=['%d','%.3f','%.3f'])
        if plugins:
            (out/'plugins.json').write_text(json.dumps(plugins.log))
            plugins.close()
    print('arrived', control.pos, len(control.plans), 'plans', flush=True)


if __name__ == '__main__':
    args = parse_options(tower=False)
    run(args.out.resolve(), args.baseline, controller=args.controller, smooth=args.smooth,
        params=args.nav2_params, planner=args.planner, replay=args.replay_plans)
