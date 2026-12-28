"""Isolated ROS domain only. No controller, simulated clock or real robot."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
import yaml

from grid import (generate, replay_start, at, clearance, sample, GOALS, START, FREE,
                  BLOCKED, UNKNOWN, ORIGIN, RES, STEP)


def wait(node, future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=20.)
    if not future.done():
        raise TimeoutError('ROS operation timed out')
    return future.result()


def activate(node, name):
    client = node.create_client(ChangeState, f'/{name}/change_state')
    if not client.wait_for_service(timeout_sec=12.):
        raise TimeoutError(name)
    for transition in [Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]:
        req = ChangeState.Request()
        req.transition.id = transition
        if not wait(node, client.call_async(req)).success:
            raise RuntimeError(f'{name}: transition {transition} failed')


def pose(xy):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.pose.position.x, p.pose.position.y = xy
    p.pose.orientation.w = 1.
    return p


def check_map(node, grid):
    maps = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/map', maps.append, qos)
    activate(node, 'map_server')
    deadline = time.monotonic() + 10
    while not maps:
        if time.monotonic() > deadline:
            raise TimeoutError('No /map')
        rclpy.spin_once(node, timeout_sec=.2)
    msg = maps[0]
    origin = msg.info.origin
    expected = np.where(grid == FREE, 0, np.where(grid == BLOCKED, 100, -1))
    if (msg.header.frame_id != 'map' or (msg.info.height, msg.info.width) != grid.shape
            or not np.isclose(msg.info.resolution, RES)
            or (origin.position.x, origin.position.y) != ORIGIN
            or not np.isclose(abs(origin.orientation.w), 1)
            or not np.array_equal(np.array(msg.data).reshape(grid.shape), expected)):
        raise ValueError('Nav2 /map disagrees with projected grid')


def plan(node, client, grid, start, xy, csv):
    goal = ComputePathToPose.Goal()
    goal.start, goal.goal = pose(start), pose(xy)
    goal.planner_id, goal.use_start = 'GridBased', True
    handle = wait(node, client.send_goal_async(goal))
    if not handle.accepted:
        raise RuntimeError('Action goal rejected')
    response = wait(node, handle.get_result_async())
    result = response.result
    path = np.asarray([(p.pose.position.x, p.pose.position.y) for p in result.path.poses])
    direct = np.array([start, xy])
    row = dict(start=start, goal=xy, error_code=result.error_code, status=response.status,
               poses=len(path), direct_m=float(np.linalg.norm(direct[1] - direct[0])),
               straight_hits_obstacle=bool(np.any(at(grid, sample(direct)) == BLOCKED)))
    if len(path):
        if len(path) < 2 or result.path.header.frame_id != 'map' or not np.isfinite(path).all():
            raise ValueError('Invalid path')
        line = sample(path)
        row.update(length_m=float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()),
                   off_free_samples=int(np.count_nonzero(at(grid, line) != FREE)),
                   start_error_m=float(np.linalg.norm(path[0] - start)),
                   goal_error_m=float(np.linalg.norm(path[-1] - xy)),
                   blocked_m=clearance(grid, BLOCKED, line),
                   unknown_m=clearance(grid, UNKNOWN, line))
        np.savetxt(csv, path, delimiter=',', header='x_m,y_m', comments='', fmt='%.9f')
    return row


def experiment(node, out, grid, replay, radius):
    check_map(node, grid)
    activate(node, 'planner_server')
    client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    if not client.wait_for_server(timeout_sec=10.):
        raise TimeoutError('No planner action')
    cases = {label: (START, xy) for label, xy in GOALS.items()}
    if replay:
        cases['gicp'] = (replay['xyz_xyzw'][:2], GOALS['entrance'])
    rows = {}
    for label, (start, xy) in cases.items():
        rows[label] = plan(node, client, grid, start, xy, out / f'{label}.csv')
        print(label, rows[label], flush=True)
    results = dict(replay=replay, radius_m=radius, sampling_step_m=STEP, paths=rows)
    (out / 'paths.json').write_text(json.dumps(results, indent=2) + '\n')
    for label, row in rows.items():
        if label in ('pillar', 'unknown'):
            value = BLOCKED if label == 'pillar' else UNKNOWN
            if (at(grid, row['goal']) != value or row['poses'] or row['error_code'] not in (206, 208)
                    or row['status'] != GoalStatus.STATUS_ABORTED):
                raise ValueError(f'Unexpected negative case: {label}')
        elif (row['status'] != GoalStatus.STATUS_SUCCEEDED or row['error_code'] or not row['poses']
              or row['off_free_samples'] or max(row['goal_error_m'], row['start_error_m']) > RES
              or min(row['blocked_m'], row['unknown_m']) - STEP / 2 <= radius):
            raise ValueError(f'Path failed validation: {label}')
    if not rows['detour']['straight_hits_obstacle']:
        raise ValueError('Detour case no longer intersects an obstacle')


def main(out, archive):
    if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or not os.getenv('ROS_DOMAIN_ID'):
        raise RuntimeError('Use a private ROS_DOMAIN_ID and localhost discovery')
    grid, metadata = generate(out)
    replay = replay_start(archive, metadata) if archive else None
    params = Path(__file__).with_name('planner.yaml').resolve()
    config = yaml.safe_load(params.read_text())
    radius = config['global_costmap']['global_costmap']['ros__parameters']['robot_radius']
    commands = [
        ['tf2_ros', 'static_transform_publisher', '--frame-id', 'map',
         '--child-frame-id', 'planner_fixture', '--x', str(START[0]), '--y', str(START[1])],
        ['nav2_map_server', 'map_server', '--ros-args', '-p', 'yaml_filename:=' + str(out / 'ground.yaml')],
        ['nav2_planner', 'planner_server', '--ros-args', '--params-file', str(params)]]
    processes = []
    rclpy.init()
    node = rclpy.create_node('navlab_study')
    try:
        for pkg, exe, *args in commands:
            binary = Path(get_package_prefix(pkg)) / 'lib' / pkg / exe
            processes.append(subprocess.Popen([str(binary), *args]))
        experiment(node, out, grid, replay, radius)
    finally:
        for process in reversed(processes):
            process.terminate()
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path, help='New output directory')
    parser.add_argument('--replay', type=Path, help='Add a start from a 03 GICP audit directory')
    args = parser.parse_args()
    main(args.out.resolve(), args.replay)
