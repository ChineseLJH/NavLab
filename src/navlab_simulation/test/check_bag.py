"""Audit simulation MCAP header timing, independent of cross-topic arrival order."""
import argparse

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2

TOPICS = {
    '/clock': (Clock, 1, None),
    '/lidar/points': (PointCloud2, 100, 'lidar_link'),
    '/lidar/imu': (Imu, 5, 'lidar_link'),
    '/ground_truth/odom': (Odometry, 20, 'odom'),
}


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))
    streams = {name: [] for name in TOPICS}
    while reader.has_next():
        topic, raw, recorded = reader.read_next()
        kind, _, frame = TOPICS[topic]
        msg = deserialize_message(raw, kind)
        if frame and msg.header.frame_id != frame:
            raise ValueError(f'{topic} unexpected frame {msg.header.frame_id!r}')
        t = msg.clock if kind is Clock else msg.header.stamp
        row = [t.sec * 10**9 + t.nanosec, recorded]
        if kind is Imu:
            a, w = msg.linear_acceleration, msg.angular_velocity
            row.extend([a.x, a.y, a.z, w.x, w.y, w.z])
        elif kind is Odometry:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            row.extend([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        elif kind is PointCloud2 and not msg.data:
            raise ValueError(f'Empty point cloud at {row[0]}')
        streams[topic].append(row)
    return {topic: np.asarray(rows) for topic, rows in streams.items()}


def audit(streams):
    errors = []
    for topic, rows in streams.items():
        if len(rows) < 2 or not np.isfinite(rows).all():
            raise ValueError(f'{topic} missing or invalid')
        stamps = rows[:, 0]
        dt = np.diff(stamps) / 1e6
        offset = (rows[:, 1] - stamps) / 1e6
        period = TOPICS[topic][1]
        gaps = np.count_nonzero(dt != period)
        print(f'{topic}: n={len(rows)}, {stamps[0]/1e9:.3f}..{stamps[-1]/1e9:.3f} s, '
              f'{1000/dt.mean():.4f} Hz, dt={dt.min():g}..{dt.max():g} ms, '
              f'off-period={gaps}, bag-header={offset.min():g}..{offset.max():g} ms')
        if stamps[0] <= 0 or gaps:
            errors.append(f'{topic} invalid start or irregular timestamps')
            for idx in np.flatnonzero(dt != period)[:5]:
                print(f'  gap or reversal: {stamps[idx]/1e9:.6f} -> {stamps[idx+1]/1e9:.6f} s')
        # Receipt times can lead or trail a sensor slightly due to bridging.
        if abs(offset).max() >= 1000:
            errors.append(f'{topic} check recorder clock or transport latency')
    points = streams['/lidar/points'][:, 0]
    for topic in ('/clock', '/lidar/imu', '/ground_truth/odom'):
        t = streams[topic][:, 0]
        if t[0] > points[0] or t[-1] < points[-1]:
            errors.append(f'{topic} does not cover the full scan interval')
        matches = np.isin(points, t).sum()
        print(f'{topic} exact scan stamps: {matches}/{len(points)}')
        if matches != len(points):
            errors.append(f'{topic} missing {len(points)-matches} scan timestamps')
    if errors:
        raise ValueError(', '.join(errors))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    audit(read_bag(parser.parse_args().bag))
