"""Make two small MCAP inputs for the README, without Gazebo or a live ROS graph."""
import argparse
from pathlib import Path
import re

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import serialize_message
import rosbag2_py as rb
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2, PointField


def corner():
    """Three perpendicular surfaces, sampled every 12 cm."""
    xy = np.mgrid[-3:3:0.12, -3:3:0.12].reshape(2, -1).T
    plane = np.column_stack((xy, np.full(len(xy), 3.)))
    xyz = np.vstack([np.roll(plane, axis, axis=1) for axis in range(3)]).astype('<f4')
    cloud = PointCloud2(height=1, width=len(xyz), point_step=12, row_step=len(xyz)*12, is_dense=True)
    cloud.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                    for i, k in enumerate('xyz')]
    cloud.header.frame_id = 'lidar_link'
    return xyz, cloud


def write_motion(path, axis):
    xyz, cloud = corner()
    clock, imu, truth = Clock(), Imu(), Odometry()
    imu.header.frame_id = 'lidar_link'
    imu.linear_acceleration.z = 9.81
    truth.header.frame_id = 'odom'
    truth.child_frame_id = 'lidar_link'
    truth.pose.pose.orientation.w = 1.0
    streams = [
        ('/clock', 'rosgraph_msgs/msg/Clock', clock, 1),
        ('/ground_truth/odom', 'nav_msgs/msg/Odometry', truth, 20),
        ('/lidar/imu', 'sensor_msgs/msg/Imu', imu, 5),
        ('/lidar/points', 'sensor_msgs/msg/PointCloud2', cloud, 100),
    ]
    writer = rb.SequentialWriter()
    writer.open(rb.StorageOptions(uri=str(path), storage_id='mcap'), rb.ConverterOptions('', ''))
    for i, (topic, kind, _, _) in enumerate(streams):
        writer.create_topic(rb.TopicMetadata(id=i, name=topic, type=kind, serialization_format='cdr'))

    # Rest for gravity initialization, then translate at 0.5 m/s² along one axis.
    for ms in range(1501):
        stamp = 1_000_000_000 + ms * 1_000_000
        clock.clock.sec, clock.clock.nanosec = divmod(stamp, 10**9)
        t = max(0, ms - 500) / 1000
        distance = 0.25 * t**2
        setattr(imu.linear_acceleration, axis, 0.5 if ms >= 500 else 0.0)
        setattr(truth.pose.pose.position, axis, distance)
        setattr(truth.twist.twist.linear, axis, 0.5 * t)
        if ms % 100 == 0:
            shifted = xyz.copy()
            shifted[:, 0 if axis == 'x' else 1] -= distance
            cloud.data = shifted.tobytes()
        for topic, _, msg, period in streams:
            if ms % period == 0:
                if msg is not clock:
                    msg.header.stamp = clock.clock
                writer.write(topic, serialize_message(msg), stamp)
    writer.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('name', help='New dataset prefix, e.g. demo_01')
    name = parser.parse_args().name
    if not re.fullmatch(r'[a-z0-9][a-z0-9_]*', name):
        parser.error('Use lowercase letters, digits and underscores')
    pair = [Path('bags') / f'{name}_{role}' for role in ('map', 'query')]
    for path in pair:
        if path.exists() or path.is_symlink():
            parser.error(f'{path} exists, choose a new prefix')
    Path('bags').mkdir(exist_ok=True)
    for path, axis in zip(pair, 'xy'):
        write_motion(path, axis)
        print(path)
