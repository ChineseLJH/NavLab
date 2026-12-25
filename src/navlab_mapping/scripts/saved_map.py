#!/usr/bin/env python3
"""Publish a completed NavLab map and optional trajectory once for late RViz subscribers."""
from pathlib import Path

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as Route
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField

from navlab_mapping.saved import read_map, saved_frame


def main():
    rclpy.init()
    node = rclpy.create_node('saved_map')
    folder = Path(node.declare_parameter('folder', '').value)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    xyz = read_map(folder)
    cloud = PointCloud2(height=1, width=len(xyz), point_step=12, row_step=12*len(xyz), is_dense=True)
    trajectory = folder / 'optimized.tum'
    frame = saved_frame(folder)
    if not trajectory.is_file():
        trajectory = folder / 'frontend.tum'
    cloud.header.frame_id = frame
    cloud.fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
                    for i, k in enumerate('xyz')]
    cloud.data = xyz.tobytes()
    node.create_publisher(PointCloud2, 'map', qos).publish(cloud)
    node.get_logger().info(f'{folder}: {len(xyz)} points')
    if trajectory.is_file():
        route = Route()
        route.header.frame_id = frame
        for t, x, y, z, qx, qy, qz, qw in np.loadtxt(trajectory, ndmin=2).tolist():
            pose = PoseStamped()
            pose.header.frame_id = frame
            pose.header.stamp.sec, pose.header.stamp.nanosec = divmod(round(t*1e9), 10**9)
            p, q = pose.pose.position, pose.pose.orientation
            p.x, p.y, p.z = x, y, z
            q.x, q.y, q.z, q.w = qx, qy, qz, qw
            route.poses.append(pose)
        node.create_publisher(Route, 'path', qos).publish(route)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
