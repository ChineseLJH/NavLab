#!/usr/bin/env python3
"""Visualization only. Sample simulation odometry at scan arrival."""
from collections import deque
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import PyKDL as kdl


class ViewPaths:
    def __init__(self, node, qos):
        self.estimate = Path()
        self.truth = Path()
        self.estimate_pub = node.create_publisher(Path, '/lio/path', qos)
        self.truth_pub = node.create_publisher(Path, '/ground_truth/path', qos)
        self.recent = deque(maxlen=256)
        self.origin = None
        self.next_update = 0.
        self.dirty = False

    def observe(self, msg):
        self.recent.append(msg)

    def append(self, odom):
        self.estimate.header = odom.header
        self.estimate.poses.append(PoseStamped(header=odom.header, pose=odom.pose.pose))
        # The offline source can already be several scans ahead of the estimator.
        msg = None
        def key(stamp):
            return stamp.sec, stamp.nanosec
        while self.recent and key(self.recent[0].header.stamp) <= key(odom.header.stamp):
            msg = self.recent.popleft()
        if msg is not None:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            frame = kdl.Frame(kdl.Rotation.Quaternion(q.x, q.y, q.z, q.w), kdl.Vector(p.x, p.y, p.z))
            if self.origin is None:
                self.origin = frame.Inverse()
            relative = self.origin * frame
            sample = PoseStamped()
            sample.header.frame_id = odom.header.frame_id
            sample.header.stamp = msg.header.stamp
            p, q = sample.pose.position, sample.pose.orientation
            p.x, p.y, p.z = relative.p.x(), relative.p.y(), relative.p.z()
            q.x, q.y, q.z, q.w = relative.M.GetQuaternion()
            self.truth.header = sample.header
            self.truth.poses.append(sample)
        self.dirty = True
        if time.monotonic() >= self.next_update:
            self.publish()

    def publish(self):
        self.estimate_pub.publish(self.estimate)
        if self.truth.poses:
            self.truth_pub.publish(self.truth)
        self.dirty = False
        self.next_update = time.monotonic() + 0.25


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    rclpy.init()
    node = rclpy.create_node('trajectory_view')
    view = ViewPaths(node, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Odometry, '/ground_truth/odom', view.observe, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/lio/odom', view.append, 32)
    def flush():
        if view.dirty and time.monotonic() >= view.next_update:
            view.publish()
    node.create_timer(0.25, flush)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
