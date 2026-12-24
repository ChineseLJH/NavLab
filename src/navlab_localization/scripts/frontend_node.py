#!/usr/bin/env python3
"""Run one odometry adapter in its own process, on sensor time."""
import json
from pathlib import Path
import resource
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

from navlab_evaluation.performance import Trace, ns, stats
from navlab_localization.kiss_icp import KissAdapter


def main():
    rclpy.init()
    node = rclpy.create_node('frontend')
    output = Path(node.declare_parameter('folder', '.').value)
    name = node.declare_parameter('frontend', 'kiss_icp').value
    voxel = node.declare_parameter('icp_voxel', 1.0).value
    adapter = KissAdapter(voxel)
    trace = Trace(output, 'frontend', ['status', 'points', 'imu_samples', 'pending_scans',
                                      'arrival_ns', 'start_ns', 'done_ns'])
    odom = node.create_publisher(Odometry, '/lio/odom', 16)
    frames = node.create_publisher(PointCloud2, '/lio/cloud_body', 8)
    tf = node.create_publisher(TFMessage, '/tf', 16)
    initializing = node.create_publisher(Header, '/lio/initializing', 16)
    times = []
    previous = -1

    def receive_scan(msg):
        nonlocal previous
        arrival = time.monotonic_ns()
        stamp = ns(msg.header.stamp)
        if stamp <= previous:
            raise ValueError('Non-increasing scan timestamp')
        previous = stamp
        start = time.monotonic_ns()
        pose, cloud = adapter.process(msg)
        done = time.monotonic_ns()
        trace.record(stamp, 'estimated', msg.width*msg.height, 0, 0, arrival, start, done)
        times.append((done-start)/1e6)
        transform = TransformStamped(header=pose.header, child_frame_id=pose.child_frame_id)
        p = pose.pose.pose.position
        tr = transform.transform.translation
        tr.x, tr.y, tr.z = p.x, p.y, p.z
        transform.transform.rotation = pose.pose.pose.orientation
        tf.publish(TFMessage(transforms=[transform]))
        odom.publish(pose)
        frames.publish(cloud)
    node.create_subscription(PointCloud2, '/lidar/points', receive_scan, 8)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        trace.file.close()
        adapter.close()
        report = dict(frontend=name, voxel_m=voxel, processed=len(times), initializing=0,
                      queued=0, peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        report.update({'adapter_'+k:v for k,v in stats(times).items()})
        (output / 'frontend.json').write_text(json.dumps(report, indent=2)+'\n')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
