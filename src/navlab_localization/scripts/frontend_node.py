#!/usr/bin/env python3
"""Run one odometry adapter in its own process, on sensor time."""
from collections import deque
import json
from pathlib import Path
import resource
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

from navlab_evaluation.performance import Trace, ns, stats
from navlab_localization.frontends import FRONTENDS
from navlab_localization.lio import LioAdapter
from navlab_localization.kiss_icp import KissAdapter


def main():
    rclpy.init()
    node = rclpy.create_node('frontend')
    output = Path(node.declare_parameter('folder', '.').value)
    name = node.declare_parameter('frontend', 'kiss_icp').value
    spec = FRONTENDS[name]
    use_imu = spec.use_imu
    if use_imu:
        parameter = spec.prefix + '_voxel'
        voxel = node.declare_parameter(parameter, spec.voxel).value
        adapter = LioAdapter(name, voxel)
    elif name == 'kiss_icp':
        voxel = node.declare_parameter('icp_voxel', spec.voxel).value
        adapter = KissAdapter(voxel)
    else:
        raise ValueError(f'Unknown frontend {name}')
    trace = Trace(output, 'frontend', ['status', 'points', 'imu_samples', 'pending_scans',
                                      'arrival_ns', 'start_ns', 'done_ns'])
    odom = node.create_publisher(Odometry, '/lio/odom', 16)
    frames = node.create_publisher(PointCloud2, '/lio/cloud_body', 8)
    tf = node.create_publisher(TFMessage, '/tf', 16)
    initializing = node.create_publisher(Header, '/lio/initializing', 16)
    times = []
    scans = deque()
    samples = deque(maxlen=2000)
    warmup = 0
    previous = -1

    def drain():
        nonlocal warmup, previous
        while scans:
            msg, arrival = scans[0]
            stamp = ns(msg.header.stamp)
            if stamp <= previous:
                raise ValueError('Non-increasing scan timestamp')
            if use_imu and (not samples or samples[-1][0] < stamp):
                return
            scans.popleft()
            batch = []
            while samples and samples[0][0] <= stamp:
                batch.append(samples.popleft())
            if use_imu and previous >= 0 and (not batch or batch[-1][0] < stamp):
                # Interpolate the IMU boundary only when the sensor clocks are out of phase.
                if not batch:
                    raise ValueError('No IMU samples between consecutive scans')
                t0, a = batch[-1]
                t1, b = samples[0]
                alpha = (stamp-t0)/(t1-t0)
                batch.append((stamp, tuple(x+alpha*(y-x) for x, y in zip(a, b))))
            previous = stamp
            start = time.monotonic_ns()
            result = adapter.process(msg, batch)
            done = time.monotonic_ns()
            trace.record(stamp, 'initializing' if result is None else 'estimated',
                         msg.width*msg.height, len(batch), len(scans), arrival, start, done)
            if result is None:
                warmup += 1
                initializing.publish(msg.header)
                continue
            times.append((done-start)/1e6)
            pose, cloud = result
            transform = TransformStamped(header=pose.header, child_frame_id=pose.child_frame_id)
            p = pose.pose.pose.position
            tr = transform.transform.translation
            tr.x, tr.y, tr.z = p.x, p.y, p.z
            transform.transform.rotation = pose.pose.pose.orientation
            tf.publish(TFMessage(transforms=[transform]))
            odom.publish(pose)
            frames.publish(cloud)

    def receive_imu(msg):
        t = ns(msg.header.stamp)
        if msg.header.frame_id != 'lidar_link' or (samples and t <= samples[-1][0]):
            raise ValueError('Expected ordered IMU samples in lidar_link')
        a, g = msg.linear_acceleration, msg.angular_velocity
        samples.append((t, (a.x, a.y, a.z, g.x, g.y, g.z)))
        drain()

    def receive_scan(msg):
        if len(scans) >= 16:
            raise RuntimeError('IMU did not reach queued scan timestamps')
        scans.append((msg, time.monotonic_ns()))
        drain()

    if use_imu:
        live = node.declare_parameter('live', False).value
        policy = ReliabilityPolicy.BEST_EFFORT if live else ReliabilityPolicy.RELIABLE
        node.create_subscription(Imu, '/lidar/imu', receive_imu, QoSProfile(depth=512, reliability=policy))
    node.create_subscription(PointCloud2, '/lidar/points', receive_scan, 8)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        trace.file.close()
        adapter.close()
        report = dict(frontend=name, voxel_m=voxel, processed=len(times), initializing=warmup,
                      queued=len(scans), peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        report.update({'adapter_'+k:v for k,v in stats(times).items()})
        (output / 'frontend.json').write_text(json.dumps(report, indent=2)+'\n')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
