#!/usr/bin/env python3
"""Publish selected sensor streams with bounded offline or original-time playback."""
from collections import deque
import json
from pathlib import Path
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from navlab_evaluation.performance import Trace, ns, summarize


def run(node):
    param = lambda name, default: node.declare_parameter(name, default).value
    path = param('bag', '')
    folder = Path(param('folder', '.'))
    expected = param('expected', 0)
    keep_view = param('keep_view', False)
    points = node.create_publisher(PointCloud2, '/lidar/points', 8)
    clock = node.create_publisher(Clock, '/clock', 10)
    truth = node.create_publisher(Odometry, '/ground_truth/odom', 64) if keep_view else None
    imu = node.create_publisher(Imu, '/lidar/imu', 512) if param('use_imu', False) else None
    mode = param('mode', 'offline')
    offline = mode == 'offline'
    pending = set()
    trace = Trace(folder, 'source', ['sent_ns', 'in_flight', 'schedule_lag_ms'])

    def confirm(header):
        stamp = ns(header.stamp)
        if stamp not in pending:
            raise RuntimeError('Unexpected acknowledgement. Check ROS domain and timestamps.')
        pending.remove(stamp)

    paired = node.create_subscription(Header, '/mapping/paired', confirm, 64)
    finish = node.create_client(Trigger, '/mapping/finish')

    def wait_for(test, label):
        deadline = time.monotonic() + 30
        while not test():
            if not rclpy.ok():
                raise ExternalShutdownException()
            if time.monotonic() > deadline:
                raise TimeoutError(f'Timed out waiting for {label}, outstanding scans: {len(pending)}')
            rclpy.spin_once(node, timeout_sec=0.05)

    def ready():
        return (points.get_subscription_count() and (imu is None or imu.get_subscription_count())
                and paired.get_publisher_count() and finish.service_is_ready() and all(
                    node.count_publishers(t) and any(s.node_name == 'map_recorder'
                        for s in node.get_subscriptions_info_by_topic(t))
                    for t in ('/lio/odom', '/lio/cloud_body', '/lio/initializing')))

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    topics = ['/lidar/points', '/ground_truth/odom']
    if imu is not None:
        topics.append('/lidar/imu')
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    wait_for(ready, 'frontend and recorder')
    sent = imu_count = 0
    origin = None
    first_stamp = None
    last_truth = last_imu = -1

    def pace(t):
        nonlocal origin
        if offline:
            return ''
        if origin is None:
            origin = time.monotonic_ns()-t
        deadline = origin+t
        while (remaining := deadline-time.monotonic_ns()) > 0:
            rclpy.spin_once(node, timeout_sec=min(remaining/1e9, 0.05))
        rclpy.spin_once(node, timeout_sec=0.)
        return (time.monotonic_ns()-deadline)/1e6

    def records():
        # MCAP order is arrival order. When the offline window is full, keep
        # reading until IMU covers outstanding scans before blocking on their ACKs.
        buffered = deque()
        while buffered or reader.has_next():
            needs_imu = (offline and imu is not None and len(pending) >= 4
                         and last_imu < max(pending))
            if buffered and not needs_imu:
                yield '/lidar/points', buffered.popleft()
                continue
            if not reader.has_next():
                raise RuntimeError('IMU ended before outstanding scans')
            topic, raw, _ = reader.read_next()
            if needs_imu and topic == '/lidar/points':
                if len(buffered) >= 32:
                    raise RuntimeError('IMU lag exceeds 32 buffered scans')
                buffered.append(raw)
                continue
            yield topic, raw

    print(f'{mode}: {expected} scans', flush=True)
    with (folder / 'ground_truth.tum').open('w') as out:
        for topic, raw in records():
            if sent == expected and (last_truth < 0 or last_truth >= stamp) and (
                    imu is None or last_imu >= stamp):
                break
            if topic == '/ground_truth/odom':
                msg = deserialize_message(raw, Odometry)
                t = msg.header.stamp
                last_truth = ns(t)
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                print(f'{t.sec}.{t.nanosec:09d}', p.x, p.y, p.z, q.x, q.y, q.z, q.w, file=out)
                if truth is not None:
                    truth.publish(msg)
                continue
            if topic == '/lidar/imu':
                sample = deserialize_message(raw, Imu)
                last_imu = ns(sample.header.stamp)
                pace(last_imu)
                imu.publish(sample)
                imu_count += 1
                continue
            if sent == expected:
                break
            # Only gate scans. IMU records following a scan may be needed to finish that scan.
            if offline:
                wait_for(lambda: len(pending) < 4, 'map insertion')
            scan = deserialize_message(raw, PointCloud2)
            stamp = ns(scan.header.stamp)
            lag = pace(stamp)
            pending.add(stamp)
            clock.publish(Clock(clock=scan.header.stamp))
            now = time.monotonic_ns()
            if first_stamp is None:
                first_stamp, start = stamp, now
            points.publish(scan)
            trace.record(stamp, now, len(pending), lag)
            sent += 1
    if not sent or sent != expected:
        raise RuntimeError(f'Expected {expected} scans, read {sent}')
    if imu is not None and last_imu < stamp:
        raise RuntimeError('IMU stream does not cover the last scan timestamp')
    wait_for(lambda: not pending if offline else stamp not in pending, 'final scans')
    elapsed = (time.monotonic_ns()-start)/1e9
    trace.file.close()
    stats = dict(mode=mode, sent=sent, confirmed=sent-len(pending), imu_samples=imu_count,
                 input_duration_s=(stamp-first_stamp)/1e9, first_send_to_last_ack_s=elapsed,
                 scans_per_second=sent/elapsed)
    (folder / 'source.json').write_text(json.dumps(stats, indent=2)+'\n')
    result = finish.call_async(Trigger.Request())
    wait_for(result.done, 'map export')
    response = result.result()
    summarize(folder)
    if not response.success:
        raise RuntimeError(response.message)
    print(response.message, flush=True)
    if keep_view:
        print('Close RViz or press Ctrl+C to exit.', flush=True)
        rclpy.spin(node)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('bag_source')
    try:
        run(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
