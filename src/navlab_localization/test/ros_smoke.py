"""Exercise installed nodes with one real archived scan and a deliberate map miss."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

from navlab_localization.registration import METHODS, compose
from navlab_localization.snapshot import outputs
from navlab_mapping.offline import read_tum
from navlab_mapping.saved import read_xyz


def exercise(node, method, ref, points, pose, auto=False):
    messages = {'pose': [], 'tf': [], 'diag': []}
    for kind, cls, topic in [('pose', PoseStamped, '/localization/pose'), ('tf', TFMessage, '/tf'),
                             ('diag', DiagnosticArray, '/localization/status')]:
        node.create_subscription(cls, topic, messages[kind].append, 16)
    odom = node.create_publisher(Odometry, '/lio/odom', 16)
    cloud = node.create_publisher(PointCloud2, '/lio/cloud_body', 16)

    def spin_until(predicate):
        timeout = time.monotonic() + 20
        while not predicate():
            if process.poll() is not None:
                raise RuntimeError(f'{method} exited with {process.returncode}')
            if time.monotonic() >= timeout:
                raise TimeoutError({k: len(v) for k, v in messages.items()})
            rclpy.spin_once(node, timeout_sec=0.05)

    def send(sec, nanosec=0, shift=0., mismatch=False):
        msg = PointCloud2()
        msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nanosec
        o, c = outputs(msg, pose, points + shift, len(points))
        if mismatch:
            o.header.stamp = type(c.header.stamp)(sec=sec, nanosec=nanosec+1)
        cloud.publish(c)
        odom.publish(o)

    # Simulate a known but imperfect initial map <- odom on the same-start fixture.
    half_yaw = math.radians(5) / 2
    initial = [0.5, 0., 0., 0., 0., math.sin(half_yaw), math.cos(half_yaw)]
    process = subprocess.Popen(
        ['./navlab.sh', 'localize', '--ros-args', '-p', f'map_id:={ref}', '-p', f'method:={method}']
        + ([] if auto else ['-p', f'initial_map_odom:={initial}']),
        env=dict(os.environ, NAVLAB_DOMAIN_ID=os.environ['ROS_DOMAIN_ID'], NAVLAB_REBUILD='0'))
    try:
        spin_until(lambda: odom.get_subscription_count() and cloud.get_subscription_count()
                   and all(node.count_publishers(t) for t in ('/tf', '/localization/pose', '/localization/status')))
        if auto:
            send(0, shift=200.)
            spin_until(lambda: len(messages['diag']) == 1)
            assert messages['diag'].pop().status[0].message == 'insufficient_points'
            assert not messages['pose'] and not messages['tf']
        send(0, 100_000_000, mismatch=True)
        send(1)
        spin_until(lambda: all(messages.values()))
        assert messages['pose'][0].header.stamp.sec == 1
        send(1, 100_000_000)
        spin_until(lambda: len(messages['pose']) == 2 and len(messages['tf']) == 2)
        assert len(messages['diag']) == 1
        send(2, shift=200.)
        spin_until(lambda: len(messages['diag']) == 2)
        send(3)
        spin_until(lambda: all(len(v) >= 3 for v in messages.values()))
        statuses = [m.status[0].message for m in messages['diag']]
        for i, msg in enumerate(messages['diag']):
            keys = {v.key for v in msg.status[0].values}
            assert ('bbs_ms' in keys) == (auto and i == 0)
        assert statuses == ['accepted', 'no_support', 'accepted'], statuses
        for msg, output in zip(messages['tf'], messages['pose'], strict=True):
            tf = msg.transforms[0]
            assert (tf.header.frame_id, tf.child_frame_id) == ('map', 'odom')
            assert output.header.frame_id == 'map' and output.header.stamp == tf.header.stamp
            tr, rot = tf.transform.translation, tf.transform.rotation
            expected = compose(np.array([tr.x, tr.y, tr.z, rot.x, rot.y, rot.z, rot.w]), pose)
            p, q = output.pose.position, output.pose.orientation
            np.testing.assert_allclose([p.x, p.y, p.z], expected[:3], atol=1e-7)
            orientation = Rotation.from_quat([q.x, q.y, q.z, q.w])
            assert (orientation.inv() * Rotation.from_quat(expected[3:])).magnitude() < 1e-7
            assert np.linalg.norm(expected[:3] - pose[:3]) < 0.1
            assert (orientation.inv() * Rotation.from_quat(pose[3:])).magnitude() < math.radians(1)
        for stamps in ([m.transforms[0].header.stamp for m in messages['tf']],
                       [m.header.stamp for m in messages['pose']]):
            assert [s.sec for s in stamps] == [1, 1, 3]
        print(method, statuses)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        process.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map')
    parser.add_argument('query', type=Path)
    args = parser.parse_args()
    if not os.environ.get('ROS_DOMAIN_ID') or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        parser.error('Use a dedicated ROS_DOMAIN_ID and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST')
    t, poses = read_tum(args.query / 'frontend.tum')
    xyz = read_xyz(args.query / 'clouds' / f'{t[0]}.pcd')
    rclpy.init()
    try:
        for method, auto in [('gicp', True)] + [(m, False) for m in METHODS]:
            node = rclpy.create_node('check_map_localization')
            try:
                exercise(node, method, args.map, xyz, poses[0], auto)
            finally:
                node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
