"""Run in a sourced, isolated ROS domain. Only temporary synthetic data is used."""
import csv
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from rclpy.serialization import serialize_message
import rosbag2_py as rb
from sensor_msgs.msg import Imu, PointCloud2, PointField


def make_bag(path, delayed_imu=False):
    writer = rb.SequentialWriter()
    writer.open(rb.StorageOptions(uri=str(path), storage_id='mcap'), rb.ConverterOptions('', ''))
    for i, (topic, msg) in enumerate([('points', 'PointCloud2'), ('imu', 'Imu')]):
        writer.create_topic(rb.TopicMetadata(id=i, name='/lidar/'+topic, type='sensor_msgs/msg/'+msg,
                                             serialization_format='cdr'))
    # Static IMU initialization followed by a small translation past three walls.
    xy = np.mgrid[-3:3:0.12, -3:3:0.12].reshape(2, -1).T
    plane = np.column_stack((xy, np.full(len(xy), 3.)))
    xyz = np.vstack([np.roll(plane, axis, axis=1) for axis in range(3)]).astype('<f4')
    cloud = PointCloud2(height=1, width=len(xyz), point_step=12, row_step=len(xyz)*12, is_dense=True)
    cloud.fields = [PointField(name=k, offset=i*4, datatype=7, count=1) for i,k in enumerate('xyz')]
    imu = Imu()
    imu.linear_acceleration.z = 9.81
    delayed = []
    for i in range(181):
        stamp = 1000000000 + i*5000000
        for topic, msg in [('points', cloud), ('imu', imu)]:
            if topic == 'points' and i % 20:
                continue
            if topic == 'points':
                shifted = xyz.copy()
                shifted[:, 0] -= max(0, i//20-3)*0.025
                msg.data = shifted.tobytes()
            msg.header.frame_id = 'lidar_link'
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1000000000)
            # One delayed IMU burst spans more scans than the offline ACK window.
            if delayed_imu and topic == 'imu' and 0 < i <= 120:
                delayed.append(serialize_message(msg))
                if i == 120:
                    for offset, raw in enumerate(delayed, 1):
                        writer.write('/lidar/imu', raw, stamp+offset)
            else:
                writer.write('/lidar/'+topic, serialize_message(msg), stamp)


def test_mapping():
    with tempfile.TemporaryDirectory(prefix='navlab-synthetic-') as tmp:
        root = Path(tmp)
        make_bag(root/'bag')
        make_bag(root/'delayed', delayed_imu=True)
        cases = [('kiss_icp', 'offline', 0)]
        for name, warmup in [('fastlio2', 3), ('pointlio', 1), ('dlio', 2)]:
            cases.extend((name, mode, warmup) for mode in ('offline', 'realtime'))
        runs = [(name, mode, warmup, 'bag') for name, mode, warmup in cases]
        runs.append(('pointlio', 'offline', 1, 'delayed'))
        runs.append(('dlio', 'offline', 2, 'delayed'))
        for frontend, mode, warmup, bag in runs:
            output = root/(frontend+'_'+mode+'_'+bag)
            subprocess.run(['ros2','launch','navlab_bringup','mapping.launch.py',
                            'frontend:='+frontend, 'mode:='+mode, 'startup_delay:=0.0',
                            'bag:='+str(root/bag), 'output:='+str(output)], check=True, timeout=55)
            folder, = output.iterdir()
            meta = json.loads((folder/'run.json').read_text())
            stats = json.loads((folder/'performance.json').read_text())
            rows = list(csv.DictReader((folder/'timing.csv').read_text().splitlines()))
            assert meta['status']=='complete' and meta['initializing']==warmup
            assert len(rows)==10 and stats['missing']==0 and meta['paired']==10-warmup
            assert stats['end_to_end_ms']['count']==10-warmup
            assert (folder/'map.pcd').stat().st_size > 1000
            poses = np.loadtxt(folder/'frontend.tum')
            assert np.isfinite(poses).all()
            assert poses[-1, 1] - poses[0, 1] > 0.04, poses
            assert all(int(r['imu_samples']) > 0 for r in rows[1:]) == (frontend != 'kiss_icp')
            assert stats['frontend_ms']['over_budget'] == sum(
                float(r['frontend_ms']) > 100 for r in rows if r['status']=='paired')
            assert all(float(r['frontend_ms'])>=0 for r in rows)
            print(frontend, mode, bag, 'verified', meta['paired'], 'pairs', flush=True)


if __name__ == '__main__':
    test_mapping()
