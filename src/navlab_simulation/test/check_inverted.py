"""Check the default static BuildingFull launch in a separate ROS domain."""
import os
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu


def stamp(msg):
    s = msg.header.stamp
    return s.sec*10**9+s.nanosec


def main():
    rclpy.init()
    node = rclpy.create_node('check_inverted')
    scans, imu = {}, {}

    def on_scan(msg):
        assert msg.header.frame_id == 'lidar_link'
        assert (msg.width, msg.height) == (1440, 64)
        points = np.ndarray((msg.height, msg.width, 3), dtype='<f4', buffer=msg.data,
                            strides=(msg.row_step, msg.point_step, 4))
        x, y, z = points[np.isfinite(points).all(axis=2)].T
        angle = np.degrees(np.arctan2(z, np.hypot(x, y)))
        # The stationary scanner is 50 cm above the flat starting surface.
        floor = np.median(z[np.hypot(x, y) < 1.0])
        scans[stamp(msg)] = (angle.min(), angle.max(), floor)

    def on_imu(msg):
        assert msg.header.frame_id == 'lidar_link'
        a, w = msg.linear_acceleration, msg.angular_velocity
        imu[stamp(msg)] = (a.x, a.y, a.z, w.x, w.y, w.z)

    node.create_subscription(PointCloud2, '/lidar/points', on_scan, 10)
    node.create_subscription(Imu, '/lidar/imu', on_imu, qos_profile_sensor_data)
    env = dict(os.environ, GZ_PARTITION=f'inverted_{os.getpid()}')
    process = subprocess.Popen(['ros2', 'launch', 'navlab_simulation', 'simulation.launch.py',
                                'rviz:=false', 'headless:=true'], env=env, start_new_session=True)
    try:
        until = time.monotonic()+80
        while len(scans) < 45 or len(imu) < 900 or max(imu) < max(scans) or min(imu) > sorted(scans)[-40]:
            if time.monotonic() > until or process.poll() is not None:
                raise RuntimeError(f'No stable stream: {len(scans)} scans, {len(imu)} IMUs')
            rclpy.spin_once(node, timeout_sec=.1)
        times = sorted(scans)[-40:]
        values = np.array([scans[t] for t in times])
        samples = np.array([imu[t] for t in range(times[0], times[-1]+1, 5000000)])
        print('scans, IMUs, elevation and floor, IMU mean, std:', len(times), len(samples),
              values.mean(0), samples.mean(0), samples.std(0), flush=True)
        assert np.all(np.diff(times) == 100000000)
        np.testing.assert_allclose(values[:, 0], -52, atol=.02)
        np.testing.assert_allclose(values[:, 1], 7, atol=.02)
        np.testing.assert_allclose(values[:, 2], -.50, atol=.025)
        np.testing.assert_allclose(samples.mean(0), [0, 0, 9.81, 0, 0, 0], atol=.004)
        np.testing.assert_allclose(samples.std(0), [.00980665]*3+[.000785398]*3, rtol=.20)
    finally:
        if process.poll() is None:
            # Launch forwards SIGINT to each managed process.
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=25)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
