"""Run in a sourced workspace on an unused ROS domain. No GPU or building needed."""
from pathlib import Path
import os
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


def run_world(profile, world, check):
    prefix = Path(get_package_prefix('navlab_simulation'))
    share = prefix / 'share/navlab_simulation'
    env = dict(os.environ, GZ_PARTITION=f'imu_{os.getpid()}_{profile}',
               GZ_SIM_SYSTEM_PLUGIN_PATH=str(prefix/'lib'),
               GZ_SIM_RESOURCE_PATH=str(share/'models'), NAVLAB_IMU_PROFILE=profile)
    node = rclpy.create_node('test_imu')
    samples = []

    def receive(msg):
        assert msg.header.frame_id == 'lidar_link'
        s, a, w = msg.header.stamp, msg.linear_acceleration, msg.angular_velocity
        samples.append([s.sec*10**9+s.nanosec, a.x, a.y, a.z, w.x, w.y, w.z])

    qos = QoSProfile(depth=512, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Imu, "/lidar/imu", receive, qos)
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    processes = []
    try:
        for cmd in [['gz', 'sim', '-s', '-r', str(world)],
                    ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args',
                     '-p', 'config_file:='+str(share/'config/bridge.yaml')]]:
            processes.append(subprocess.Popen(cmd, env=env, start_new_session=True))

        def collect(count, x=0., y=0., z=0., yaw=0., pitch=0., roll=0., send=True):
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z = x, y, z, yaw
            msg.angular.x, msg.angular.y = roll, pitch
            start = len(samples)
            deadline = time.monotonic()+15
            while len(samples) < start+count:
                if time.monotonic() > deadline:
                    raise TimeoutError('Missing IMU samples')
                if send and (len(samples)-start) % 10 == 0:
                    pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=.05)
            return np.array(samples[start:])[:, 1:]

        collect(100)
        samples.clear()
        check(profile, collect, samples, node, env)
    finally:
        for p in processes:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        node.destroy_node()


def check_imu(profile, collect, samples, node, env):
    rest = collect(800)
    sigma = rest.std(axis=0)
    print(profile, 'sigma', sigma, flush=True)
    if profile == 'mid360':
        np.testing.assert_allclose(sigma, [.00980665]*3+[.000785398]*3, rtol=.15)
        assert np.max(abs(np.corrcoef(rest.T)-np.eye(6))) < .18
    else:
        np.testing.assert_allclose(rest.mean(0), [0, 0, 9.81, 0, 0, 0], atol=1e-6)
        assert sigma.max() < 1e-6
    previous = np.zeros(3)
    for v in [(0.2, -0.1, 0.15), (0., 0., -0.15), (0., 0., 0.)]:
        block = collect(180, *v)
        dv = (block[:, :3]-[0, 0, 9.81]).sum(0)*.005
        print('velocity change', dv, flush=True)
        np.testing.assert_allclose(dv, v-previous, atol=.005)
        previous = np.array(v)
    turn = collect(260, x=.4, yaw=.5)[160:]
    np.testing.assert_allclose(turn[:, 5].mean(), .5, atol=.002)
    np.testing.assert_allclose(turn[:, 1].mean(), .2, atol=.01)
    assert np.all(np.diff(np.array(samples)[:, 0]) == 5000000)
    print(profile, 'passed', flush=True)


def run(check, profiles):
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/'imu.sdf'
        path.write_text('''<sdf version="1.9"><world name="imu_test">
            <gravity>0 0 -9.81</gravity>
            <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
            <include><uri>model://lidar_platform</uri></include></world></sdf>''')
        rclpy.init()
        for profile in profiles:
            run_world(profile, path, check)
        rclpy.shutdown()


if __name__ == '__main__':
    run(check_imu, ('ideal', 'mid360'))
