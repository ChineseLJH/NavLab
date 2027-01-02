"""Exercise the planar platform contract in BuildingFull on an unused ROS domain."""
import math
import os
import signal
import subprocess
import time

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String


def stamp(msg):
    t = msg.header.stamp
    return t.sec * 10**9 + t.nanosec


def check(node, process):
    feedback, truth, states = [], [], []

    def velocity(msg):
        assert msg.header.frame_id == 'base_link', msg.header
        v, w = msg.twist.linear, msg.twist.angular
        assert (v.z, w.x, w.y) == (0., 0., 0.)
        feedback.append((stamp(msg), v.x, v.y, w.z))

    def pose(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        truth.append((stamp(msg), p.x, p.y, p.z, 2 * math.atan2(q.z, q.w)))

    def wait(done, timeout=10):
        deadline = time.monotonic() + timeout
        while not done():
            if process.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f'No progress: {feedback[-1:]}, {states[-1:]}, {truth[-1:]}')
            rclpy.spin_once(node, timeout_sec=.05)

    node.create_subscription(TwistStamped, '/platform/applied_velocity', velocity, 50)
    node.create_subscription(String, '/platform/status', lambda msg: states.append(msg.data), 50)
    node.create_subscription(Odometry, '/ground_truth/odom', pose, 100)
    pub = node.create_publisher(TwistStamped, '/platform/cmd_vel', 1)
    legacy = node.create_publisher(Twist, '/cmd_vel', 1)
    wait(lambda: len(feedback) >= 10 and truth and states and pub.get_subscription_count()
         and legacy.get_subscription_count(), 80)
    for topic in ('/platform/cmd_vel', '/platform/applied_velocity', '/platform/status'):
        endpoints = (node.get_subscriptions_info_by_topic if topic == '/platform/cmd_vel'
                     else node.get_publishers_info_by_topic)(topic)
        assert len(endpoints) == 1, endpoints
        qos = endpoints[0].qos_profile
        assert qos.reliability == ReliabilityPolicy.RELIABLE and qos.durability == DurabilityPolicy.VOLATILE
        print(topic, qos.reliability.name, qos.durability.name, flush=True)

    def drive(seconds, x=0., y=0., yaw=0., z=0., frame='base_link', delay=0., send=True,
              repeat=False, direct=False):
        start = feedback[-1][0]
        next_send = start
        while feedback[-1][0] - start < round(seconds * 1e9):
            now = feedback[-1][0]
            if send and now >= next_send:
                msg = TwistStamped()
                msg.header.frame_id = frame
                t = (start if repeat else now) - round(delay * 1e9)
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t, 10**9)
                v, w = msg.twist.linear, msg.twist.angular
                v.x, v.y, v.z, w.z = x, y, z, yaw
                if direct:
                    legacy.publish(msg.twist)
                else:
                    pub.publish(msg)
                next_send += 50000000
            wait(lambda: feedback[-1][0] > now)
        end = feedback[-1][0]
        wait(lambda: truth[-1][0] >= end - 20000000)
        print('state, applied vx/vy/wz, pose x/y/z/yaw:', states[-1],
              np.round(feedback[-1][1:], 4), np.round(truth[-1][1:], 4), flush=True)

    close = np.testing.assert_allclose
    drive(.3, x=1., direct=True)
    assert states[-1] == 'waiting'
    close(feedback[-1][1:], 0.)
    origin = np.array(truth[-1][1:])
    drive(1., x=.3)
    assert states[-1] == 'active'
    close(feedback[-1][1:], [.3, 0., 0.], atol=.001)
    drive(.8)
    close(feedback[-1][1:], 0., atol=1e-6)
    forward = np.array(truth[-1][1:])
    close(forward - origin, [.3, 0., 0., 0.], atol=.025)

    drive(1., y=.3)
    close(feedback[-1][1:], [0., .3, 0.], atol=.001)
    last = feedback[-1][0]
    before_stop = truth[-1][2]
    drive(1.25, send=False)
    assert states[-1] == 'timeout'
    stopped = next((t - last) / 1e9 for t, _, y, _ in feedback if t > last and abs(y) < 1e-6)
    coast = truth[-1][2] - before_stop
    print('after stream stopped: seconds to rest, displacement (m)', stopped, coast, flush=True)
    assert .9 <= stopped <= 1.04 and .19 < coast < .24
    close(np.ptp(np.array(truth[-6:])[:, 1:], axis=0), 0., atol=1e-6)

    drive(1., yaw=2.)
    close(feedback[-1][1:], [0., 0., 1.], atol=.001)
    drive(.9)
    close(truth[-1][4] - origin[3], 1., atol=.045)
    drive(.9, x=.24)
    drive(.7, x=.3, frame='map')
    assert states[-1] == 'rejected'
    close(feedback[-1][1:], 0., atol=1e-6)
    # Forward after yaw must follow the body, not world X.
    dx, dy = np.array(truth[-1][1:3]) - [forward[0], before_stop + coast]
    close(math.atan2(dy, dx), truth[-1][4], atol=.01)
    for bad in (dict(z=.1), dict(delay=.6), dict(delay=-1.), dict(x=float('nan'))):
        drive(.15)
        assert states[-1] == 'active'
        drive(.2, **bad)
        assert states[-1] == 'rejected'
        close(feedback[-1][1:], 0., atol=1e-6)
    drive(.35, x=.1, repeat=True)
    assert states[-1] == 'active'
    close(feedback[-1][1:], [.1, 0., 0.], atol=.001)
    drive(.45, send=False)
    assert states[-1] == 'timeout'
    close(feedback[-1][1:], 0., atol=1e-6)
    drive(2.3, x=1.2, y=1.6)
    close(feedback[-1][1:], [.72, .96, 0.], atol=.001)
    drive(2.3)
    assert states[-1] == 'active'
    close(feedback[-1][1:], 0., atol=1e-6)
    close(np.ptp(np.array(truth)[:, 3]), 0., atol=1e-6)
    assert np.all(np.diff([row[0] for row in feedback]) == 20000000)
    print('platform checks passed', flush=True)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('check_platform')
    env = dict(os.environ, GZ_PARTITION=f'platform_{os.getpid()}')
    process = subprocess.Popen(['ros2', 'launch', 'navlab_simulation', 'simulation.launch.py',
                                'rviz:=false', 'headless:=true', 'control:=platform'],
                               env=env, start_new_session=True)
    try:
        check(node, process)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=25)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        node.destroy_node()
        rclpy.try_shutdown()
