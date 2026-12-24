"""Closed-loop checks against actual Gazebo poses, with the stock motion limits."""
import subprocess
import time

from nav_msgs.msg import Odometry
import numpy as np

from check_imu import run


def check_motion(profile, collect, samples, node, env):
    truth = []

    def receive(msg):
        t, p, q = msg.header.stamp, msg.pose.pose.position, msg.pose.pose.orientation
        pitch = np.arcsin(2 * (q.w*q.y - q.z*q.x))
        truth.append([t.sec*10**9 + t.nanosec, p.x, p.y, p.z, pitch])

    def control(request):
        response = subprocess.check_output([
            'gz', 'service', '-s', '/world/imu_test/control', '--reqtype', 'gz.msgs.WorldControl',
            '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', request], env=env)
        assert b'true' in response, response

    node.create_subscription(Odometry, '/ground_truth/odom', receive, 100)
    close = np.testing.assert_allclose
    rest = collect(100)
    close(rest.mean(0), [0, 0, 9.81, 0, 0, 0], atol=1e-7)
    start = len(samples)
    ramp = collect(480, x=2.)
    close(ramp[10:395, 0], .6, atol=1e-6)
    close(ramp[-50:, 0], 0., atol=1e-6)
    control('pause: true')
    time.sleep(.65)  # longer than the timeout in wall time
    control('pause: false')
    close(collect(80, x=2.)[:, 0], 0., atol=1e-6)
    stop = collect(480)
    close(stop[10:395, 0], -.6, atol=1e-6)
    close(stop[-50:, 0], 0., atol=1e-6)
    # Compare integrated specific force to interval velocities from independent
    # 50 Hz positions. Two 5 ms position differences center a(t) at t-5 ms.
    imu = np.array(samples[start:])
    gt = np.array(truth)
    assert np.all(np.diff(gt[:, 0]) == 20000000)
    v = np.diff(gt[:, 1]) / .02
    t = gt[1:, 0] - 10000000
    errors = {}
    for lag in (0, 5000000, 10000000):
        integrated = np.interp(t, imu[:, 0]-lag, np.cumsum(imu[:, 1])*.005-imu[:, 1]*.0025)
        errors[lag] = float(abs(integrated-v).max())
    print('peak dv error (m/s) by delay (ns)', errors, flush=True)
    assert errors[5000000] < .002 and errors[5000000] < errors[0]
    close(v.max(), 1.2, atol=1e-6)
    assert np.min(np.diff(v[:v.argmax()])) > -1e-6
    assert np.max(np.diff(v[v.argmax():])) < 1e-6

    # A small change should occupy the command period, without a short burst
    # at maximum acceleration followed by a long coast.
    small = collect(60, x=.015)
    close(small[:, 0].sum()*.005, .015, atol=.0003)
    assert np.count_nonzero(small[:, 0] > .20) >= 8
    assert small[:, 0].max() < .4
    collect(60)

    diagonal = collect(260, x=.3, y=.4, z=.2)
    close(np.linalg.norm(diagonal[10:160, :3]-[0, 0, 9.81], axis=1), .6, atol=1e-6)
    coast = collect(350, send=False)
    close(coast[:70, :3].mean(0), [0, 0, 9.81], atol=1e-6)
    close((coast[:, :3]-[0, 0, 9.81]).sum(0)*.005, [-.3, -.4, -.2], atol=.001)
    close(np.ptp(np.array(truth[-8:])[:, 1:4], axis=0), 0., atol=1e-7)

    spin = collect(220, yaw=2.)
    close(spin[-40:, 5], 1., atol=1e-6)
    close(spin[:, :3].mean(0), [0, 0, 9.81], atol=1e-7)
    turn = collect(320, x=.4, yaw=.5)
    close(turn[-80:, :].mean(0), [0, .2, 9.81, 0, 0, .5], atol=.001)
    collect(220)
    tilt = collect(340, pitch=.7)
    p = np.deg2rad(20)
    close(truth[-1][4], p, atol=1e-5)
    close(tilt[:, 4].sum()*.005, p, atol=.001)
    measured = truth[-1][4]
    close(tilt[-40:].mean(0), [-9.81*np.sin(measured), 0, 9.81*np.cos(measured), 0, 0, 0], atol=1e-5)
    collect(430, pitch=-.7)
    close(truth[-1][4], -p, atol=1e-5)
    collect(180, roll=.35, yaw=.3, pitch=.2)
    assert max(abs(row[4]) for row in truth) <= p + 1e-5
    data = np.array(samples)
    assert np.all(np.diff(data[:, 0]) == 5000000), np.unique(np.diff(data[:, 0]), return_counts=True)
    alpha = np.linalg.norm(np.diff(data[:, 4:], axis=0), axis=1)/.005
    print('peak angular acceleration', alpha.max(), flush=True)
    assert alpha.max() <= 1.501
    control('reset: {all: true}')
    after = collect(200, send=False)
    assert samples[-1][0] < data[-1, 0]
    close(after[-50:].mean(0), [0, 0, 9.81, 0, 0, 0], atol=1e-6)
    close(truth[-1][1:], 0., atol=1e-6)
    print('motion checks passed', flush=True)


if __name__ == '__main__':
    run(check_motion, ('ideal',))
