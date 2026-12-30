"""Look for short IMU transients even when scan timestamps all match."""
from pathlib import Path
import sys

import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/navlab_mapping'))
from navlab_mapping.snapshots import messages


def peaks(bag):
    samples = []
    for t, msg in messages(bag, '/lidar/imu', Imu):
        a, w = msg.linear_acceleration, msg.angular_velocity
        samples.append([t, a.x, a.y, a.z, w.x, w.y, w.z])
    raw = np.array(samples)
    if not np.isfinite(raw).all():
        raise ValueError('Nonfinite IMU')
    truth = []
    for t, msg in messages(bag, '/ground_truth/odom', Odometry, 'odom'):
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        truth.append([t, q.x, q.y, q.z, q.w, p.x, p.y, p.z])
    truth = np.array(truth)
    ts = raw[:, 0]
    q = truth[:, 1:5]
    q *= np.r_[1, np.cumprod(np.sign((q[1:]*q[:-1]).sum(1)))][:, None]
    qi = np.column_stack([np.interp(ts, truth[:, 0], col) for col in q.T])
    qi /= np.linalg.norm(qi, axis=1)[:, None]
    x, y, z, w = qi.T
    gravity = 9.81*np.column_stack((2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)))
    linear = raw[:, 1:4]-gravity
    gyro = raw[:, 4:]
    print(bag, 'samples', len(raw), 'peak_abs_xyz', abs(raw[:, 1:]).max(0))
    print('peak_time_s', ts[abs(raw[:, 1:]).argmax(0)]/1e9)
    for name, vec in [('specific_force', raw[:, 1:4]), ('linear', linear), ('gyro', gyro),
                      ('change_acc', np.diff(raw[:, 1:4], axis=0)), ('change_gyro', np.diff(gyro, axis=0))]:
        size = np.linalg.norm(vec, axis=1)
        i = size.argmax()
        print(name, 'max', round(size[i], 7), 's', ts[i+len(ts)-len(vec)]/1e9)
    j = np.linalg.norm(linear, axis=1).argmax()
    k = np.clip(np.argmin(abs(truth[:, 0]-ts[j])), 1, len(truth)-2)
    acc = np.diff(truth[k-1:k+2, 5:], n=2, axis=0)/.02**2
    print('nearest truth s, accel norm', truth[k, 0]/1e9, np.linalg.norm(acc), flush=True)


if __name__ == '__main__':
    for name in sys.argv[1:]:
        peaks(Path(name))
