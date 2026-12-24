"""XYZ snapshot and odometry contract for co-located simulated sensors."""
from nav_msgs.msg import Odometry
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField


def xyz_array(msg):
    if msg.header.frame_id != 'lidar_link':
        raise ValueError('Expected the simulated lidar_link coincident with base_link')
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == PointField.FLOAT32}
    if [offsets.get(axis) for axis in 'xyz'] != [0, 4, 8] or msg.point_step < 12:
        raise ValueError('Expected FLOAT32 XYZ at byte offsets 0, 4, 8')
    raw = np.ndarray((msg.height, msg.width, 3), dtype='>f4' if msg.is_bigendian else '<f4',
                     buffer=msg.data, strides=(msg.row_step, msg.point_step, 4))
    # The native binding filters in place. Never overwrite the original PointCloud2.
    xyz = raw.reshape(-1, 3).astype(np.float32, order='C', copy=True)
    return xyz


def outputs(msg, pose, xyz, count):
    odom = Odometry(child_frame_id='base_link')
    odom.header.stamp = msg.header.stamp
    odom.header.frame_id = 'odom'
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    p.x, p.y, p.z, q.x, q.y, q.z, q.w = pose.tolist()
    cloud = PointCloud2(height=1, width=count, point_step=12, row_step=count*12, is_dense=True)
    cloud.header.stamp = msg.header.stamp
    cloud.header.frame_id = odom.child_frame_id
    cloud.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                    for i, k in enumerate('xyz')]
    cloud.data = xyz[:count].astype('<f4', copy=False).tobytes()
    return odom, cloud
