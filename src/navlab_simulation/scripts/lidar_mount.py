#!/usr/bin/env python3
"""Rotate native Gazebo returns into the simulated IMU/body axes once."""
import argparse
import math

DEFAULT_PITCH = 180


def add_mount(parser, default=DEFAULT_PITCH, *, upright=False):
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--inverted', dest='pitch_deg', action='store_const', const=180,
                       help='Mount upside down (180 degrees about body +Y)')
    angles = (0, 30, 45, 90, 180) if upright else (30, 45, 90, 180)
    group.add_argument('--pitch-deg', type=int, choices=angles,
                       help=f'Rotation about body +Y in degrees (default {default})')
    parser.set_defaults(pitch_deg=default)


def coefficients(pitch_deg):
    # Exact permutations at right angles also avoid multiplying invalid ranges by zero.
    if pitch_deg == 0:
        return 1., 0.
    if pitch_deg == 90:
        return 0., 1.
    if pitch_deg == 180:
        return -1., 0.
    if pitch_deg not in (30, 45):
        raise ValueError('Unexpected mounting angle')
    theta = math.radians(pitch_deg)
    return math.cos(theta), math.sin(theta)


def to_body(msg, pitch_deg=DEFAULT_PITCH):
    import numpy as np
    from sensor_msgs.msg import PointField

    if msg.header.frame_id != 'forward_sensor' or msg.is_bigendian:
        raise ValueError('Unexpected scan frame or byte order')
    fields = {f.name: f.offset for f in msg.fields if f.datatype == PointField.FLOAT32}

    def axis(name):
        return np.ndarray((msg.height, msg.width), '<f4', buffer=msg.data,
                          offset=fields[name], strides=(msg.row_step, msg.point_step))

    x, z = axis('x'), axis('z')
    if pitch_deg == 180:  # Ry(pi), sensor top points down
        x *= -1
        z *= -1
    elif pitch_deg == 90:
        x[:], z[:] = z.copy(), -x
    elif pitch_deg != 0:
        c, s = coefficients(pitch_deg)
        # Gazebo uses infinities for missing returns. inf - inf stays nonfinite
        # and is rejected by the same range filter as the original return.
        with np.errstate(invalid='ignore'):
            x[:], z[:] = c*x + s*z, -s*x + c*z
    msg.header.frame_id = 'lidar_link'
    return msg


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import PointCloud2

    parser = argparse.ArgumentParser(description=__doc__)
    add_mount(parser, upright=True)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node('lidar_mount')
    pub = node.create_publisher(PointCloud2, '/lidar/points', 10)
    node.create_subscription(PointCloud2, '/forward/points',
                             lambda msg: pub.publish(to_body(msg, args.pitch_deg)), 10)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
