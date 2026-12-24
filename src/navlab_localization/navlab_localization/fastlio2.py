"""Ericsii FAST_LIO_ROS2 binding for Gazebo snapshots with co-located IMU."""
import ctypes as ct
from pathlib import Path

from ament_index_python.packages import get_package_prefix
import numpy as np

from .snapshot import outputs, xyz_array


class FastLioAdapter:
    def __init__(self, voxel):
        lib = ct.CDLL(str(Path(get_package_prefix('navlab_localization')) / 'lib/libnavlab_fastlio.so'))
        lib.fastlio_init.argtypes = [ct.c_double]
        lib.fastlio_error.restype = ct.c_char_p
        lib.fastlio_scan.argtypes = [
            np.ctypeslib.ndpointer(dtype=np.float32, ndim=2, flags='C_CONTIGUOUS'),
            ct.c_int, ct.c_int64,
            np.ctypeslib.ndpointer(dtype=np.float64, ndim=2, flags='C_CONTIGUOUS'),
            ct.c_int, np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags='C_CONTIGUOUS')]
        if lib.fastlio_init(voxel) < 0:
            raise RuntimeError(lib.fastlio_error().decode())
        self.lib = lib

    def process(self, msg, imu):
        xyz = xyz_array(msg)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        samples = np.asarray([(t-stamp, *values) for t, values in imu], dtype=np.float64).reshape(-1, 7)
        if not np.isfinite(samples).all() or not 0 < len(xyz) <= 2**31-1:
            raise ValueError('Invalid scan or IMU sample')
        pose = np.empty(7, dtype=np.float64)
        count = self.lib.fastlio_scan(xyz, len(xyz), stamp, samples, len(samples), pose)
        if count < 0:
            raise RuntimeError(self.lib.fastlio_error().decode())
        if not count:
            return None
        return outputs(msg, pose, xyz, count)

    def close(self):
        # Filter and ikd-Tree are process-scoped, as in the upstream ROS node.
        pass
