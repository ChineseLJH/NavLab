"""Shared C binding for snapshot-based lidar-inertial frontends."""
import ctypes as ct
from pathlib import Path

from ament_index_python.packages import get_package_prefix
import numpy as np

from .frontends import FRONTENDS
from .snapshot import outputs, xyz_array


class LioAdapter:
    def __init__(self, name, voxel):
        prefix = FRONTENDS[name].prefix
        lib = ct.CDLL(str(Path(get_package_prefix('navlab_localization')) / f'lib/libnavlab_{prefix}.so'))
        init = getattr(lib, prefix + '_init')
        self.scan = getattr(lib, prefix + '_scan')
        self.error = getattr(lib, prefix + '_error')
        init.argtypes = [ct.c_double]
        self.error.restype = ct.c_char_p
        self.scan.argtypes = [
            np.ctypeslib.ndpointer(dtype=np.float32, ndim=2, flags='C_CONTIGUOUS'),
            ct.c_int, ct.c_int64,
            np.ctypeslib.ndpointer(dtype=np.float64, ndim=2, flags='C_CONTIGUOUS'),
            ct.c_int, np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags='C_CONTIGUOUS')]
        if init(voxel) < 0:
            raise RuntimeError(self.error().decode())
        self.lib = lib
        self.release = getattr(lib, prefix + "_close", None)

    def process(self, msg, imu):
        xyz = xyz_array(msg)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        samples = np.asarray([(t-stamp, *values) for t, values in imu], dtype=np.float64).reshape(-1, 7)
        if not np.isfinite(samples).all() or not 0 < len(xyz) <= 2**31-1:
            raise ValueError('Invalid scan or IMU sample')
        pose = np.empty(7, dtype=np.float64)
        count = self.scan(xyz, len(xyz), stamp, samples, len(samples), pose)
        if count < 0:
            raise RuntimeError(self.error().decode())
        if not count:
            return None
        return outputs(msg, pose, xyz, count)

    def close(self):
        if self.release is not None:
            self.release.restype = None
            self.release()
