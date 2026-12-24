"""KISS-ICP adapter for the simulated sensor coincident with base_link."""
import ctypes as ct
from pathlib import Path

from ament_index_python.packages import get_package_prefix
import numpy as np
from .snapshot import outputs, xyz_array


class KissAdapter:
    def __init__(self, voxel_size):
        lib = ct.CDLL(str(Path(get_package_prefix('navlab_localization')) /
                          'lib/libnavlab_kiss.so'))
        lib.kiss_create.argtypes = [ct.c_double]
        lib.kiss_create.restype = ct.c_void_p
        lib.kiss_register.argtypes = [
            ct.c_void_p, np.ctypeslib.ndpointer(dtype=np.float32, ndim=2, flags='C_CONTIGUOUS'),
            ct.c_int, np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags='C_CONTIGUOUS')]
        lib.kiss_register.restype = ct.c_int
        lib.kiss_error.restype = ct.c_char_p
        lib.kiss_destroy.argtypes = [ct.c_void_p]
        lib.kiss_destroy.restype = None
        self.lib = lib
        self.handle = lib.kiss_create(voxel_size)
        if not self.handle:
            raise RuntimeError(lib.kiss_error().decode())

    def close(self):
        if self.handle:
            self.lib.kiss_destroy(self.handle)
            self.handle = None

    def process(self, msg, imu=None):
        xyz = xyz_array(msg)
        if not self.handle or not 0 < len(xyz) <= 2**31 - 1:
            raise ValueError('Invalid input or closed adapter')
        pose = np.empty(7, dtype=np.float64)
        count = self.lib.kiss_register(self.handle, xyz, len(xyz), pose)
        if count < 0:
            raise RuntimeError(self.lib.kiss_error().decode())

        return outputs(msg, pose, xyz, count)
