"""Local registration and global correction tracking. Poses are xyz, xyzw in metres."""
import ctypes as ct
from dataclasses import dataclass
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from navlab_mapping.catalog import check, resolve_map
from navlab_mapping.saved import read_map


_COMMON = {'threads', 'voxel_m', 'max_iterations'}
_GICP = _COMMON | {'neighbors', 'min_inliers', 'max_distance_m', 'translation_eps_m', 'rotation_eps_rad'}
METHODS = {'gicp': _GICP, 'vgicp': _GICP | {'resolution_m'},
           'ndt': _COMMON | {'resolution_m', 'step_size', 'transformation_eps'}}
IDENTITY = (0., 0., 0., 0., 0., 0., 1.)
_STATUS = ('accepted', 'insufficient_points', 'not_converged', 'no_support', 'invalid_solution')


class _Options(ct.Structure):
    _fields_ = [(k, ct.c_int) for k in ('threads', 'max_iterations', 'neighbors', 'min_inliers')] + [
        (k, ct.c_double) for k in ('voxel_m', 'resolution_m', 'max_distance_m', 'translation_eps_m',
                                   'rotation_eps_rad', 'step_size', 'transformation_eps')]


class _Stats(ct.Structure):
    _fields_ = [('iterations', ct.c_int), ('inliers', ct.c_int), ('score', ct.c_double)]


def settings(method, path=None):
    if method not in METHODS:
        raise ValueError(f'Unknown method {method}, expected one of {list(METHODS)}')
    path = Path(path) if path else Path(get_package_share_directory('navlab_localization')) / 'config/registration.yaml'
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or not all(isinstance(config.get(k), dict) for k in ('common', method)):
        raise ValueError(f'Expected common and {method} sections in {path}')
    values = {**config['common'], **config[method]}
    diff = values.keys() ^ METHODS[method]
    if diff:
        raise ValueError(f'Missing or unexpected parameters for {method}: {sorted(diff)}')
    for key, value in values.items():
        if type(value) not in (int, float) or not 0 < value < float('inf'):
            raise ValueError(f'Expected a positive numeric {key}')
        if dict(_Options._fields_)[key] == ct.c_int and (type(value) != int or value > 2**31-1):
            raise ValueError(f'Invalid integer {key}')
    if values.get('min_inliers', 3) < 3 or values.get('neighbors', 3) < 3:
        raise ValueError('min_inliers and neighbors must be at least 3')
    return values


def _library():
    lib = ct.CDLL(str(Path(get_package_prefix('navlab_localization')) / 'lib/libnavlab_registration.so'))
    points = np.ctypeslib.ndpointer(dtype=np.float32, ndim=2, flags='C_CONTIGUOUS')
    pose = np.ctypeslib.ndpointer(dtype=np.float64, shape=(7,), flags='C_CONTIGUOUS')
    lib.registration_error.restype = ct.c_char_p
    lib.registration_init.argtypes = [ct.c_char_p, ct.POINTER(_Options), points, ct.c_int]
    lib.registration_init.restype = ct.c_void_p
    lib.registration_align.argtypes = [ct.c_void_p, points, ct.c_int, pose, pose, ct.POINTER(_Stats)]
    lib.registration_align.restype = ct.c_int
    lib.registration_close.argtypes = [ct.c_void_p]
    lib.registration_close.restype = None
    return lib


def _xyz(values):
    xyz = np.ascontiguousarray(values, dtype=np.float32)
    if (xyz.ndim != 2 or xyz.shape[1] != 3 or not 0 < len(xyz) <= 2**31-1
            or not np.isfinite(xyz).all()):
        raise ValueError('Expected nonempty finite Nx3 XYZ')
    return xyz


def _pose(values):
    pose = np.array(values, dtype=np.float64, copy=True)
    if pose.shape != (7,) or not np.isfinite(pose).all() or abs(np.linalg.norm(pose[3:])-1) > 1e-4:
        raise ValueError('Expected finite xyz and unit xyzw')
    pose[3:] /= np.linalg.norm(pose[3:])
    return pose


def compose(a, b):
    rotation = Rotation.from_quat(a[3:])
    return np.concatenate((a[:3] + rotation.apply(b[:3]), (rotation * Rotation.from_quat(b[3:])).as_quat()))


def inverse(pose):
    rotation = Rotation.from_quat(pose[3:]).inv()
    return np.concatenate((rotation.apply(-pose[:3]), rotation.as_quat()))


@dataclass(frozen=True)
class Match:
    status: str
    map_body: np.ndarray | None
    iterations: int
    inliers: int | None
    score: float | None
    elapsed_ms: float
    bbs_ms: float | None = None
    bbs_score: float | None = None

    @property
    def accepted(self):
        return self.status == 'accepted'


class Registration:
    """One target index per instance. Calls must be serial. Close after use."""
    def __init__(self, method, target, config=None):
        self.options = settings(method, config)
        self.map_id = None
        target = _xyz(target)
        if len(target) < self.options.get('neighbors', 3):
            raise ValueError('Insufficient map points')
        self._lib = _library()
        self._handle = self._lib.registration_init(method.encode(), ct.byref(_Options(**self.options)),
                                                   target, len(target))
        if not self._handle:
            raise RuntimeError(self._lib.registration_error().decode())

    @classmethod
    def from_map(cls, method, ref, config=None):
        folder = resolve_map(ref)
        info = check(folder)
        adapter = cls(method, read_map(folder), config)
        adapter.map_id = info['id']
        return adapter

    def align(self, scan, map_body_guess):
        if not self._handle:
            raise RuntimeError('Registration is closed')
        start = time.monotonic_ns()
        xyz = _xyz(scan)
        result = np.empty(7)
        stats = _Stats(0, -1, float('nan'))
        code = self._lib.registration_align(self._handle, xyz, len(xyz), _pose(map_body_guess),
                                            result, ct.byref(stats))
        if code < 0:
            raise RuntimeError(self._lib.registration_error().decode())
        return Match(_STATUS[code], result if code == 0 else None, stats.iterations,
                     stats.inliers if stats.inliers >= 0 else None,
                     stats.score if np.isfinite(stats.score) else None, (time.monotonic_ns()-start)/1e6)

    def close(self):
        if self._handle:
            self._lib.registration_close(self._handle)
            self._handle = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class Localizer:
    """Track map <- odom. Only an accepted update can move the correction."""
    def __init__(self, registration, initial_map_odom, search=None):
        if (initial_map_odom is None) == (search is None):
            raise ValueError('Provide either an initial correction or a global search')
        self.search = search
        self.registration = registration
        self.map_odom = None if initial_map_odom is None else _pose(initial_map_odom)
        self.last_stamp = None
        self.last_accepted = None

    def predict(self, odom_body):
        if self.map_odom is None:
            raise RuntimeError('Global pose not initialized')
        return compose(self.map_odom, _pose(odom_body))

    def update(self, stamp_ns, odom_body, scan):
        if (type(stamp_ns) != int or stamp_ns < 0
                or (self.last_stamp is not None and stamp_ns <= self.last_stamp)):
            raise ValueError('Expected increasing nonnegative timestamps in ns')
        odom = _pose(odom_body)
        if self.map_odom is None:
            match = self.search.initialize(self.registration, odom, scan)
        else:
            match = self.registration.align(scan, compose(self.map_odom, odom))
        if match.accepted:
            self.map_odom = compose(match.map_body, inverse(odom))
            self.last_accepted = stamp_ns
            if self.search is not None:
                self.search.close()
                self.search = None
        self.last_stamp = stamp_ns
        return match
