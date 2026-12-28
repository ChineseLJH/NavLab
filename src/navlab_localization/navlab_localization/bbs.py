"""Single-scan, gravity-aligned global initialization using the 3D-BBS CPU core."""
from contextlib import ExitStack, contextmanager
import ctypes as ct
from dataclasses import replace
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from navlab_mapping.catalog import check, resolve_map
from navlab_mapping.saved import read_map
from .registration import Localizer, Match, Registration, _pose, _xyz


def bbs_settings(path=None):
    path = Path(path) if path else Path(get_package_share_directory('navlab_localization')) / 'config/bbs.yaml'
    values = yaml.safe_load(path.read_text())
    ints = {'threads', 'timeout_ms', 'depth', 'min_points', 'max_points'}
    keys = ints | {'resolution_m', 'radius_m', 'min_score', 'max_refine_m', 'max_refine_deg'}
    if not isinstance(values, dict) or values.keys() != keys:
        raise ValueError(f'Invalid 3D-BBS keys in {path}')
    for k, v in values.items():
        if type(v) not in (int, float) or not 0 < v < float('inf'):
            raise ValueError(f'Invalid 3D-BBS {k}')
        if k in ints and (type(v) != int or v > 2**31-1):
            raise ValueError(f'Invalid 3D-BBS integer {k}')
    if (not 3 <= values['min_points'] <= values['max_points'] or values['min_score'] >= 1
            or values['depth'] > 16 or values['threads'] > 256
            or not 1 < values['radius_m'] / values['resolution_m'] < 5000
            or values['max_refine_deg'] > 180):
        raise ValueError('Invalid 3D-BBS search limits')
    return values


def _library():
    lib = ct.CDLL(str(Path(get_package_prefix('navlab_localization')) / 'lib/libnavlab_bbs.so'))
    xyz = np.ctypeslib.ndpointer(dtype=np.float32, ndim=2, flags='C_CONTIGUOUS')
    result = np.ctypeslib.ndpointer(dtype=np.float64, shape=(5,), flags='C_CONTIGUOUS')
    lib.bbs_init.argtypes = [xyz, ct.c_int, ct.c_double, ct.c_int, ct.c_int, ct.c_int, ct.c_double]
    lib.bbs_init.restype = ct.c_void_p
    lib.bbs_search.argtypes = [ct.c_void_p, xyz, ct.c_int, result]
    lib.bbs_search.restype = ct.c_int
    lib.bbs_error.restype = ct.c_char_p
    lib.bbs_close.argtypes = [ct.c_void_p]
    lib.bbs_close.restype = None
    return lib


class BBS:
    def __init__(self, target, config=None):
        cfg = self.options = bbs_settings(config)
        self._lib = _library()
        xyz = _xyz(target)
        self._handle = self._lib.bbs_init(xyz, len(xyz), cfg['resolution_m'], cfg['depth'],
                                          cfg['threads'], cfg['timeout_ms'], cfg['min_score'])
        if not self._handle:
            raise RuntimeError(self._lib.bbs_error().decode())

    def close(self):
        if self._handle:
            self._lib.bbs_close(self._handle)
            self._handle = None

    def initialize(self, registration, odom, scan):
        if not self._handle:
            raise RuntimeError('3D-BBS index is closed')
        start = time.monotonic_ns()
        cfg = self.options
        scan = _xyz(scan)
        # Retain only gravity tilt. Neither odometry translation nor heading seeds the search.
        _, pitch, roll = Rotation.from_quat(odom[3:]).as_euler('ZYX')
        tilt = Rotation.from_euler('YX', [pitch, roll])
        leveled = np.ascontiguousarray(tilt.apply(scan), dtype=np.float32)
        nearby = leveled[np.sum(leveled**2, axis=1) <= cfg['radius_m']**2]
        cells = np.floor(nearby / cfg['resolution_m']).astype(np.int32)
        _, indices = np.unique(cells.view('V12').reshape(-1), return_index=True)
        if len(indices) > cfg['max_points']:
            indices = np.random.default_rng(73).choice(indices, cfg['max_points'], replace=False)
        points = nearby[indices]
        result = np.empty(5)
        if len(points) < cfg['min_points']:
            code = 3
        else:
            code = self._lib.bbs_search(self._handle, points, len(points), result)
        search_ms = (time.monotonic_ns() - start) / 1e6
        if code < 0:
            raise RuntimeError(self._lib.bbs_error().decode())
        if code:
            status = {1: 'bbs_timeout', 2: 'bbs_no_match', 3: 'insufficient_points'}[code]
            return Match(status, None, 0, None, None, search_ms, search_ms)
        rotation = Rotation.from_euler('z', result[3]) * tilt
        guess = _pose(np.r_[result[:3], rotation.as_quat()])
        match = registration.align(scan, guess)
        if match.accepted:
            shift = np.linalg.norm(match.map_body[:3] - guess[:3])
            turn = (rotation.inv() * Rotation.from_quat(match.map_body[3:])).magnitude()
            if shift > cfg['max_refine_m'] or np.degrees(turn) > cfg['max_refine_deg']:
                match = replace(match, status='bbs_inconsistent', map_body=None)
        return replace(match, elapsed_ms=(time.monotonic_ns() - start) / 1e6,
                       bbs_ms=search_ms, bbs_score=float(result[4]))


@contextmanager
def localizer_from_map(method, ref, config=None, initial=None, bbs_config=None):
    """Share the verified map between global search and the local registration adapter."""
    folder = resolve_map(ref)
    info = check(folder)
    target = read_map(folder)
    with ExitStack() as stack:
        adapter = stack.enter_context(Registration(method, target, config))
        adapter.map_id = info['id']
        search = None
        if initial is None:
            search = BBS(target, bbs_config)
            stack.callback(search.close)
        del target
        yield Localizer(adapter, initial, search)
