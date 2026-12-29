"""Causal replay and a full-map control at identical viewpoints on building_full_04."""
import argparse
from collections import deque
import ctypes as ct
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from full_map import MAP, MAP_HASH, horizontal
from navlab_mapping.catalog import check, digest
from navlab_mapping.offline import read_tum
from navlab_mapping.recorder import transform, xyz
from navlab_mapping.saved import read_map
from navlab_perception.terrain import analyze

# Scoring only. X limits, Y of first edge, ascent sign and first tread Z in world.
GATES = {'12': (6.672, 8.802, 5.571, -1, .095), '23': (20.63, 23.002, -3.449, 1, 1.595),
         '34': (20.64, 23.002, -3.464, 1, 3.07)}
WINDOWS = {'flat': (22, 32), '12': (82, 93), '23': (151, 163), '34': (210, 221)}


def rotation(pose):
    front = transform(np.eye(3), [0., 0., 0., *pose[3:]])[0, :2]
    c, s = front / np.linalg.norm(front)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def local(world, pose):
    p = (world - pose[:3]) @ rotation(pose)
    return np.ascontiguousarray(p[(abs(p[:, 1]) <= 3.) & (p[:, 0] >= -1.) & (p[:, 0] <= 6.)
                                  & (p[:, 2] >= -2.5) & (p[:, 2] <= 1.5)], np.float32)


class Upstream:
    def __init__(self, path, adapted):
        self.lib = ct.CDLL(str(path.resolve()))
        self.lib.create_detector.argtypes = [ct.c_int]
        self.lib.create_detector.restype = ct.c_void_p
        self.lib.release_detector.argtypes = [ct.c_void_p]
        self.lib.release_detector.restype = None
        self.lib.detect.argtypes = [ct.c_void_p, np.ctypeslib.ndpointer(np.float32, 2, flags='C_CONTIGUOUS'),
                                    ct.c_int, np.ctypeslib.ndpointer(np.float64, 2, flags='C_CONTIGUOUS'), ct.c_int]
        self.handle = self.lib.create_detector(adapted)
        if not self.handle:
            raise RuntimeError('Detector initialization failed')

    def __call__(self, p):
        centers = np.empty((256, 3))
        if p.shape[1:] != (3,):
            raise ValueError('Expected XYZ')
        n = self.lib.detect(self.handle, p, len(p), centers, len(centers))
        if n < 0 or not np.isfinite(centers[:n]).all():
            raise ValueError('Invalid upstream result')
        return [centers[:n]] if n else []

    def close(self):
        self.lib.release_detector(self.handle)


def navlab(p):
    p = p[(p[:, 2] >= -1.2) & (p[:, 2] <= .70)]
    if not len(p):
        return []
    # Match the map voxel size. Keep the first observation in each local voxel.
    idx = np.floor(p.astype(float) / .05).astype(int)
    idx -= idx.min(0)
    _, keep = np.unique(np.ravel_multi_index(idx.T, idx.max(0)+1), return_index=True)
    q = np.ascontiguousarray(p[keep])
    mask = horizontal(q) & (q[:, 2] < -.10)
    _, flights = analyze(q, mask)
    return [np.asarray(c['centers_m']) for c in flights]


def evaluate(flights, truth, name):
    in_world = [f @ rotation(truth).T + truth[:3] for f in flights]
    if name == 'flat':
        return None, False, in_world
    lo, hi, start, sign, base = GATES[name]
    def match(c):
        dist = sign * (c[:, 1] - start)
        ok = ((c[:, 0] >= lo-.15) & (c[:, 0] <= hi+.15) & (dist >= -.4) & (dist <= 9.8)
              & (abs(c[:, 2] - base - dist*.13636/.873) < .24))
        return ok.sum() >= 3 and np.ptp(dist[ok]) >= 1.1
    gap = (start - truth[1])*sign
    return float(gap), any(match(c) for c in in_world), in_world


def run(library, out):
    from navlab_mapping.snapshots import messages
    from sensor_msgs.msg import PointCloud2
    meta = check(MAP)
    bag = meta['source']['bag']
    if bag != 'bags/building_full_04' or meta['sha256']['map.pcd'] != MAP_HASH:
        raise ValueError('Expected 04 v001')
    stamps, poses = read_tum(MAP / 'frontend.tum')
    truth_path = Path(meta['source_run']) / 'ground_truth.tum'
    truth = dict(zip(*read_tum(truth_path)))
    detectors = {key: {'default': Upstream(library, False), 'adapted': Upstream(library, True),
                       'navlab': navlab} for key in ('one', 'ten', 'map')}
    points = read_map(MAP)
    out.mkdir(parents=True, exist_ok=False)
    history = deque(maxlen=10)
    rows = []
    previous = None
    for i, (stamp, msg) in enumerate(messages(bag, '/lidar/points', PointCloud2)):
        if stamp < stamps[0]:
            continue
        if stamp > 221_000_000_000:
            break
        if stamp != stamps[i-1] or stamp not in truth:
            raise ValueError(f'Unpaired 04 frame {stamp}')
        t = stamp / 1e9
        name = next((k for k, (a, b) in WINDOWS.items() if a - 1 <= t < b), None)
        if name is None:
            continue
        pose = poses[i-1]
        if name != previous:
            history.clear()
            previous = name
            start_pose = pose[:3]
            subset = points[np.all(abs(points - start_pose) < [21., 21., 8.], axis=1)]
            print('window', name, flush=True)
        if np.any(abs(pose[:3]-start_pose) > [14., 14., 5.]):
            raise ValueError('Map subset too small')
        world = transform(xyz(msg), pose)
        # Discard only points outside any possible oriented crop, with motion margin.
        history.append((stamp, world[np.sum((world-pose[:3])**2,axis=1) < 10.**2]))
        if t < WINDOWS[name][0]:
            continue
        if len(history) != 10 or stamp-history[0][0] != 900_000_000:
            raise ValueError('Incomplete 10 Hz history')
        for mode, cloud in [('one', history[-1][1]), ('ten', np.vstack([v for _, v in history])),
                            ('map', subset)]:
            p = local(cloud, pose)
            for tag, detector in detectors[mode].items():
                tic = perf_counter()
                flights = detector(p)
                ms = (perf_counter()-tic)*1000
                gap, matched, centers = evaluate(flights, truth[stamp], name)
                rows.append(dict(name=name, t=t, mode=mode, method=tag, gap=gap, match=bool(matched),
                                 sensor_x=float(truth[stamp][0]),
                                 ms=ms, world=[c.tolist() for c in centers]))
    for group in detectors.values():
        for tag in ['default', 'adapted']:
            group[tag].close()
    if len(rows) != sum(b-a for a,b in WINDOWS.values())*10*9:
        raise ValueError('Missing trials')
    (out / 'measurements.json').write_text(json.dumps(rows, allow_nan=False))
    (out / 'input.json').write_text(json.dumps(dict(files=meta['sha256'], truth=digest(truth_path),
        library=digest(library), windows=WINDOWS, bag=bag, numpy=np.__version__), indent=2)+'\n')
    print('done',len(rows))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('library', type=Path)
    parser.add_argument('out', type=Path)
    run(**vars(parser.parse_args()))
