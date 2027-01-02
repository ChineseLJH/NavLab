"""Project short, height-matched parts of a frozen PCT route into Nav2."""
from hashlib import sha256
import json
from pathlib import Path
import sys
import time

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from grid import sample
from plugins import limit, load_adapter
from navlab_mapping.saved import read_map

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'traversability'))
from footprint import Body, sweep
from routes import PctGrid

GRID_HASH = '20e85321125b49745f360aa379c4e53f9745f46a380a199d9ac4a111bcd3fa1b'


def measured_speed(previous, current):
    t, a = previous
    u, b = current
    dt = (u-t)*1e-9
    if not 0 < dt <= .25 or not np.isfinite([a, b]).all():
        return None
    r = Rotation.from_quat(b[3:]).inv()
    v = r.apply(b[:3]-a[:3])/dt
    w = (r*Rotation.from_quat(a[3:])).as_rotvec()
    return (v[0], v[1], -w[2]/dt)


def approach(vx, vy, distance):
    # Limit target speed before reaching the stop radius. The rig brakes over time.
    factor = min(1., .85*distance/max(np.hypot(vx, vy), 1e-9))
    return vx*factor, vy*factor


def load_grid(grid, cloud, body):
    if sha256(grid.read_bytes()).hexdigest() != GRID_HASH:
        raise ValueError('Unexpected PCT grid')
    p = PctGrid(grid, body=body, cloud=cloud)
    p.origin = p.center-(p.offset+.5)*p.r
    p.valid = ~p.blocked & ((p.cost <= p.limit) | (p.gates != 0))
    return p


def section_cost(p, section):
    """Per XY choose only support surfaces near the adjacent route's ground Z."""
    xy = np.indices(p.z.shape[1:]).reshape(2, -1).T
    coords = (xy-p.offset)*p.r+p.center
    distance, idx = cKDTree(section[:, :2]).query(coords, distance_upper_bound=2.)
    ok = np.isfinite(distance)
    i, j = xy[ok].T
    support = abs(p.z[:, i, j]-section[idx[ok], 2]) <= .17
    best = np.min(np.where(support & p.valid[:, i, j], p.cost[:, i, j], np.inf), axis=0)
    costs = np.full(p.z.shape[1:][::-1], 254, dtype=np.uint8)
    good = np.isfinite(best)
    costs[j[good], i[good]] = np.clip(3*best[good], 0, 120)
    return costs


def oriented(xy):
    dx, dy = np.gradient(xy, axis=0).T
    return np.column_stack((xy, np.arctan2(dy, dx)))


def tracking_cost(costs, resolution):
    """Give MPPI a gradient before the hard boundary, keeping all blocked cells."""
    if not np.any(costs >= 253):
        return costs.copy()
    distance = distance_transform_edt(costs < 253) * resolution
    penalty = np.clip(180 * (1. - distance / .30), 0., 180.)
    return np.maximum(costs, np.rint(penalty).astype(np.uint8))


def checked_smooth(raw, xy, p, costs, tree, body):
    if (xy.shape != raw[:, :2].shape or not np.isfinite(xy).all()
            or not np.allclose(xy[[0, -1]], raw[[0, -1], :2], atol=1e-6, rtol=0)):
        raise ValueError('Smoother lost endpoint or index correspondence')
    # A 2-D optimum may cut a stair corner. Back off toward the verified raw path.
    for blend in (1., .75, .5, .25, .125, .0625):
        path = raw.copy()
        path[:, :2] += blend*(xy-raw[:, :2])
        ij = np.floor((sample(path[:, :2])-p.origin)/p.r).astype(int)
        if (np.any(ij < 0) or np.any(ij >= costs.shape[::-1])
                or np.any(costs[ij[:, 1], ij[:, 0]] >= 253)):
            continue
        gap = sweep(path, tree, body).min()
        if gap > body.reach:
            return path, blend, float(gap)
    raise ValueError('No valid smoothed segment')


class TowerPlugins:
    def __init__(self, raw, height, folder, grid, out, *, mppi=True, legacy_costs=False):
        nav2_trial = load_adapter()
        self.module = nav2_trial
        body = Body()
        cloud = read_map(folder)
        if sha256((folder/'map.pcd').read_bytes()).hexdigest() != json.loads(
                (folder/'run.json').read_text())['sha256']['map.pcd']:
            raise ValueError('Unexpected point cloud')
        p = load_grid(grid, cloud, body)
        config = Path(__file__).with_name('nav2_trial')/'params.yaml'
        specs = (*p.z.shape[1:], p.r, *p.origin, body.radius)
        ground = raw-[0., 0., height]
        self.path = raw.copy()
        self.sections = []
        self.active = None
        self.timing = []
        self.mode = 'mppi' if mppi else 'lookahead'
        nav2_trial.init()
        smoother = nav2_trial.Trial(str(config), False, True, *specs)
        graded = mppi and not legacy_costs
        log = dict(controller=self.mode, grid_sha256=GRID_HASH, params=config.read_text(),
                   tracking_cost='boundary_v1' if graded else 'section', sections=[])
        for first in range(0, len(raw)-1, 90):
            last = min(first+90, len(raw)-1)
            region = ground[max(first-25, 0):last+36]
            costs = section_cost(p, region)
            smoother.update(costs)
            part = ground[first:last+1]
            xy = np.asarray(smoother.prepare(oriented(part[:, :2]), 0))
            path, blend, gap = checked_smooth(part, xy, p, costs, p.tree, body)
            self.path[first:last+1, :2] = path[:, :2]
            self.sections.append((first, last, tracking_cost(costs, p.r) if graded else costs))
            log['sections'].append(dict(first=first, last=last, blend=blend, gap_m=gap))
            print('smooth', first, last, blend, gap, flush=True)
        del smoother
        np.savetxt(out/'reference.csv', self.path, delimiter=',')
        (out/'plugins.json').write_text(json.dumps(log, indent=2, allow_nan=False))
        self.controller = nav2_trial.Trial(str(config), True, False, *specs) if mppi else None

    def command(self, pose, speed, stamp, tracker):
        start = time.perf_counter_ns()
        i = min(len(self.path)-2, np.searchsorted(tracker.s, tracker.progress, side='right')-1)
        section = i//90
        if self.controller is None:
            vx, vy, _, wz = tracker.lookahead(pose)
            vx, vy, wz = limit((vx, vy, wz))
        else:
            if section != self.active:
                first, last, costs = self.sections[section]
                self.controller.update(costs)
                self.controller.prepare(oriented(self.path[first:last+31, :2]), stamp)
                self.active = section
            yaw = Rotation.from_quat(pose[3:]).as_euler('ZYX')[0]
            vx, vy, wz = limit(self.controller.command((*pose[:2], yaw), speed, stamp))
        vx, vy = approach(vx, vy, max(tracker.s[-1]-tracker.progress,
                                   np.linalg.norm(self.path[-1, :2]-pose[:2])))
        # Direct-mode lift follows the height profile at the predicted arc position.
        ahead = tracker.progress+.4*np.hypot(vx, vy)
        dz = np.interp(ahead, tracker.s, self.path[:, 2])-pose[2]
        vz = np.clip(2.5*dz, -.35, .35)
        self.timing.append([stamp, time.perf_counter_ns()-start, section, *speed])
        return np.array([vx, vy, vz, wz])

    def close(self, out):
        np.savetxt(out/(self.mode+'.csv'), self.timing, delimiter=',', fmt='%s')
        del self.controller
        self.module.shutdown()
