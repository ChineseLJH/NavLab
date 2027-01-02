"""Compare scored BuildingFull trials without feeding truth to the controllers."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from score_live import ORIGIN_WORLD


def cross_track(xy, path):
    """Shortest XY distance to any segment of the active polyline."""
    delta = np.diff(path, axis=0)
    rel = xy[:, None] - path[:-1]
    fraction = np.sum(rel * delta, axis=2) / np.maximum(np.sum(delta**2, axis=1), 1e-15)
    offset = rel - np.clip(fraction, 0., 1.)[:, :, None] * delta
    return np.linalg.norm(offset, axis=2).min(axis=1)


def rms(a):
    return float(np.sqrt(np.mean(a**2)))


def motion(out):
    result = json.loads((out/'score.json').read_text())
    result.update(json.loads((out/'settings.json').read_text()))
    truth = np.loadtxt(out/'truth.csv', delimiter=',')
    c = np.loadtxt(out/'control.csv', delimiter=',', dtype=str)[:, :-1].astype(float)
    timing = np.loadtxt(out/'timing.csv', delimiter=',')
    plans = json.loads((out/'plans.json').read_text())
    assert len(plans) == 2 and result['initial_blocked']
    assert np.all(np.diff(truth[:, 0]) == 20_000_000)
    # Constant 10 Hz truth samples, including the start from rest and the stop.
    start = np.searchsorted(truth[:, 0], c[0, 0]) - 1
    t = truth[start::5]
    xy = t[:, 1:3] - ORIGIN_WORLD
    speed = np.diff(xy, axis=0) * 10
    accel = np.diff(speed, axis=0) * 10
    jerk = np.diff(accel, axis=0) * 10
    yaw = np.unwrap(2 * np.arctan2(truth[:, 6], truth[:, 7]))
    active = c[np.maximum(0, np.searchsorted(c[:, 0], t[:, 0], side='right')-1), 11]
    errors = np.concatenate([cross_track(xy[active == i], np.asarray(p['xy']))
                             for i, p in enumerate(plans, start=1)])
    path = np.asarray(plans[-1]['xy'])
    heading = np.unwrap(np.arctan2(*np.diff(path, axis=0).T[::-1]))
    dt = np.diff(c[:, 0]) * 1e-9
    result.update(
        replan_pos=path[0].tolist(), path_peak_deg=float(np.rad2deg(np.abs(np.diff(heading)).max())),
        cross_track_rmse_m=rms(errors), yaw_total_deg=float(np.rad2deg(np.sum(abs(np.diff(yaw))))),
        xy_accel_rms_m_s2=rms(np.linalg.norm(accel, axis=1)),
        xy_jerk_rms_m_s3=rms(np.linalg.norm(jerk, axis=1)),
        control_mean_cpu_ms=float(np.mean(timing[:, 2])/1e6),
        control_p95_ms=float(np.percentile(timing[:, 1], 95)/1e6),
        control_max_ms=float(timing[:, 1].max()/1e6),
        max_cycle_ms=float(dt.max()*1000))
    for label, col in [('cmd', 7), ('applied', 10)]:
        alpha = np.abs(np.diff(c[:, col]) / dt)
        result[label] = dict(yaw_accel_peak_rad_s2=float(alpha.max()),
                             yaw_accel_rms_rad_s2=rms(alpha),
                             above_limit=int(np.count_nonzero(alpha > 1.5 + 1e-6)),
                             yaw_rate_variation_rad_s=float(np.sum(abs(np.diff(c[:, col])))))
    if (out/'plugins.json').exists():
        log = json.loads((out/'plugins.json').read_text())
        params = yaml.safe_load(log['params'])['trial']['ros__parameters']['follow']
        if result['mppi'] and 'TwirlingCritic' in params['critics']:
            result['twirling_weight'] = params['TwirlingCritic']['cost_weight']
        result.update(prepare_ms=[p['prepare_ns']/1e6 for p in log['plans']],
                      min_plan_gap_m=[p.get('gap') for p in log['plans']])
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    args = parser.parse_args()
    print(json.dumps({str(run.name): motion(run) for run in args.runs}, indent=2))
