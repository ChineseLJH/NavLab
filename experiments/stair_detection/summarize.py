"""Count early detections and stability without credit for post-entry hits."""
import json
from itertools import groupby
from pathlib import Path
import sys

import numpy as np


def stats(rows):
    if any(round(b['t']-a['t'], 4) != .1 for a,b in zip(rows, rows[1:])):
        raise ValueError('Nonconsecutive scans')
    # Approaching from the side can put the robot beyond the extended edge
    # before the approach begins. Count only crossings in the ascent direction.
    crossings = [i for i in range(1, len(rows)) if rows[i-1]['gap'] > 0 >= rows[i]['gap']]
    if len(crossings) != 1:
        raise ValueError('Expected exactly one approach')
    before, after = rows[:crossings[0]], rows[crossings[0]:]
    groups = [list(g) for k,g in groupby(before, key=lambda r:r['match']) if k]
    stable = next((g[2] for g in groups if len(g)>=3), None)
    entry = after[0]['t']
    return dict(pre_frames=len(before), pre_matches=sum(r['match'] for r in before),
                post_frames=len(after), post_matches=sum(r['match'] for r in after),
                unmatched=sum(bool(r['world']) and not r['match'] for r in rows),
                first_match_s=groups[0][0]['t'] if groups else None,
                longest_pre_run=max([len(g) for g in groups], default=0),
                entry_s=entry, stable_s=stable['t'] if stable else None,
                lead_s=round(entry-stable['t'], 2) if stable else None,
                gap_m=round(stable['gap'], 3) if stable else None)


def summarize(rows):
    summary = {}
    # Older runs include the retired NavLab classifier as a third baseline.
    methods = ['default', 'adapted']
    if any(r['method'] == 'navlab' for r in rows):
        methods.append('navlab')
    for method in methods:
        summary[method] = {}
        for mode in ('one', 'ten', 'map'):
            cases = [r for r in rows if r['mode']==mode and r['method']==method]
            times = [r['ms'] for r in cases]
            controls = [r for r in cases if r['name']=='flat']
            info = dict(calls=len(cases), control_frames=len(controls),
                        control_alerts=sum(bool(r['world']) for r in controls),
                        p50_ms=round(float(np.median(times)), 3),
                        p95_ms=round(float(np.percentile(times, 95)), 3))
            for name in ('12','23','34'):
                info[name] = stats([r for r in cases if r['name']==name])
            summary[method][mode] = info
    return summary


if __name__ == '__main__':
    root = Path(sys.argv[1])
    results = summarize(json.loads((root / 'measurements.json').read_text()))
    print(json.dumps(results, indent=2))
