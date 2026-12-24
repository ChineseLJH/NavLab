"""Per-process frame traces. Join by sensor stamp, time intervals on one monotonic host clock."""
import csv
import json
import os
from pathlib import Path
import resource
import time

import numpy as np


BUDGET_MS = 100.0  # 10 Hz Gazebo LiDAR


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Trace:
    def __init__(self, folder, name, columns):
        self.file = (Path(folder) / f'{name}_timing.csv').open('x', buffering=1)
        self.writer = csv.writer(self.file)
        self.writer.writerow(['stamp_ns', *columns, name+'_cpu_ns', name+'_rss_kib'])

    def record(self, stamp, *values):
        self.writer.writerow([stamp, *values, time.process_time_ns(),
                              resource.getrusage(resource.RUSAGE_SELF).ru_maxrss])


def stats(values, budget=BUDGET_MS):
    if not values:
        return {}
    a = np.array(values, dtype=float)
    return dict(count=len(a), mean_ms=float(a.mean()), p50_ms=float(np.percentile(a, 50)),
                p95_ms=float(np.percentile(a, 95)), p99_ms=float(np.percentile(a, 99)),
                max_ms=float(a.max()), over_budget=int((a > budget).sum()))


def summarize(folder, budget=BUDGET_MS):
    folder = Path(folder)
    rows = {}
    summary = {'budget_ms': budget}
    for stage, clock in [('source', 'sent_ns'), ('frontend', 'start_ns'), ('mapping', 'paired_ns')]:
        path = folder / f'{stage}_timing.csv'
        if not path.exists():
            continue
        with path.open() as f:
            entries = list(csv.DictReader(f))
        for entry in entries:
            rows.setdefault(int(entry['stamp_ns']), {}).update(entry)
        if entries:
            first, last = entries[0], entries[-1]
            span = int(last[clock]) - int(first[clock])
            cpu = int(last[stage+'_cpu_ns']) - int(first[stage+'_cpu_ns'])
            summary[stage] = dict(frames=len(entries), peak_rss_kib=int(last[stage+'_rss_kib']),
                                  cpu_percent=round(100*cpu/span, 2) if span > 0 else None)
    if not rows:
        return
    durations = {'dispatch_ms': ('sent_ns', 'arrival_ns'), 'imu_wait_ms': ('arrival_ns', 'start_ns'),
                 'frontend_ms': ('start_ns', 'done_ns'), 'mapping_ms': ('map_start_ns', 'paired_ns'),
                 'callback_to_map_ms': ('arrival_ns', 'paired_ns'), 'end_to_end_ms': ('sent_ns', 'paired_ns')}
    fields = ['stamp_ns', 'status', 'points', 'imu_samples', 'pending_scans', 'in_flight',
              'schedule_lag_ms', *durations]
    temp = folder / f'.timing-{os.getpid()}.csv'
    with temp.open('w') as f:
        writer = csv.DictWriter(f, fields, extrasaction='ignore')
        writer.writeheader()
        for stamp in sorted(rows):
            row = rows[stamp]
            for key, (a, b) in durations.items():
                if a in row and b in row:
                    row[key] = (int(row[b])-int(row[a]))/1e6
            if 'paired_ns' in row:
                row['status'] = 'paired'
            elif row.get('status') != 'initializing':
                row['status'] = 'unpaired' if 'start_ns' in row else 'not_processed'
            writer.writerow(row)
    temp.replace(folder/'timing.csv')
    summary['initializing'] = sum(r['status']=='initializing' for r in rows.values())
    summary['missing'] = sum(r['status'] in ('unpaired', 'not_processed') for r in rows.values())
    for key in durations:
        summary[key] = stats([r[key] for r in rows.values() if key in r and r['status'] != 'initializing'], budget)
    lag = [float(r['schedule_lag_ms']) for r in rows.values() if r.get('schedule_lag_ms')]
    if lag:
        summary['schedule_lag_ms'] = stats(lag, budget)
    for key in ('pending_scans', 'in_flight'):
        summary['max_'+key] = max(int(r.get(key, 0)) for r in rows.values())
    temp = folder / f'.performance-{os.getpid()}.json'
    temp.write_text(json.dumps(summary, indent=2)+'\n')
    temp.replace(folder/'performance.json')
