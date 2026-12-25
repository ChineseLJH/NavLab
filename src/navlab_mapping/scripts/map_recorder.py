#!/usr/bin/env python3
"""Pair estimates and scans, save the full voxel map, and optionally preview a subset."""
from array import array
import json
from pathlib import Path
import resource
import signal
import time

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from navlab_mapping.recorder import Recorder
from navlab_evaluation.performance import Trace, ns, stats


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('map_recorder')
    param = lambda name, default: node.declare_parameter(name, default).value
    folder = Path(param('folder', 'data/map'))
    source = param('source', 'bag')
    keep_view = param('keep_view', False)
    limit = param('frames', 0)
    voxel = param('map_voxel', 0.05)
    expected = param('expected', 0)
    rec = Recorder(folder, voxel, param('archive_stride', 0))
    trace = Trace(folder, 'mapping', ['map_start_ns', 'paired_ns'])
    warmup = set()
    meta = dict(source=source, mode=param('mode', 'offline'), bag=param('bag', ''), map_voxel=voxel, expected=expected,
                frontend=param('frontend', ''), extrinsic='identity: simulated lidar_link coincides with base_link')
    ack = node.create_publisher(Header, '/mapping/paired', 16) if source == 'bag' else None
    preview = node.create_publisher(PointCloud2, '/mapping/preview',
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    stopping = saved = False
    samples = []
    last_preview = 0.
    fields = None
    first = last = None

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    def show(final=False):
        nonlocal last_preview
        if not rec.grid:
            return
        step = 1 if final else (len(rec.grid) + 99999) // 100000
        xyz = np.frombuffer(rec.map_xyz, dtype='<f4').reshape(-1, 3)[::step]
        msg = PointCloud2(height=1, width=len(xyz), fields=fields, point_step=12,
                          row_step=len(xyz)*12, is_dense=True)
        msg.header.frame_id = rec.frames[0]
        msg.data = rec.map_xyz if final else array('B', xyz.tobytes())
        preview.publish(msg)
        last_preview = time.monotonic()

    def receive(msg, cloud):
        nonlocal first, last, fields
        if saved:
            return
        if cloud:
            fields = msg.fields
        before = rec.matched
        begin = time.monotonic_ns()
        start = begin/1e9
        if first is None:
            first = start
        rec.receive(msg, cloud)
        if rec.matched == before:
            return
        end = time.monotonic_ns()
        trace.record(ns(msg.header.stamp), begin, end)
        last = end/1e9
        samples.append((last - start)*1000)
        if ack is not None:
            ack.publish(msg.header)
        if last - last_preview >= 5 and preview.get_subscription_count():
            show()

    def initialize(header):
        stamp = ns(header.stamp)
        if saved or stamp in warmup:
            return
        warmup.add(stamp)
        if ack is not None:
            ack.publish(header)

    def save(status):
        nonlocal saved
        if saved:
            return
        trace.file.close()
        rec.finish()
        stamps = np.array(list(rec.poses), dtype=np.int64)
        if not rec.grid or rec.matched != len(stamps) or rec.matched != rec.cloud_count:
            status = 'incomplete'
        if status in ('complete', 'limited') and expected and rec.matched + len(warmup) != expected:
            status = 'incomplete'
        meta.update(archive_stride=rec.archive_stride, frames=rec.frames, status=status,
                    initializing=len(warmup), received=rec.cloud_count, paired=rec.matched, points=len(rec.grid),
                    poses=len(stamps), max_gap_s=float(np.diff(stamps).max()/1e9) if len(stamps)>1 else 0.,
                    peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        if samples:
            meta.update({'mapping_'+k:v for k,v in stats(samples).items()})
            meta['first_input_to_last_pair_s'] = last-first
        (folder / 'run.json').write_text(json.dumps(meta, indent=2) + '\n')
        saved = True
        if rclpy.ok() and not stopping and (keep_view or preview.get_subscription_count()):
            show(final=True)

    def finish(request, response):
        save('limited' if limit and rec.matched + len(warmup) == limit else 'complete')
        response.success = meta['status'] in ('complete', 'limited')
        response.message = f"{meta['status']}: {rec.matched} pairs saved to {folder}"
        return response

    node.create_subscription(Header, '/lio/initializing', initialize, 16)
    node.create_subscription(Odometry, '/lio/odom', lambda m: receive(m, False), 32)
    node.create_subscription(PointCloud2, '/lio/cloud_body', lambda m: receive(m, True), 16)
    if ack is not None:
        node.create_service(Trigger, '/mapping/finish', finish)
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if source == 'sim' and limit and rec.matched + len(warmup) >= limit:
                save('limited')
                break
    finally:
        save('interrupted' if stopping else 'failed')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
