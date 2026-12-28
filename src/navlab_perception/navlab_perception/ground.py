"""Read order-preserving ground labels on a checked NavLab map."""
import hashlib
import json

import numpy as np

from navlab_mapping.catalog import check
from navlab_mapping.saved import read_map


def load_ground(folder, archive, method):
    """Reconcile the ground benchmarks with the original map, never a filtered PCD."""
    if method not in ('view', 'pcl'):
        raise ValueError('Expected view or pcl')
    info = check(folder)
    report = json.loads((archive / 'summary.json').read_text())
    if 'schema' in report and (report['schema'] != 'navlab.ground.v1'
                               or report.get('method') != method or report.get('frame') != 'map'):
        raise ValueError('Incompatible ground archive')
    points = read_map(folder)
    if (report['files'] != info['sha256'] or report['map'] != info['id']
            or report['points'] != len(points)):
        raise ValueError('Ground labels are for a different map or trajectory')
    if method == 'pcl' and report.get('frames') != info['paired']:
        raise ValueError('Expected per-scan PCL labels, not a single map plane')
    if method == 'view' and not report.get('sources_sha256'):
        raise ValueError('Missing source index metadata')
    with np.load(archive / 'masks.npz', allow_pickle=False) as masks:
        labels = masks[method]
    source = report['results'][method]
    if (labels.shape != (len(points),) or labels.dtype != bool
            or source['ground'] != labels.sum()
            or hashlib.sha256(np.packbits(labels)).hexdigest() != source['mask_sha256']):
        raise ValueError('Invalid ground labels or order')
    provenance = dict(map=info['id'], files=info['sha256'], method=method,
                      schema=report.get('schema', 'legacy'), parameters=report.get('parameters'),
                      mask_sha256=source['mask_sha256'], points=len(points))
    return points, labels, provenance
