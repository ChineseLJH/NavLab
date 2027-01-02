"""Independent XY audit for the BuildingFull outdoor trial. Never used by the controller."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from avoidance import GOAL, RADIUS
from grid import sample

ORIGIN_WORLD = np.array([-26., 6.])


def scene(model, out):
    if sha256(model.read_bytes()).hexdigest() != '9fbd782672d5a507cfb83a1723c03dcfbde79626ede4bc84f136db553c0a31ca':
        raise ValueError('Unexpected BuildingFull model')
    objects = {}
    for link in ET.parse(model).findall('.//link'):
        name = link.get('name')
        if 'crown' in name or link.find('collision') is None or not link.findtext('pose'):
            continue
        centre = np.fromstring(link.findtext('pose'), sep=' ')[:2] - ORIGIN_WORLD
        geom = link.find('collision/geometry')
        if geom.find('cylinder') is not None:
            size = [float(geom.findtext('cylinder/radius'))]
        else:
            size = (np.fromstring(geom.findtext('box/size'), sep=' ')[:2]/2).tolist()
        objects[name] = [*centre, *size]
    if (out/'crate.sdf').exists():
        assert 'true' in (out/'box.log').read_text()
        box = ET.parse(out/'crate.sdf').find('model')
        centre = np.fromstring(box.findtext('pose'), sep=' ')[:2] - ORIGIN_WORLD
        half = np.fromstring(box.findtext('link/collision/geometry/box/size'), sep=' ')[:2]/2
        objects['crate'] = [*centre, *half]
    return objects


def gap(points, obj):
    d = np.abs(points - obj[:2])
    if len(obj) == 3:
        return np.linalg.norm(d, axis=1) - obj[2] - RADIUS
    return np.linalg.norm(np.maximum(d - obj[2:], 0), axis=1) - RADIUS


def score(out, model):
    objects = scene(model, out)
    truth = np.loadtxt(out/'truth.csv', delimiter=',')
    control = np.loadtxt(out/'control.csv', delimiter=',', dtype=str)
    c = control[:, :-1].astype(float)
    assert np.all(np.diff(truth[:, 0]) == 20000000)
    assert np.all(np.diff(c[:, 0]) > 0)
    xy = truth[:, 1:3] - ORIGIN_WORLD
    assert np.linalg.norm(xy[0]) < .001 and np.allclose(truth[:, 3], .5)
    assert np.max(xy[:, 0]) < 20 and np.max(np.ptp(xy[-10:], axis=0)) < 1e-5
    measured = sample(xy)
    straight = sample([xy[0], GOAL])
    gaps = {key: float(gap(measured, obj).min()) for key, obj in objects.items()}
    nearest = min(gaps, key=gaps.get)
    closest = measured[np.argmin(gap(measured, objects[nearest]))]
    direct = [key for key, obj in objects.items() if key != 'crate' and gap(straight, obj).min() < 0]
    plans = json.loads((out/'plans.json').read_text())
    matches = np.loadtxt(out/'matches.csv', delimiter=',', dtype=str)
    time, index = np.unique(c[:, 1], return_index=True)
    ref = np.column_stack([np.interp(time, truth[:, 0], axis) for axis in xy.T])
    rmse = np.sqrt(np.mean(np.sum((ref - c[index, 2:4])**2, axis=1)))
    result = dict(goal=GOAL.tolist(), radius_m=RADIUS, direct_blockers=direct,
                  length_m=float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
                  duration_s=(c[-1, 0]-c[0, 0])/1e9, commands=len(c),
                  plans=len(plans), end=xy[-1].tolist(), error_m=float(np.linalg.norm(xy[-1]-GOAL)),
                  nearest=nearest, margin_m=gaps[nearest], closest_xy=closest.tolist(),
                  xy_rmse_m=float(rmse), matches=len(matches), accepted=int(sum(matches[:, 1]=='accepted')),
                  invalid_cycles=int(sum(c[:, -1]==0)), states=np.unique(control[:, -1]).tolist())
    if 'crate' in objects:
        request = int((out/'request_ns.txt').read_text())
        hits = np.loadtxt(out/'hits.csv', delimiter=',')
        crate = objects['crate']
        hit = hits[(np.abs(hits[:, 1:] - crate[:2]) < .82).all(axis=1)]
        assert len(hit) and hit[0, 0] > request and len(plans) >= 2
        result.update(crate_margin_m=gaps['crate'], request_s=(request-c[0, 0])/1e9,
                      first_return_s=(hit[0, 0]-c[0, 0])/1e9,
                      first_cells=int(sum(hit[:, 0] == hit[0, 0])),
                      replan_scan_s=(plans[1]['stamp']-c[0, 0])/1e9,
                      replan_command_s=(c[c[:, 11]==2, 0][0]-c[0, 0])/1e9,
                      initial_blocked=bool(gap(sample(np.array(plans[0]['xy'])), crate).min() < 0))
        assert result['initial_blocked'] and result['margin_m'] > .005
    print(json.dumps(result, indent=2))
    assert direct and gaps[nearest] > .005 and result['error_m'] < .2
    assert np.all(c[-10:, 5:8] == 0) and np.max(np.abs(c[-10:, 8:11])) < .001
    (out/'score.json').open('x').write(json.dumps(result, indent=2)+'\n')
    (out/'obstacles.json').open('x').write(json.dumps(objects, indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('model', type=Path)
    args = parser.parse_args()
    score(args.out, args.model)
