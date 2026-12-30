"""04 v2. Evaluate stair evidence only after the PCT runs, independently of planning."""
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from audit import FLIGHTS
from routes import ENTRANCE, F2, F3, F4, Pct


def sensor_angles(truth, stamps):
    t = np.loadtxt(truth)
    poses = t[np.searchsorted(t[:,0], stamps)]
    np.testing.assert_array_equal(poses[:,0], stamps)
    poses[:,1:4] -= [-26,6,.7]
    return poses[:,1:4], Rotation.from_quat(poses[:,4:]).inv()


def echoes(shots, stamps, origins, rotation, x, y, z):
    q = shots[(abs(shots[:,1]-y)<.25) & (abs(shots[:,2]-z)<.1)]
    idx = np.searchsorted(stamps, q[:,3].astype(float).round(1))
    below = origins[idx,2] < q[:,2]
    off = [x,y,z] - origins
    local = rotation.apply(off)
    angle = np.degrees(np.arctan2(local[:,2], np.hypot(*local[:,:2].T)))
    near = (off[:,2]<0) & (abs(off[:,0])<1.1) & (np.linalg.norm(off,axis=1)<5)
    return dict(returns=len(q), scans=len(np.unique(idx)), from_below=int(below.sum()),
                median_dz_mm=round(float(np.median(q[:,2]-z))*1000,1) if len(q) else None,
                local_frames=int(near.sum()), in_view=int(((angle>=-7)&(angle<=52)&near).sum()),
                max_angle_deg=round(float(angle[near].max()),2) if near.any() else None)


def cells(trace, region, z):
    # Compare as stored for routing. Deduplicate XY and choose the least raw cost.
    heights = trace['z'][region].astype('f2').astype(float)
    raw, final = [trace[k][region].astype('f2').astype(float) for k in ('raw', 'inflated')]
    valid = abs(heights-z)<.1
    best = np.where(valid, raw, np.inf).argmin(0)
    sel = (best, *np.indices(best.shape))
    grad = np.sqrt(trace['grad'][region][sel])
    blocked = valid.any(0) & (raw[sel]>20)
    clearance = (trace['ceiling'][region]-trace['z'][region])[sel]<.50
    empty = grad>1e5  # PCT fills unknown cells with -1e6 before differencing.
    high = (grad>.17) & ~empty
    return dict(observed=int(valid.any(0).sum()), before=int((valid & (raw<=20)).any(0).sum()),
                after=int((valid & (final<=20)).any(0).sum()),
                gap=int((blocked & clearance).sum()),
                unknown_neighbor=int((blocked & ~clearance & empty).sum()),
                high_neighbor=int((blocked & ~clearance & high).sum()),
                other=int((blocked & ~clearance & ~high & ~empty).sum()),
                min_cost=float(final[valid].min()) if valid.any() else None,
                spread_mm=round(float(np.ptp(np.percentile(heights[sel][valid.any(0)],[10,90])))*1000,1)
                if valid.any() else None)


def platform_spread(planners):
    results = []
    for pos in [ENTRANCE, F2, F3, F4]:
        windows = []
        for p in planners:
            x,y = np.rint((pos[:2]-p.center)/p.r).astype(int) + p.offset
            z = p.z[:,x-5:x+6,y-5:y+6]
            windows.append(np.where(abs(z-pos[2])<.20,z,-np.inf).max(0))
        i,j = np.where(np.isfinite(windows).all(0))
        design = np.stack([i,j,np.ones_like(i)],axis=1)
        row = dict(position=pos, cells=len(i))
        for label, h in zip(['front','hba'],windows):
            fit = design @ np.linalg.lstsq(design,h[i,j],rcond=None)[0]
            row[label+'_mm'] = float(1000*np.ptp(np.percentile(h[i,j]-fit,[10,90])))
        results.append(row)
    return results


def compare(work, out):
    # Nearest jointly valid XYs on 10 cm lattice around v1 endpoints. Keep original Z.
    positions = [ENTRANCE, (35.95,-10.25,.8), F3, (36.15,-10.65,3.78)]
    metrics = {}
    planners = []
    for folder, name in [('main','front'), ('full','hba')]:
        for suffix in ['', '_noinfl']:
            key = name+suffix
            p = Pct(work/folder/(key+'.npz'), work.parent/'astar.so')
            if not suffix:
                planners.append(p)
            idx = [p.select(t) for t in positions]
            if any(isinstance(v,str) for v in idx):
                raise ValueError(f'Unmatched shared endpoints: {idx}')
            info = metrics[key] = dict(endpoints=positions, z=[p.z[v] for v in idx],
                                       cost=[p.cost[v] for v in idx], paths={})
            for i,j in [(0,1),(1,2),(2,3),(3,2),(2,1),(1,0)]:
                path, _ = p.route(idx[i],idx[j])
                case = str(i+1)+str(j+1)
                row = info['paths'][case] = dict(status='no_path')
                if path is not None:
                    diff = np.diff(path,axis=0)
                    row.update(status='found', length_m=np.linalg.norm(diff,axis=1).sum(),
                               max_dz_m=abs(diff[:,2]).max())
                    np.savetxt(out/(key+case+'.csv'),path,delimiter=',',header='x,y,z',
                               fmt='%.7f',comments='')
    return metrics, platform_spread(planners)


def audit(work, out):
    out.mkdir(parents=True,exist_ok=False)
    shared, spread = compare(work, out)
    results = dict(shared=shared, platform_spread=spread, maps={})
    with np.load(work/'echoes.npz') as data:
        frames, points = data['frames'], data['shots']
    stamps = frames[:,0]/1e9
    truth, = work.glob('front/*/ground_truth.tum')
    origins, rotation = sensor_angles(truth, stamps)
    results.update(scans=len(stamps), min_angle_deg=float(frames[:,2].min()))
    names = ['front','baseline','hba']
    if (work/'main/sparse.json').exists():
        names.extend(['sparse','rtab','rtab_hba'])
    for name in names:
        folder = work/('full' if name in ('baseline','hba') else 'main')
        item = results['maps'][name] = json.loads((folder/(name+'.json')).read_text())
        for suffix in ['', '_noinfl']:
            routes = json.loads((folder/(name+suffix)/'results.json').read_text())
            item['cases'+suffix] = {k:v['status'] for k,v in routes.items()}
    for name in ['frontend','hba']:
        file, = work.glob('hba/*/'+name+'.tum')
        poses = np.loadtxt(file)
        ids = np.searchsorted(stamps,poses[:,0])
        np.testing.assert_array_equal(stamps[ids],poses[:,0])
        results[name+'_z_rmse_m'] = float(np.sqrt(np.mean((poses[:,3]-origins[ids,2])**2)))
    rows = []
    for folder, name in [('main','front'),('full','hba')]:
        with np.load(work/folder/(name+'_trace.npz')) as data:
            trace = dict(data)
        with np.load(work/folder/(name+'.npz')) as grid:
            x,y = [(np.arange(n)-n//2)*.1+c for n,c in zip(trace['z'].shape[1:], grid['center'])]
        for flight,(cx,y0,dy,z0,n) in zip(['12','23','34'],FLIGHTS):
            shots = points[abs(points[:,0]-cx)<.8]
            for i in range(n):
                cy,cz = y0+i*dy,z0+i*.13636
                region = np.ix_(np.arange(len(trace['z'])),abs(x-cx)<.8,abs(y-cy)<.25)
                stats = cells(trace,region,cz)
                assert stats['observed']-stats['before'] == sum(stats[k] for k in
                       ('gap','unknown_neighbor','high_neighbor','other'))
                rows.append(dict(map=name, flight=flight, step=i+1, x=cx,y=round(cy,3),z=round(cz,5),
                                 **echoes(shots,stamps,origins,rotation,cx,cy,cz), **stats))
    with (out/'stairs.csv').open('x') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    (out/'comparison.json').write_text(json.dumps(results,indent=2)+'\n')


if __name__ == '__main__':
    audit(*map(Path,sys.argv[1:]))
