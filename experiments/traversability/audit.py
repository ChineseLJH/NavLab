"""Score saved paths after planning. No simulation geometry is visible to the planners."""
import csv
import hashlib
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'navigation'))
from arches import inspect
from grid import check, read_map

# Approximate map-frame inset tread centers from the 04 reference, using the
# initial pose (-26,6,.70) only. These are observation probes, not waypoints.
FLIGHTS = [(33.7,-.8,-.873,-.605,10), (47.8,-9.06,.873,.895,11), (47.8,-9.08,.873,2.37,10)]


def cylinders(sdf):
    field = ET.parse(sdf).find(".//model[@name='flat_cylinder_field']")
    result = []
    for link in field.findall('link'):
        x,y = map(float,link.findtext('pose').split()[:2])
        radius = float(link.findtext('collision/geometry/cylinder/radius'))
        result.append((x+26,y-6,radius))
    if len(result) != 30:
        raise ValueError('Expected BuildingFull')
    return np.array(result)


def clearance(path, objects, radius=.30):
    a = path[:-1,:2]
    v = np.diff(path[:,:2],axis=0)
    offset = objects[None,:,:2]-a[:,None,:]
    t = (offset*v[:,None,:]).sum(2)/np.sum(v*v,axis=1)[:,None]
    gap = np.linalg.norm(offset-np.clip(t,0,1)[:,:,None]*v[:,None,:],axis=2)
    return float((gap-objects[:,2]-radius).min())


def probes(tomo, points):
    z = tomo['ground'].astype(float)
    cost = tomo['cost'].astype(float)
    x,y = [(np.arange(n)-n//2)*tomo['resolution']+c for n,c in zip(z.shape[1:],tomo['center'])]
    results = []
    for cx, y0, dy, z0, n in FLIGHTS:
        cloud = points[abs(points[:,0]-cx)<.8]
        for i in range(n):
            cy = y0+i*dy
            cz = z0+i*.13636
            region = np.ix_(np.arange(len(z)), abs(x-cx)<.8, abs(y-cy)<.25)
            present = abs(z[region]-cz)<.1
            raw = ((abs(cloud[:,1]-cy)<.25)&(abs(cloud[:,2]-cz)<.1)).sum()
            results.append(dict(x=cx,y=cy,z=cz,raw=int(raw), observed=int(present.any(0).sum()),
                                low_cost=int((present & (cost[region]<=20)).any(0).sum())))
    return results


def audit(root, out, sdf):
    folder = Path('maps/building_full/v001')
    meta = check(folder)
    if meta['sha256'] != json.loads((root/'tomograms/building.json').read_text())['sha256']:
        raise ValueError('Map mismatch')
    points = read_map(folder)
    objects = cylinders(sdf)
    out.mkdir(parents=True, exist_ok=False)
    result = dict(sha256=meta['sha256'], sdf_sha256=hashlib.sha256(sdf.read_bytes()).hexdigest(),
                  cylinders_m=objects.tolist(), radius_m=.30, outdoor={}, stairs={}, dfki={})
    with np.load(root/'tomograms/building.npz') as tomo:
        result['probes'] = probes(tomo,points)
    for path in sorted((root/'graphs').glob('*.txt')):
        a = np.loadtxt(path,usecols=range(5),ndmin=2)
        cause = np.loadtxt(str(path)+'.causes',dtype=int,ndmin=2)[:,1]
        stat = dict(log=path.with_suffix('.log').read_text().splitlines()[-1],
                    full=int((a[:,4]==1).sum()), partial=int((a[:,4]==8).sum()),
                    max_z_m=float(a[:,3].max()), causes=np.bincount(cause,minlength=7).tolist())
        if path.stem == 'dfki10':
            section = (abs(a[:,1]-33.7)<.8)&(abs(a[:,2]+.45)<.02)
            stat['first_step_causes'] = np.bincount(cause[section],minlength=7).tolist()
            stat['first_step_types'] = np.bincount(a[section,4].astype(int),minlength=9).tolist()
        result['dfki'][path.stem] = stat
    measures = []
    for p in sorted((root/'paths').glob('*/results.json')):
        name = p.parent.name
        for key,row in json.loads(p.read_text()).items():
            measures.append(dict(variant=name,case=key,**row))
            if row['status'] != 'found' or name not in ('building','dfki10','dfki15','dfki20'):
                continue
            source = p.parent/(key+'.csv')
            q = np.loadtxt(source,delimiter=',',skiprows=1)
            shutil.copyfile(source,out/(name+'_'+key+'.csv'))
            if key in ('arches','detour'):
                rec = dict(min_cylinder_gap_m=clearance(q,objects),
                           direct_gap_m=clearance(np.array([row['start'],row['goal']]),objects))
                if key=='arches':
                    rec['gate_y_m'] = [float(q[np.argmin(abs(q[:,0]-x)),1]) for x in (5,15,25)]
                    if name=='building':
                        rec['arches'] = [inspect(points,q[:,:2],x,.3)[2] for x in (5.,15.,25.)]
                result['outdoor'][name+'_'+key] = rec
            else:
                # Check each of the ten reference treads against the discrete path.
                errors = []
                for t in result['probes'][-10:]:
                    in_band = (abs(q[:,0]-t['x'])<.8)&(abs(q[:,1]-t['y'])<.25)
                    errors.append(float(abs(q[in_band,2]-t['z']).min()) if in_band.any() else None)
                result['stairs'][key] = errors
    with (out/'queries.csv').open('x') as f:
        w = csv.DictWriter(f,lineterminator='\n',fieldnames=['variant','case','start','goal','status','search_ms','count','length_m','max_dz_m'])
        w.writeheader()
        w.writerows(measures)
    result['pct'] = [json.loads(p.read_text()) for p in sorted((root/'tomograms').glob('*.json'))]
    (out/'audit.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__ == '__main__':
    audit(*map(Path,sys.argv[1:]))
