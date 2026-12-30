"""Trace v001 PCT path heights back to the exact XYZ, scan and sensor origin."""
from pathlib import Path
import sys
import csv

import numpy as np
from scipy.spatial.transform import Rotation

from audit import FLIGHTS, read_map
from navlab_mapping.recorder import transform
from navlab_mapping.saved import read_xyz


def sources(folder, grid, destination):
    poses = np.loadtxt(folder/'frontend.tum')
    truth = np.loadtxt(folder/'ground_truth.tum')
    truth = truth[np.searchsorted(truth[:,0],poses[:,0])]
    np.testing.assert_array_equal(poses[:,0],truth[:,0])
    truth[:,1:4] -= [-26,6,.7]
    points = read_map(folder)
    ground = np.load(grid/'front_trace.npz')['z']
    center = np.load(grid/'front.npz')['center']
    cells = {}
    for direction in ['up34', 'down43']:
        path = np.loadtxt(grid/'front'/(direction+'.csv'), delimiter=',', skiprows=1)
        cx, y0, dy, z0, n = FLIGHTS[2]
        for x, y, z in path:
            step = round((y-y0)/dy)
            if not (0 <= step < n and abs(x-cx)<.8 and abs(y-y0-step*dy)<.25):
                continue
            ix, iy = np.rint(([x,y]-center)/.1).astype(int) + np.array(ground.shape[1:])//2
            heights = ground[:,ix,iy]
            exact = np.unique(heights[np.isclose(heights.astype('f2').astype(float),z,atol=1e-6)])
            if len(exact) != 1:
                raise ValueError(f'Ambiguous path elevation at {x},{y}')
            ids = np.flatnonzero(points[:,2]==exact[0])
            p, = ids[np.linalg.norm(points[ids,:2]-[x,y], axis=1) < .1]
            if np.linalg.norm(points[p,:2]-[x,y]) > .1:
                raise ValueError('Point is outside path cell')
            cells.setdefault(points[p].tobytes(), []).append([direction, step+1, x,y,z])
    found = {}
    for row, ref in zip(poses,truth):
        t = round(row[0]*1e9)
        local = read_xyz(folder/'clouds'/f'{t}.pcd')
        cloud = transform(local,row[1:]).astype('<f4')
        mask = (abs(cloud[:,0]-47.8)<1) & (cloud[:,2]>2.1) & (cloud[:,2]<3.9)
        for key in set(cloud[mask].view('V12').ravel().tolist()).intersection(cells):
            if key in found:
                raise ValueError('Multiple source scans')
            index, = np.flatnonzero(np.all(cloud==np.frombuffer(key,dtype='<f4'),axis=1))
            true_point = Rotation.from_quat(ref[4:]).apply(local[index])+ref[1:4]
            found[key] = (row[0], row[3], ref[3], true_point[2])
    if len(found) != len(cells) or not found:
        raise ValueError('Incomplete trace')
    with destination.open('x') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['route','step','x','y','z','point_x','point_y','point_z','time_s','sensor_z',
                         'true_sensor_z','reprojected_z','dz_mm'])
        for key, rows in cells.items():
            for row in rows:
                dz = found[key][-1] - (z0 + (row[1]-1)*.13636)
                writer.writerow([*row,*np.frombuffer(key,dtype='<f4'),*found[key],round(dz*1000,2)])


if __name__ == '__main__':
    sources(*map(Path,sys.argv[1:]))
