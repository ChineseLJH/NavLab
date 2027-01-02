"""Compare explicit 3D endpoints in the 04 map, with no vertical or XY fallback."""
import ctypes as ct
import json
from pathlib import Path
import sys
import time

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

START = (.05, .05, -.67)
ENTRANCE = (33.05, .85, -.64)
F2 = (36.05, -10.35, .8)
F3 = (36.05, -10.35, 2.22)
F4 = (36.05, -10.35, 3.78)
CASES = dict(arches=(START, ENTRANCE), detour=(START, (28.05, -11.95, -.67)),
             pillar=(START, (15.05, 1.05, -.67)), unknown=(START, (41.05, -5.95, -.67)),
             up12=(ENTRANCE, F2), up23=(F2, F3), up34=(F3, F4),
             up14=(START, F4), down41=(F4, START), same_xy=(F2, F4),
             down43=(F4,F3), down32=(F3,F2), down21=(F2,ENTRANCE))


class PctGrid:
    """Shared ground, gateway and body constraints without loading a solver."""

    def __init__(self, path, limit=20, close_stairs=False, *, body=None, cloud=None):
        with np.load(path) as data:
            self.r = float(data['resolution'])
            self.center = data['center']
            self.z = data['ground'].astype(float)
            self.cost = data['cost'].astype(float)
        self.offset = np.array(self.z.shape[1:])//2
        self.limit = limit
        # No return is unknown. Explicitly block it before gateway construction.
        self.cost[~np.isfinite(self.z)] = 50
        if close_stairs:
            x,y = [(np.arange(n)-n//2)*self.r+c for n,c in zip(self.z.shape[1:],self.center)]
            wall = (abs(x[:,None]-47.8)<1.5) & (abs(y[None,:]+5)<.25)
            self.cost[:,wall] = 50
        diff = np.diff(self.cost, axis=0)
        same = abs(np.diff(self.z, axis=0)) < .1
        self.gates = np.zeros_like(self.cost)
        self.gates[:-1][same & (diff < -8)] = 2
        self.gates[1:][same & (diff > 8)] = -2
        if close_stairs:
            self.gates[:,wall] = 0
        self.body = body
        if (body is None) != (cloud is None):
            raise ValueError('Body and aligned point cloud must be supplied together')
        if body is not None:
            from scipy.spatial import cKDTree
            from footprint import node_mask
            self.blocked = node_mask(self, cloud, body)
            self.cost[self.blocked] = self.limit + 1
            # A high cost alone still permits gateway traversal in upstream PCT.
            self.gates[self.blocked] = 0
            self.tree = cKDTree(cloud)


class Pct(PctGrid):
    def __init__(self, path, lib, limit=20, close_stairs=False, *, body=None, cloud=None):
        super().__init__(path, limit, close_stairs, body=body, cloud=cloud)
        self.heights = np.nan_to_num(self.z, nan=-100.)
        self.search = ct.CDLL(str(lib.resolve())).search
        array = lambda dtype: np.ctypeslib.ndpointer(dtype, flags='C_CONTIGUOUS')
        self.search.argtypes = [ct.c_int]*3 + [ct.c_double]*2 + [array(float)]*3 + [
            array(np.int32), array(np.int32), ct.c_int, ct.POINTER(ct.c_double)]
        self.search.restype = ct.c_int

    def select(self, point):
        x, y = np.rint((point[:2]-self.center)/self.r).astype(int)+self.offset
        if not (0 <= x < self.z.shape[1] and 0 <= y < self.z.shape[2]):
            return 'outside'
        candidates = np.where(abs(self.z[:,x,y]-point[2]) <= .10)[0]
        if not len(candidates):
            return 'missing'
        k = candidates[np.argmin(self.cost[candidates,x,y])]
        return (k,x,y) if self.cost[k,x,y] <= self.limit else 'blocked'

    def route(self, a, b):
        if self.body is not None and (self.blocked[a] or self.blocked[b]):
            return None, 0.
        k,x,y = a
        l,u,v = b
        # The C++ input swaps x/y. The returned columns are layer, x, y.
        ends = np.array([k,y,x,l,v,u], np.int32)
        buf = np.empty((self.cost.size,3), np.int32)
        ms = ct.c_double()
        n = self.search(*self.z.shape, self.r, self.limit, self.cost, self.heights,
                        self.gates, ends, buf, len(buf), ct.byref(ms))
        if n < 0:
            raise RuntimeError('Output overflow')
        if not n:
            return None, ms.value
        idx = np.vstack([a,buf[:n]])
        z = self.z[tuple(idx.T)]
        if not np.isfinite(z).all() or tuple(idx[-1,1:]) != (u,v) or abs(z[-1]-self.z[b]) > .10:
            raise ValueError('Invalid path')
        path = np.c_[(idx[:,1:]-self.offset)*self.r+self.center,z]
        if self.body is not None:
            from footprint import sweep
            if self.blocked[tuple(idx.T)].any():
                raise ValueError('A* entered a forbidden cell')
            if np.any(sweep(path, self.tree, self.body, self.body.reach) <= self.body.reach):
                return None, ms.value
        return path, ms.value


class Dfki:
    def __init__(self, path, resolution):
        rows = np.loadtxt(path, usecols=range(5), ndmin=2)
        self.xyz = rows[:,1:4]
        self.valid = rows[:,4] == 1  # full TRAVERSABLE only
        self.r = resolution
        if not np.array_equal(rows[:,0], np.arange(len(rows))):
            raise ValueError('Nonsequential graph')
        edges = []
        with path.open() as f:
            for i,line in enumerate(f):
                if self.valid[i]:
                    edges.extend((i,j) for j in map(int,line.split()[5:]) if self.valid[j])
        a,b = np.asarray(edges, dtype=int).reshape(-1,2).T
        lengths = np.linalg.norm(self.xyz[a]-self.xyz[b],axis=1)
        self.graph = csr_matrix((lengths,(a,b)), shape=(len(rows),)*2)

    def select(self, point):
        d = abs(self.xyz-point)
        ids = np.where((d[:,0] <= self.r/2+1e-6) & (d[:,1] <= self.r/2+1e-6) & (d[:,2] <= .1))[0]
        if not len(ids):
            return 'missing'
        i = ids[np.argmin(np.linalg.norm(d[ids],axis=1))]
        return i if self.valid[i] else 'blocked'

    def route(self, a, b):
        start = time.perf_counter()
        dist, prev = dijkstra(self.graph, indices=a, return_predecessors=True)
        ms = (time.perf_counter()-start)*1e3
        if not np.isfinite(dist[b]):
            return None, ms
        ids = [b]
        while ids[-1] != a:
            ids.append(prev[ids[-1]])
        return self.xyz[ids[::-1]], ms


def run(planner, out):
    out.mkdir(parents=True, exist_ok=False)
    result = {}
    for key,(start,goal) in CASES.items():
        a,b = map(planner.select,(start,goal))
        row = result[key] = dict(start=start, goal=goal)
        if isinstance(a,str) or isinstance(b,str):
            row['status'] = 'start_'+a if isinstance(a,str) else 'goal_'+b
            continue
        path, ms = planner.route(a,b)
        row.update(status='no_path', search_ms=ms)
        if path is not None:
            dif = np.diff(path,axis=0)
            row.update(status='found', count=len(path), length_m=np.linalg.norm(dif,axis=1).sum(),
                       max_dz_m=abs(dif[:,2]).max())
            np.savetxt(out/(key+'.csv'),path,delimiter=',',header='x,y,z',fmt='%.7f',comments='')
    print(out.name, [v['status'] for v in result.values()],flush=True)
    (out/'results.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__ == '__main__':
    root, maps, out = map(Path,sys.argv[1:])
    out.mkdir(parents=True,exist_ok=False)
    for name,r in [('dfki10',.10),('dfki15',.15),('dfki20',.20),('dfkistep',.10),
                   ('dfki2f',.10),('dfki3f',.10),('dfki4f',.10)]:
        run(Dfki(root/'graphs'/(name+'.txt'),r),out/name)
    for path in sorted(maps.glob('*.npz')):
        run(Pct(path,root/'astar.so'),out/path.stem)
    run(Pct(maps/'building.npz',root/'astar.so',close_stairs=True),out/'closed')
