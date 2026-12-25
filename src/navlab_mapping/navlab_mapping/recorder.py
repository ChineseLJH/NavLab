"""Accumulate paired ROS point clouds and poses in a fixed frame."""
from array import array

import numpy as np


def xyz(msg):
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == 7}
    if [offsets.get(k) for k in 'xyz'] != [0, 4, 8]:
        raise ValueError('Expected FLOAT32 XYZ at offsets 0, 4, 8')
    if not msg.width or not msg.height:
        return np.empty((0, 3))
    points = np.ndarray((msg.height, msg.width, 3), dtype='>f4' if msg.is_bigendian else '<f4',
                        buffer=msg.data, strides=(msg.row_step, msg.point_step, 4))
    return points[np.isfinite(points).all(axis=2)]


def transform(points, pose):
    x, y, z, w = pose[3:]
    if not np.isfinite(pose).all() or not np.isclose(x*x+y*y+z*z+w*w, 1, atol=1e-4):
        raise ValueError('Invalid pose')
    rotation = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    return np.einsum('ij,kj->ki', rotation, points) + pose[:3]


def write_pcd(path, count, chunks):
    temp = path.with_suffix('.tmp')
    with temp.open('wb') as f:
        f.write(('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                 f'POINTS {count}\nDATA binary\n').encode())
        f.writelines(chunks)
    temp.replace(path)


class VoxelMap:
    def __init__(self, voxel):
        self.voxel = voxel
        self.grid = set()
        self.map_xyz = array('B')

    def insert(self, points):
        # Signed 21-bit indices per axis. Keep one measured point in each output voxel.
        cells = np.floor(points / self.voxel).astype(np.int64) + (1 << 20)
        if np.any((cells < 0) | (cells >= 1 << 21)):
            raise ValueError('Map exceeds voxel index range')
        keys = (cells[:, 0] << 42) | (cells[:, 1] << 21) | cells[:, 2]
        keys, idx = np.unique(keys, return_index=True)
        values = points[idx].astype('<f4').view('V12').reshape(-1)
        for key, value in zip(keys.tolist(), values.tolist()):
            if key not in self.grid:
                self.grid.add(key)
                self.map_xyz.frombytes(value)


class Recorder(VoxelMap):
    def __init__(self, folder, voxel, archive_stride=0):
        super().__init__(voxel)
        if archive_stride < 0:
            raise ValueError('archive_stride must be nonnegative')
        self.archive_stride = archive_stride
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=True)
        if archive_stride:
            (folder / 'clouds').mkdir()
        self.file = (folder / 'frontend.tum').open('x', buffering=1)
        self.poses, self.pending = {}, {}
        self.cloud_count = self.matched = 0
        self.last = [-1, -1]
        self.frames = None

    def receive(self, msg, is_cloud):
        stamp = msg.header.stamp
        t = stamp.sec * 10**9 + stamp.nanosec
        if t <= self.last[is_cloud]:
            raise ValueError('Repeated or reversed timestamp. Start a fresh run.')
        self.last[is_cloud] = t
        if is_cloud:
            self.cloud_count += 1
            if len(self.pending) >= 32:
                raise ValueError('No matching odometry for 32 frames. Check topics and timestamps.')
            self.pending[t] = msg
        else:
            frames = (msg.header.frame_id, msg.child_frame_id)
            if self.frames is not None and self.frames != frames:
                raise ValueError('Odometry frames changed')
            self.frames = frames
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            pose = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            self.poses[t] = pose
            self.file.write(f'{stamp.sec}.{stamp.nanosec:09d} ' + ' '.join(map(str, pose)) + '\n')
        if t not in self.poses or t not in self.pending:
            return
        cloud = self.pending.pop(t)
        if cloud.header.frame_id != self.frames[1]:
            raise ValueError('Cloud and odometry child frames differ.')
        body = xyz(cloud)
        self.insert(transform(body, self.poses[t]))
        if self.archive_stride and self.matched % self.archive_stride == 0:
            if not len(body):
                raise ValueError('Empty archive frame')
            write_pcd(self.folder / 'clouds' / f'{t}.pcd', len(body), [body.astype('<f4').tobytes()])
        self.matched += 1
        if self.matched == 1 or self.matched % 50 == 0:
            print(f'paired={self.matched} poses={len(self.poses)} points={len(self.grid)}', flush=True)

    def finish(self):
        self.file.close()
        summary = (f'frames={self.frames} voxel_m={self.voxel} poses={len(self.poses)} '
                   f'clouds={self.cloud_count} paired={self.matched} points={len(self.grid)}')
        print(summary, self.folder, flush=True)
        (self.folder / 'summary.txt').write_text(summary + '\n')
        if self.poses:
            path = np.asarray(list(self.poses.values()), dtype='<f4')[:, :3]
            write_pcd(self.folder / 'trajectory.pcd', len(path), [path.tobytes()])
        if self.grid:
            write_pcd(self.folder / 'map.pcd', len(self.grid), [self.map_xyz])
        if not self.grid or self.matched != len(self.poses) or self.matched != self.cloud_count:
            print('WARNING: empty or incomplete map. Check input and message counts.')
