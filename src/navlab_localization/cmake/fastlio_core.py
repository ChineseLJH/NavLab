"""Expose the pinned ROS2 port's algorithm in the build tree without its device driver or ROS main."""
from pathlib import Path
import sys

root, out = map(Path, sys.argv[1:])
out.mkdir(exist_ok=True, parents=True)
src = (root/'src/laserMapping.cpp').read_text()


def section(start, end):
    i = src.index(start)
    return src[i:src.index(end, i)]


# The upstream node defines the algorithm and process-wide filter in the same translation unit.
# Keep original notices, state, map functions and measurement model. Fail on incompatible changes.
core = ''.join([
    section('// This is an advanced', '#include <Python.h>'),
    section('#define INIT_TIME', 'nav_msgs::msg::Path path;'),
    section('shared_ptr<ImuProcess> p_imu', 'void SigHandle'),
    section('void pointBodyToWorld_ikfom', 'void standard_pcl_cbk'),
    section('void map_incremental()', 'PointCloudXYZI::Ptr pcl_wait_pub'),
    section('void h_share_model(', 'class LaserMappingNode'),
])
# Upstream writes by index after clear(). Make those elements live before writing them.
for cloud in ('laserCloudOri', 'corr_normvect'):
    core = core.replace(cloud+'->clear();', cloud+'->resize(feats_down_size);')
(out/'mapping_core.inc').write_text(core)

# Pose6D is only an intermediate value in the IMU integrator, never serialized here.
common = (root/'include/common_lib.h').read_text().replace('#include <fast_lio/msg/pose6_d.hpp>', '')
members = []
for line in (root/'msg/Pose6D.msg').read_text().splitlines():
    fields = line.partition('#')[0].split()
    if fields:
        kind, name = fields
        cpp = {'float64':'double', 'float64[3]':'std::array<double,3>', 'float64[9]':'std::array<double,9>'}[kind]
        members.append(f'{cpp} {name};')
common = common.replace('typedef fast_lio::msg::Pose6D Pose6D;', 'struct Pose6D { '+' '.join(members)+' };')
(out/'common_lib.h').write_text(common)
imu = (root/'src/IMU_Processing.hpp').read_text()
# A Gazebo GPU snapshot is already in the end-of-scan frame. Preserve IMU prediction,
# but do not sort or backwards-warp points using fictitious per-beam times.
for old, new in [
    ('sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);', ''),
    ('last_lidar_end_time_ = pcl_end_time;', 'last_lidar_end_time_ = pcl_end_time; return;'),
    ('fout_imu.open(DEBUG_FILE_DIR("imu.txt"),ios::out);', 'last_lidar_end_time_ = meas.lidar_end_time;'),
    ('V3D acc_s_last;', 'V3D acc_s_last = V3D::Zero();'),
]:
    if imu.count(old) != 1:
        raise ValueError(f'Check FAST_LIO_ROS2 compatibility: {old}')
    imu = imu.replace(old, new)
(out/'snapshot_imu.hpp').write_text(imu)
