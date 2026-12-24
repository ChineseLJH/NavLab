// One FAST_LIO_ROS2 filter per frontend process. Gazebo lidar and IMU are co-located.
#include <array>
#include <omp.h>
#include <rclcpp/time.hpp>
#include <pcl/filters/voxel_grid.h>
#include <ikd-Tree/ikd_Tree.h>
#include "snapshot_imu.hpp"
#include "mapping_core.inc"

static thread_local std::string last_error;
extern "C" const char* fastlio_error() { return last_error.c_str(); }

extern "C" int fastlio_init(double leaf) {
    try {
        if (!(leaf > 0) || !std::isfinite(leaf)) throw std::invalid_argument("Invalid FAST-LIO voxel");
        DET_RANGE = 40.f;
        cube_len = 200.;
        extrinsic_est_en = false;
        filter_size_surf_min = filter_size_map_min = leaf;
        downSizeFilterSurf.setLeafSize(leaf, leaf, leaf);
        p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
        p_imu->set_gyr_cov(V3D::Constant(gyr_cov));
        p_imu->set_acc_cov(V3D::Constant(acc_cov));
        p_imu->set_gyr_bias_cov(V3D::Constant(b_gyr_cov));
        p_imu->set_acc_bias_cov(V3D::Constant(b_acc_cov));
        double eps[23];
        std::fill_n(eps, 23, 0.001);
        kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, 3, eps);
        return 0;
    } catch (const std::exception& e) { last_error = e.what(); return -1; }
}

// Zero means initialization, never substitute an identity pose for an absent estimate.
extern "C" int fastlio_scan(float* xyz, int size, int64_t stamp, const double* imu, int n, double* pose) {
    try {
        if (flg_first_scan) {
            flg_first_scan = false;
            first_lidar_time = p_imu->first_lidar_time = stamp * 1e-9;
            return 0;
        }
        if (!n) throw std::runtime_error("Missing IMU between scans");
        Measures.lidar_beg_time = Measures.lidar_end_time = stamp * 1e-9;
        Measures.imu.clear();
        for (int i = 0; i < n; ++i, imu += 7) {
            auto sample = std::make_shared<sensor_msgs::msg::Imu>();
            sample->header.stamp = rclcpp::Time(stamp + static_cast<int64_t>(imu[0]));
            auto &a = sample->linear_acceleration, &g = sample->angular_velocity;
            a.x = imu[1]; a.y = imu[2]; a.z = imu[3];
            g.x = imu[4]; g.y = imu[5]; g.z = imu[6];
            Measures.imu.push_back(sample);
        }
        auto& scan = *Measures.lidar;
        scan.clear();
        scan.reserve(size);
        for (int i = 0; i < size; ++i) {
            const float *v = xyz + 3*i;
            float r2 = v[0]*v[0]+v[1]*v[1]+v[2]*v[2];
            if (!(r2 > 0.01f && r2 <= 1600.f)) continue;
            PointType p{};
            p.x=v[0]; p.y=v[1]; p.z=v[2];
            if (scan.size() != static_cast<size_t>(i)) std::copy_n(v, 3, xyz + 3*scan.size());
            scan.push_back(p);
        }
        if (scan.empty()) throw std::runtime_error("Empty Gazebo scan after range filtering");
        feats_undistort->clear();
        p_imu->Process(Measures, kf, feats_undistort);
        if (feats_undistort->empty()) return 0;
        state_point = kf.get_x();
        pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
        flg_EKF_inited = Measures.lidar_beg_time - first_lidar_time >= INIT_TIME;
        lasermap_fov_segment();
        downSizeFilterSurf.setInputCloud(feats_undistort);
        downSizeFilterSurf.filter(*feats_down_body);
        feats_down_size = feats_down_body->size();
        if (feats_down_size < 6 || feats_down_size > 100000)
            throw std::runtime_error("FAST-LIO downsampled scan outside supported size");
        feats_down_world->resize(feats_down_size);
        if (!ikdtree.Root_Node) {
            ikdtree.set_downsample_param(filter_size_map_min);
            for (int i=0; i<feats_down_size; ++i)
                pointBodyToWorld(&feats_down_body->points[i], &feats_down_world->points[i]);
            ikdtree.Build(feats_down_world->points);
            return 0;
        }
        normvec->resize(feats_down_size);
        Nearest_Points.resize(feats_down_size);
        double solve = 0;
        kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve);
        state_point = kf.get_x();
        if (!state_point.pos.allFinite() || !state_point.rot.coeffs().allFinite())
            throw std::runtime_error("Non-finite FAST-LIO state");
        map_incremental();
        Eigen::Map<Eigen::Vector3d> translation(pose);
        Eigen::Map<Eigen::Vector4d> rotation(pose+3);
        translation = state_point.pos;
        rotation = state_point.rot.coeffs();
        return scan.size();
    } catch (const std::exception& e) { last_error = e.what(); return -1; }
}
