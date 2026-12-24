// DLIO snapshot adapter: synchronous scan-to-submap update, no ROS executor.
#include <queue>
#include <omp.h>
#include "dlio_core.inc"

using Cloud = pcl::PointCloud<PointType>;
static std::unique_ptr<dlio::OdomNode> odom;
static thread_local std::string last_error;

dlio::OdomNode::OdomNode(double leaf) {
    // Upstream cfg/params.yaml, with co-located sensors and Gazebo gravity.
    gravity_ = 9.81;
    imu_buffer_size_ = 5000;
    keyframe_thresh_dist_ = 1.;
    keyframe_thresh_rot_ = 45.;
    submap_knn_ = submap_kcv_ = submap_kcc_ = 10;
    crop_size_ = 1.;
    vf_res_ = leaf;
    gicp_k_correspondences_ = 16;
    gicp_max_corr_dist_ = 0.5;
    gicp_max_iter_ = 32;
    gicp_transformation_ep_ = gicp_rotation_ep_ = 0.01;
    gicp_init_lambda_factor_ = 1e-9;
    geo_Kp_ = 4.5;
    geo_Kv_ = 11.25;
    geo_Kq_ = 4.;
    geo_Kab_ = 2.25;
    geo_Kgb_ = geo_abias_max_ = geo_gbias_max_ = 1.;
    state.b.accel.setZero();
    state.b.gyro.setZero();
    initializeFilters();
    gicp.setNumThreads(std::min(4, omp_get_max_threads()));
    gicp_temp.setNumThreads(std::min(4, omp_get_max_threads()));
}

extern "C" const char* dlio_error() { return last_error.c_str(); }

extern "C" int dlio_init(double leaf) {
    try {
        if (!(leaf > 0 && std::isfinite(leaf))) throw std::invalid_argument("Invalid DLIO voxel");
        odom = std::make_unique<dlio::OdomNode>(leaf);
        return 0;
    } catch (const std::exception& e) { last_error = e.what(); return -1; }
}

extern "C" int dlio_scan(float* xyz, int size, int64_t stamp, const double* sample, int n, double* pose) {
    try {
        auto& o = *odom;
        if (o.imu_buffer.empty() && !n) return 0;
        if (!n || sample[7*(n-1)] != 0) throw std::runtime_error("DLIO requires IMU through scan time");
        for (int i = 0; i < n; ++i, sample += 7) {
            auto& m = o.imu_meas;
            const double t = (stamp + int64_t(sample[0])) * 1e-9;
            m.dt = o.imu_buffer.empty() ? 0.005 : t - m.stamp;
            if (m.dt <= 0) throw std::runtime_error("Non-increasing DLIO IMU timestamps");
            m.stamp = t;
            m.lin_accel = Eigen::Map<const Eigen::Vector3d>(sample+1).cast<float>() - o.state.b.accel;
            m.ang_vel = Eigen::Map<const Eigen::Vector3d>(sample+4).cast<float>() - o.state.b.gyro;
            o.imu_buffer.push_front(m);
            if (o.geo.first_opt_done) o.propagateState();
        }
        o.scan_header_stamp = stamp;
        o.scan_stamp = o.imu_meas.stamp;
        if (o.imu_buffer.size() < 2) return 0;
        const bool seed = o.keyframes.empty();
        o.T_prior = o.T;
        if (!seed) {
            auto frames = o.integrateImu(o.prev_scan_stamp, o.lidarPose.q, o.lidarPose.p,
                                         o.geo.prev_vel, {o.scan_stamp});
            if (frames.empty()) throw std::runtime_error("Insufficient IMU history for DLIO");
            o.T_prior = frames.back();
        }

        auto input = std::make_shared<Cloud>();
        input->reserve(size);
        for (int i = 0; i < size; ++i) {
            Eigen::Map<const Eigen::Vector3f> v(xyz+3*i);
            if (!v.allFinite() || v.cwiseAbs().maxCoeff() <= o.crop_size_) continue;
            PointType p;
            p.getVector3fMap() = v;
            p.intensity = 0;
            p.timestamp = 0;
            Eigen::Map<Eigen::Vector3f>(xyz+3*input->size()) = v;
            input->push_back(p);
        }
        o.original_scan = input;
        auto world = std::make_shared<Cloud>();
        pcl::transformPointCloud(*input, *world, o.T_prior);
        o.voxel.setInputCloud(world);
        auto filtered = std::make_shared<Cloud>();
        o.voxel.filter(*filtered);
        if (filtered->size() <= 64) throw std::runtime_error("Too few points for DLIO");
        o.current_scan = filtered;
        o.computeMetrics();
        o.setAdaptiveParams();
        o.setInputSource();
        if (seed) {
            o.initializeInputTarget();
        } else {
            o.getNextPose();
            if (!o.state.p.allFinite() || !o.state.q.coeffs().allFinite())
                throw std::runtime_error("Non-finite DLIO state");
            o.updateKeyframes();
            o.geo.first_opt_done = true;
        }
        o.buildKeyframesAndSubmap(o.state);
        o.prev_scan_stamp = o.scan_stamp;
        if (seed) return 0;
        Eigen::Map<Eigen::Vector3d> position(pose);
        position = o.state.p.cast<double>();
        Eigen::Map<Eigen::Vector4d>(pose+3) = o.state.q.cast<double>().normalized().coeffs();
        return input->size();
    } catch (const std::exception& e) { last_error = e.what(); return -1; }
}
