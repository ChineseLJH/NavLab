// GLIM's GPU odometry only. In this simulation LiDAR, IMU and base coincide.
#include <cmath>
#include <stdexcept>
#include <glim/util/config.hpp>
#include <gtsam_points/optimizers/linearization_hook.hpp>
#include <gtsam_points/cuda/nonlinear_factor_set_gpu_create.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/odometry/odometry_estimation_base.hpp>

extern "C" glim::OdometryEstimationBase* create_odometry_estimation_module();
static std::unique_ptr<glim::CloudPreprocessor> preprocessor;
static std::unique_ptr<glim::OdometryEstimationBase> estimator;
static thread_local std::string error_message;

extern "C" const char* glim_error() { return error_message.c_str(); }

extern "C" int glim_init(double leaf) {
    try {
        if (!(leaf > 0 && std::isfinite(leaf))) throw std::invalid_argument("Invalid GLIM voxel");
        glim::GlobalConfig::instance(NAVLAB_GLIM_CONFIG);
        gtsam_points::LinearizationHook::register_hook([] { return gtsam_points::create_nonlinear_factor_set_gpu(); });
        glim::CloudPreprocessorParams params;
        params.global_shutter = true;
        params.use_random_grid_downsampling = false;
        params.downsample_resolution = leaf;
        params.distance_near_thresh = 0.1;
        params.distance_far_thresh = 40.;
        preprocessor = std::make_unique<glim::CloudPreprocessor>(params);
        estimator.reset(create_odometry_estimation_module());
        if (!estimator) throw std::runtime_error("GLIM GPU initialization failed");
        return 0;
    } catch (const std::exception& e) { error_message = e.what(); return -1; }
}

extern "C" int glim_scan(float* xyz, int size, int64_t stamp, const double* imu, int n, double* pose) {
    try {
        if (!n || imu[7*(n-1)] != 0) return 0;
        for (int i=0; i<n; ++i, imu+=7) {
            estimator->insert_imu((stamp + int64_t(imu[0])) * 1e-9,
                Eigen::Map<const Eigen::Vector3d>(imu+1), Eigen::Map<const Eigen::Vector3d>(imu+4));
        }
        auto raw = std::make_shared<glim::RawPoints>();
        raw->stamp = stamp * 1e-9;
        raw->points.reserve(size);
        for (int i=0; i<size; ++i) {
            Eigen::Map<const Eigen::Vector3f> p(xyz+3*i);
            const float r2 = p.squaredNorm();
            if (!(r2 > 0.01f && r2 <= 1600.f)) continue;
            Eigen::Map<Eigen::Vector3f>(xyz+3*raw->size()) = p;
            raw->points.emplace_back(p.x(), p.y(), p.z(), 1.);
        }
        if (raw->size()<16) throw std::runtime_error("Insufficient GLIM input points");
        raw->times.assign(raw->size(), 0.);
        auto scan = preprocessor->preprocess(raw);
        if (!scan || scan->size()<16) throw std::runtime_error("Insufficient GLIM voxel points");
        std::vector<glim::EstimationFrame::ConstPtr> marginalized;
        auto result = estimator->insert_frame(scan, marginalized);
        if (!result) return 0;
        const auto& T = result->T_world_lidar;
        if (result->stamp != raw->stamp || !T.matrix().allFinite())
            throw std::runtime_error("Invalid GLIM pose or timestamp");
        Eigen::Map<Eigen::Vector3d> position(pose);
        position = T.translation();
        Eigen::Map<Eigen::Vector4d>(pose+3) = Eigen::Quaterniond(T.linear()).normalized().coeffs();
        return raw->size();
    } catch (const std::exception& e) { error_message = e.what(); return -1; }
}

// Release GPU buffers before the CUDA runtime starts shutting down.
extern "C" void glim_close() {
    estimator.reset();
    preprocessor.reset();
}
