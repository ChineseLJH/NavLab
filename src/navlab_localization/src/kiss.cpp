// C ABI for the NavLab Python runner. All arrays belong to the caller.
#include <stdexcept>
#include <exception>
#include <string>
#include <kiss_icp/pipeline/KissICP.hpp>

using kiss_icp::pipeline::KissICP;
using kiss_icp::pipeline::KISSConfig;

static thread_local std::string last_error;
extern "C" const char* kiss_error() { return last_error.c_str(); }

extern "C" KissICP* kiss_create(double voxel) {
    try {
        KISSConfig config;
        config.voxel_size = voxel;
        config.deskew = false;  // Current Gazebo scans have no per-point timestamps.
        return new KissICP(config);
    } catch (const std::exception& e) {
        last_error = e.what();
        return nullptr;
    }
}

extern "C" void kiss_destroy(KissICP* icp) { delete icp; }

// xyz is an N x 3 row-major float array. Return the filtered frame in place.
extern "C" int kiss_register(KissICP* icp, float* xyz, int n, double* pose) {
    try {
        KissICP::Vector3dVector scan;
        scan.reserve(n);
        for (int i = 0; i < n; ++i)
            scan.push_back(Eigen::Map<const Eigen::Vector3f>(xyz + 3*i).cast<double>());
        auto [frame, keypoints] = icp->RegisterFrame(scan, {});
        const auto& T = icp->pose();
        Eigen::Map<Eigen::Vector3d> translation(pose);
        Eigen::Map<Eigen::Vector4d> quaternion(pose + 3);
        translation = T.translation();
        quaternion = T.unit_quaternion().coeffs();
        if (frame.empty() || frame.size() > scan.size() || !T.matrix().allFinite())
            throw std::runtime_error("Invalid KISS frame or pose");
        for (size_t i = 0; i < frame.size(); ++i) {
            Eigen::Map<Eigen::Vector3f> out(xyz + 3*i);
            out = frame[i].cast<float>();
        }
        return static_cast<int>(frame.size());
    } catch (const std::exception& e) {
        last_error = e.what();
        return -1;
    }
}
