#include "matcher.hpp"

namespace {
using namespace navlab;
thread_local std::string error;

Pose decode(const double* p) {
    Pose pose = Pose::Identity();
    pose.translation() = Eigen::Map<const Eigen::Vector3d>(p);
    const Eigen::Map<const Eigen::Quaterniond> q(p + 3);
    if (!pose.translation().allFinite() || !q.coeffs().allFinite() || std::abs(q.norm()-1) > 1e-4)
        throw std::invalid_argument("Invalid initial pose");
    pose.linear() = q.normalized().toRotationMatrix();
    return pose;
}
}  // namespace

extern "C" {
const char* registration_error() { return error.c_str(); }

Matcher* registration_init(const char* name, const Options* options, const float* xyz, int n) {
    try {
        const std::string method(name);
        if (method == "gicp" || method == "vgicp")
            return new Matcher(make_small({xyz, n}, *options, method == "vgicp"));
        if (method == "ndt") return new Matcher(make_ndt({xyz, n}, *options));
        throw std::invalid_argument("Unknown registration method " + method);
    } catch (const std::exception& e) {
        error = e.what();
        return nullptr;
    }
}

int registration_align(Matcher* matcher, const float* xyz, int n, const double* guess,
                       double* output, Stats* stats) {
    try {
        Pose pose = decode(guess);
        const Status status = (*matcher)({xyz, n}, pose, *stats);
        if (status != accepted) return status;
        if (!pose.matrix().allFinite() || !std::isfinite(stats->score) ||
            !pose.linear().isUnitary(1e-4) || pose.linear().determinant() < 0)
            return invalid_solution;
        Eigen::Map<Eigen::Vector3d> t(output);
        Eigen::Map<Eigen::Quaterniond> q(output + 3);
        t = pose.translation();
        q = Eigen::Quaterniond(pose.linear()).normalized();
        return accepted;
    } catch (const std::exception& e) {
        error = e.what();
        return -1;
    }
}

void registration_close(Matcher* matcher) { delete matcher; }
}
