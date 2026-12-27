#pragma once
#include <Eigen/Geometry>
#include <functional>
#include <stdexcept>
#include <string>

namespace navlab {
using Pose = Eigen::Isometry3d;

struct Points {
    const float* xyz;
    int count;
};

// Mirrored by _Options and _Stats in registration.py.
struct Options {
    int threads, max_iterations, neighbors, min_inliers;
    double voxel_m, resolution_m, max_distance_m, translation_eps_m, rotation_eps_rad,
           step_size, transformation_eps;
};
struct Stats {
    int iterations, inliers;
    double score;
};
enum Status { accepted, insufficient_points, not_converged, no_support, invalid_solution };

using Matcher = std::function<Status(Points, Pose&, Stats&)>;
Matcher make_small(Points map, const Options& options, bool voxelized);
Matcher make_ndt(Points map, const Options& options);
}  // namespace navlab
