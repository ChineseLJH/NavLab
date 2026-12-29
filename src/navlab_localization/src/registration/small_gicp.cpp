#include "matcher.hpp"
#include <small_gicp/registration/registration_helper.hpp>

namespace navlab {
namespace sg = small_gicp;

static auto preprocess(Points cloud, const Options& options) {
    std::vector<Eigen::Vector3f> points;
    points.reserve(cloud.count);
    for (int i = 0; i < cloud.count; ++i)
        points.emplace_back(Eigen::Map<const Eigen::Vector3f>(cloud.xyz + 3*i));
    return sg::preprocess_points(points, options.voxel_m, options.neighbors, options.threads);
}

Matcher make_small(Points target, const Options& options, bool voxelized) {
    auto [map, tree] = preprocess(target, options);
    if (map->size() < static_cast<size_t>(options.neighbors))
        throw std::invalid_argument("Insufficient map points after downsampling");
    sg::RegistrationSetting settings;
    settings.num_threads = options.threads;
    settings.max_iterations = options.max_iterations;
    settings.max_correspondence_distance = options.max_distance_m;
    settings.translation_eps = options.translation_eps_m;
    settings.rotation_eps = options.rotation_eps_rad;
    sg::GaussianVoxelMap::Ptr voxels;
    if (voxelized) {
        settings.type = sg::RegistrationSetting::VGICP;
        voxels = sg::create_gaussian_voxelmap(*map, options.resolution_m);
        tree.reset();
        map.reset();
    }
    return [map = map, tree = tree, settings, voxels, options](Points scan, Pose& pose, Stats& stats) {
        if (scan.count < options.neighbors) return insufficient_points;
        const auto source = preprocess(scan, options).first;
        if (source->size() < static_cast<size_t>(options.neighbors)) return insufficient_points;
        const auto result = voxels ? sg::align(*voxels, *source, pose, settings)
                                   : sg::align(*map, *source, *tree, pose, settings);
        stats = {static_cast<int>(result.iterations) + 1, static_cast<int>(result.num_inliers), result.error};
        if (stats.inliers < options.min_inliers) return no_support;
        if (!result.converged) return not_converged;
        pose = result.T_target_source;
        return accepted;
    };
}
}  // namespace navlab
