#include "matcher.hpp"
#include <pcl/filters/voxel_grid.h>
#include <pclomp/ndt_omp.h>
#include <pclomp/ndt_omp_impl.hpp>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>

namespace navlab {
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

static Cloud::Ptr downsample(Points points, float voxel) {
    auto cloud = pcl::make_shared<Cloud>();
    cloud->resize(points.count);
    for (int i = 0; i < points.count; ++i)
        (*cloud)[i].getVector3fMap() = Eigen::Map<const Eigen::Vector3f>(points.xyz + 3*i);
    auto filtered = pcl::make_shared<Cloud>();
    pcl::VoxelGrid<pcl::PointXYZ> grid;
    grid.setLeafSize(voxel, voxel, voxel);
    grid.setInputCloud(cloud);
    grid.filter(*filtered);
    return filtered;
}

class Ndt : public pclomp::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> {
public:
    bool has_cells() { return !target_cells_.getCentroids()->empty(); }
};

Matcher make_ndt(Points map, const Options& options) {
    auto ndt = std::make_shared<Ndt>();
    ndt->setNumThreads(options.threads);
    ndt->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    ndt->setResolution(options.resolution_m);
    ndt->setTransformationEpsilon(options.transformation_eps);
    ndt->setStepSize(options.step_size);
    ndt->setMaximumIterations(options.max_iterations);
    ndt->setInputTarget(downsample(map, options.voxel_m));
    if (!ndt->has_cells()) throw std::invalid_argument("NDT map has no populated cells");
    return [ndt, options](Points scan, Pose& pose, Stats& stats) {
        auto source = downsample(scan, options.voxel_m);
        if (source->size() < 3) return insufficient_points;
        ndt->setInputSource(source);
        Cloud aligned;
        ndt->align(aligned, pose.matrix().cast<float>());
        stats = {ndt->getFinalNumIteration(), -1, ndt->getTransformationProbability()};
        // Upstream also marks zero gradient outside the map and iteration limits as converged.
        if (!std::isfinite(stats.score)) return invalid_solution;
        if (stats.score <= 0) return no_support;
        if (!ndt->hasConverged() || stats.iterations > options.max_iterations) return not_converged;
        pose.matrix() = ndt->getFinalTransformation().cast<double>();
        return accepted;
    };
}
}  // namespace navlab
