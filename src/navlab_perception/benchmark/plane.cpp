// Thin C ABI for the offline Python benchmark. Input and output share point order.
#include <cmath>
#include <cstdint>
#include <pcl/segmentation/sac_segmentation.h>

extern "C" int segment(const float *xyz, int count, float height, std::uint8_t *mask) {
    try {
        auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        pcl::Indices indices;
        cloud->reserve(count);
        for (int i = 0; i < count; ++i) {
            const auto *p = xyz + 3 * i;
            // Avoid fitting the ceiling, which dominates many indoor scans.
            if (std::abs(p[2] + height) <= 0.45f) {
                cloud->emplace_back(p[0], p[1], p[2]);
                indices.push_back(i);
            }
        }
        if (cloud->size() < 3) return 0;
        pcl::SACSegmentation<pcl::PointXYZ> fit;
        fit.setInputCloud(cloud);
        fit.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
        fit.setAxis(Eigen::Vector3f::UnitZ());
        fit.setEpsAngle(15.0 * std::acos(-1.0) / 180.0);
        fit.setMethodType(pcl::SAC_RANSAC);
        fit.setMaxIterations(100);
        fit.setDistanceThreshold(0.05);
        fit.setOptimizeCoefficients(true);
        pcl::PointIndices inliers;
        pcl::ModelCoefficients model;
        fit.segment(inliers, model);
        for (int i : inliers.indices) mask[indices.at(i)] = 1;
        return static_cast<int>(inliers.indices.size());
    } catch (...) {
        return -1;
    }
}
