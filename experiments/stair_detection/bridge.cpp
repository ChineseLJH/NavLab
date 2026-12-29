// Adapter for the upstream standalone detector, without ROS transport or tracking.
#include "staircase_perception/core/stair_detector.hpp"
#include <memory>

struct Detector {
    stair_utility::StaircaseDetectorParams p{};
    std::unique_ptr<StairDetector> core;

    Detector(bool adapted) {
        p.use_ramp_detection = true;
        p.angle_resolution = 1.;
        p.leaf_size = .025;
        p.robot_height = adapted ? .70f : .50f;
        p.initialization_range = .5;
        p.ground_height_buffer = .05;
        p.min_stair_count = 3;
        p.stair_slope_min = adapted ? .08 : .35;
        p.stair_slope_max = 1.22;
        p.min_stair_width = .75;
        p.min_stair_height = adapted ? .08 : .11;
        p.max_stair_height = .30;
        p.min_stair_depth = .15;
        p.max_stair_depth = adapted ? 1.15 : .45;
        p.max_stair_curvature = .55;
        p.x_min = -1.;
        p.x_max = adapted ? 6. : 4.;
        p.y_min = -3.;
        p.y_max = 3.;
        p.z_min = adapted ? -1.2f : -2.5f;
        p.z_max = adapted ? .70f : 1.5f;
        stair_utility::LineExtractorParams l{};
        l.bearing_var = .0001;
        l.range_var = .001;
        l.z_var = .0004;
        l.least_sq_angle_thresh = .05;
        l.least_sq_radius_thresh = .075;
        l.max_line_gap = .2;
        l.min_range = .1;
        l.max_range = adapted ? 7. : 5.;
        l.min_split_dist = .2;
        l.min_line_points = 7;
        l.outlier_dist = .2;
        core = std::make_unique<StairDetector>(p, l);
    }
};

extern "C" Detector* create_detector(int adapted) {
    try { return new Detector(adapted); } catch (...) { return nullptr; }
}

extern "C" void release_detector(Detector* handle) { delete handle; }

extern "C" int detect(Detector* h, const float* xyz, int n, double* centers, int limit) {
    try {
        using Cloud = pcl::PointCloud<pcl::PointXYZI>;
        auto& p = h->p;
        Cloud::Ptr input(new Cloud), filtered(new Cloud);
        for (int i=0; i<n; ++i) {
            const float* q = xyz + 3*i;
            if (q[0] >= p.x_min && q[0] <= p.x_max && q[1] >= p.y_min && q[1] <= p.y_max &&
                q[2] >= p.z_min && q[2] <= p.z_max)
                input->emplace_back(q[0], q[1], q[2], 1.f);
        }
        if (input->empty()) return 0;
        pcl::VoxelGrid<pcl::PointXYZI> voxel;
        voxel.setInputCloud(input);
        voxel.setLeafSize(p.leaf_size, p.leaf_size, p.leaf_size);
        voxel.filter(*filtered);
        h->core->setPointCloudAndOdometry(filtered);
        stair_utility::StaircaseMeasurement up{}, down{};
        auto result = h->core->detectStaircase(up, down);
        if (!(result & stair_utility::StairsDetectedUp)) return 0;
        if (up.steps.size() > static_cast<size_t>(limit)) return -1;
        int j = 0;
        for (const auto& step : up.steps) {
            Eigen::Vector3d center = (step.start_p + step.end_p) * .5;
            for (int k=0; k<3; ++k) centers[j++] = center[k];
        }
        return static_cast<int>(up.steps.size());
    } catch (...) { return -1; }
}
