// Ordered stream: timestamp (ns), number of IMU samples, number of XYZ points,
// then IMU records (seconds, acceleration, angular velocity) and float XYZ.
#include <iostream>
#include <glim/util/config.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/odometry/odometry_estimation_base.hpp>
#include <glim/mapping/sub_mapping_base.hpp>
#include <glim/mapping/global_mapping_base.hpp>
#include <gtsam_points/optimizers/linearization_hook.hpp>
#include <gtsam_points/cuda/nonlinear_factor_set_gpu_create.hpp>

extern "C" glim::OdometryEstimationBase* create_odometry_estimation_module();
extern "C" glim::SubMappingBase* create_sub_mapping_module();
extern "C" glim::GlobalMappingBase* create_global_mapping_module();

int main(int argc, char** argv) try {
    if (argc != 3) return 2;
    glim::GlobalConfig::instance(argv[1]);
    gtsam_points::LinearizationHook::register_hook([] { return gtsam_points::create_nonlinear_factor_set_gpu(); });
    glim::CloudPreprocessorParams params;
    params.global_shutter = true;
    params.use_random_grid_downsampling = false;
    params.downsample_resolution = 0.25;
    params.distance_near_thresh = 0.1;
    params.distance_far_thresh = 40.;
    glim::CloudPreprocessor pre(params);
    std::unique_ptr<glim::OdometryEstimationBase> odom(create_odometry_estimation_module());
    std::unique_ptr<glim::SubMappingBase> local(create_sub_mapping_module());
    std::unique_ptr<glim::GlobalMappingBase> global(create_global_mapping_module());
    size_t maps = 0;
    auto submit = [&](const auto& submaps) {
        for (auto& map : submaps) {
            global->insert_submap(map);
            ++maps;
        }
    };
    auto integrate = [&](const auto& frames) {
        for (auto& frame : frames) {
            if (!frame) continue;
            local->insert_frame(frame);
            submit(local->get_submaps());
        }
    };
    std::cin.exceptions(std::ios::badbit | std::ios::failbit);
    while (true) {
        int64_t head[3];
        std::cin.read(reinterpret_cast<char*>(head), sizeof(head));
        if (head[2] == 0) break;
        for (int64_t i = 0; i < head[1]; ++i) {
            double imu[7];
            std::cin.read(reinterpret_cast<char*>(imu), sizeof(imu));
            Eigen::Map<Eigen::Vector3d> acc(imu + 1), gyro(imu + 4);
            odom->insert_imu(imu[0], acc, gyro);
            local->insert_imu(imu[0], acc, gyro);
            global->insert_imu(imu[0], acc, gyro);
        }
        std::vector<float> xyz(head[2] * 3);
        std::cin.read(reinterpret_cast<char*>(xyz.data()), xyz.size() * sizeof(float));
        auto raw = std::make_shared<glim::RawPoints>();
        raw->stamp = head[0] * 1e-9;
        for (size_t i = 0; i < xyz.size(); i += 3) {
            Eigen::Map<const Eigen::Vector3f> p(xyz.data() + i);
            if (p.squaredNorm() > 0.01 && p.squaredNorm() <= 1600.)
                raw->points.emplace_back(p.x(),p.y(),p.z(),1.);
        }
        if (raw->size() < 16) throw std::runtime_error("Sparse GLIM scan");
        raw->times.assign(raw->size(), 0.);
        std::vector<glim::EstimationFrame::ConstPtr> marginalized;
        odom->insert_frame(pre.preprocess(raw), marginalized);
        integrate(marginalized);
    }
    integrate(odom->get_remaining_frames());
    submit(local->submit_end_of_sequence());
    if (!maps) throw std::runtime_error("No GLIM submaps");
    global->save(argv[2]);
    std::cout << "Saved " << maps << " submaps\n";
} catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
