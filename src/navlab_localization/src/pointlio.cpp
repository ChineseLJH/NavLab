// One Point-LIO output-model filter per process, for co-located Gazebo sensors.
#include "Estimator.h"

// Estimator.cpp reads these globals from the upstream ROS parameter module.
// Use the upstream MID360 output noise model with SI acceleration and fixed extrinsics.
bool use_imu_as_input = false, extrinsic_est_en = false, check_satu = false;
double acc_norm = G_m_s2, satu_acc = 30., satu_gyro = 35.;
double laser_point_cov = 0.01, match_s = 81., vel_cov = 20.;
double acc_cov_output = 500., gyr_cov_output = 1000.;
double acc_cov_input = 0.1, gyr_cov_input = 0.01;
double b_acc_cov = 0.0001, b_gyr_cov = 0.0001;
double imu_meas_acc_cov = 0.01, imu_meas_omg_cov = 0.01;
float plane_thr = 0.1f, DET_RANGE = 40.f;
double cube_len = 200., filter_size_map_min;
const float MOV_THRESHOLD = 1.5f;
std::vector<BoxPointType> cub_needrm;
int feats_down_size;
#include "pointlio_map.inc"

static pcl::VoxelGrid<PointType> downsample;
static Eigen::Matrix<double, 30, 30> noise;
static int64_t previous_ns = -1;
static thread_local std::string last_error;
extern "C" const char* pointlio_error() { return last_error.c_str(); }

extern "C" int pointlio_init(double leaf) {
    try {
        if (!(leaf > 0) || !std::isfinite(leaf)) throw std::invalid_argument("Invalid Point-LIO voxel");
        filter_size_map_min = leaf;
        downsample.setLeafSize(leaf, leaf, leaf);
        ikdtree.set_downsample_param(leaf);
        kf_output.init_dyn_share_modified_2h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
        Eigen::Matrix<double, 30, 30> covariance = Eigen::Matrix<double, 30, 30>::Identity() * 0.01;
        covariance.diagonal().segment<6>(6).setConstant(0.0001);
        covariance.diagonal().segment<3>(21).setConstant(0.0001);
        covariance.diagonal().segment<6>(24).setConstant(0.001);
        kf_output.change_P(covariance);
        noise = process_noise_cov_output();
        return 0;
    } catch (const std::exception& e) { last_error = e.what(); return -1; }
}

static void integrate(int64_t stamp, const double* sample, int n) {
    if (n <= 0) throw std::runtime_error("Missing IMU between scans");
    for (int i = 0; i < n; ++i, sample += 7) {
        int64_t now = stamp + static_cast<int64_t>(sample[0]);
        acc_avr = Eigen::Map<const V3D>(sample + 1);
        angvel_avr = Eigen::Map<const V3D>(sample + 4);
        if (previous_ns < 0) {
            // Start in the lidar frame. The first sample supplies the stationary gravity direction.
            if (acc_avr.norm() < 1.) throw std::runtime_error("Point-LIO needs gravity at startup");
            kf_output.x_.gravity = -G_m_s2 * acc_avr.normalized();
            kf_output.x_.acc = acc_avr;
            kf_output.x_.omg = angvel_avr;
        } else {
            double dt = (now - previous_ns) * 1e-9;
            if (dt <= 0) throw std::runtime_error("Non-increasing Point-LIO IMU timestamp");
            kf_output.predict(dt, noise, input_in, true, true);
            kf_output.update_iterated_dyn_share_IMU();
        }
        previous_ns = now;
    }
    if (previous_ns != stamp) throw std::runtime_error("IMU batch must end at scan timestamp");
}

extern "C" int pointlio_scan(float* xyz, int size, int64_t stamp, const double* imu, int n, double* pose) {
    try {
        // The first scan may precede the first IMU sample. Start at the next aligned scan.
        if (!ikdtree.Root_Node && (!n || imu[7*(n-1)] != 0)) return 0;
        integrate(stamp, imu, n);
        PointCloudXYZI::Ptr scan(new PointCloudXYZI);
        scan->reserve(size);
        for (int i = 0; i < size; ++i) {
            const float* v = xyz + 3*i;
            float r2 = v[0]*v[0] + v[1]*v[1] + v[2]*v[2];
            if (!(r2 > 0.01f && r2 <= DET_RANGE*DET_RANGE)) continue;
            PointType p{};
            p.x = v[0]; p.y = v[1]; p.z = v[2];
            if (scan->size() != static_cast<size_t>(i)) std::copy_n(v, 3, xyz + 3*scan->size());
            scan->push_back(p);
        }
        downsample.setInputCloud(scan);
        downsample.filter(*feats_down_body);
        if (feats_down_body->size() < 6 || feats_down_body->size() > 100000)
            throw std::runtime_error("Point-LIO downsampled scan outside supported size");
        feats_down_size = feats_down_body->size();
        feats_down_world->resize(feats_down_size);
        cub_needrm.clear();
        lasermap_fov_segment();
        const bool seed = !ikdtree.Root_Node;
        if (!seed) {
            Nearest_Points.resize(feats_down_size);
            pbody_list.resize(feats_down_size);
            crossmat_list.resize(feats_down_size);
            for (int i = 0; i < feats_down_size; ++i) {
                pbody_list[i] = (*feats_down_body)[i].getVector3fMap().cast<double>();
                crossmat_list[i] << SKEW_SYM_MATRX(pbody_list[i]);
            }
            // Same-time batches bound the upstream dense innovation matrix. No fictitious dt.
            effct_feat_num = 0;
            k = 0;
            time_seq.resize(1);
            for (idx = -1; idx + 1 < feats_down_size; idx += time_seq[0]) {
                time_seq[0] = std::min(16, feats_down_size - idx - 1);
                kf_output.update_iterated_dyn_share_modified();
            }
            if (!effct_feat_num) throw std::runtime_error("Point-LIO found no plane matches");
        }
        const auto& state = kf_output.x_;
        if (!state.pos.allFinite() || !state.rot.coeffs().allFinite())
            throw std::runtime_error("Non-finite Point-LIO state");
        for (int i = 0; i < feats_down_size; ++i)
            pointBodyToWorld(&(*feats_down_body)[i], &(*feats_down_world)[i]);
        if (seed) {
            ikdtree.Build(feats_down_world->points);
            return 0;
        }
        map_incremental();
        Eigen::Map<Eigen::Vector3d> translation(pose);
        Eigen::Map<Eigen::Vector4d> rotation(pose + 3);
        translation = state.pos;
        rotation = state.rot.coeffs();
        return scan->size();
    } catch (const std::exception& e) { last_error = e.what(); return -1; }
}
