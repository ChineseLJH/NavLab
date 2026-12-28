#include <cpu_bbs3d/bbs3d.hpp>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace {
thread_local std::string error;
using Search = cpu::BBS3D;
using Point = Eigen::Vector3d;

std::vector<Point> cloud(const float* xyz, int count) {
    std::vector<Point> points(count);
    for (int i = 0; i < count; ++i)
        points[i] = Eigen::Map<const Eigen::Vector3f>(xyz + 3 * i).cast<double>();
    return points;
}
}  // namespace

extern "C" {
const char* bbs_error() { return error.c_str(); }

Search* bbs_init(const float* xyz, int n, double resolution, int depth, int threads,
                 int timeout_ms, double min_score) {
    try {
        auto search = std::make_unique<Search>();
        auto target = cloud(xyz, n);
        search->set_tar_points(target, resolution, depth);
        search->set_trans_search_range(target);
        search->set_angular_search_range(Point::Zero(), Point(0, 0, 2 * M_PI));
        search->set_num_threads(threads);
        search->set_score_threshold_percentage(min_score);
        search->set_timeout_duration_in_msec(timeout_ms);
        search->enable_timeout();
        return search.release();
    } catch (const std::exception& e) {
        error = e.what();
        return nullptr;
    }
}

int bbs_search(Search* search, const float* xyz, int n, double* result) {
    try {
        search->set_src_points(cloud(xyz, n));
        search->localize();
        if (search->has_timed_out()) return 1;
        if (!search->has_localized()) return 2;
        const auto pose = search->get_global_pose();
        for (int i = 0; i < 3; ++i) result[i] = pose(i, 3);
        result[3] = std::atan2(pose(1, 0), pose(0, 0));
        result[4] = search->get_best_score_percentage();
        return 0;
    } catch (const std::exception& e) {
        error = e.what();
        return -1;
    }
}

void bbs_close(Search* search) { delete search; }
}
