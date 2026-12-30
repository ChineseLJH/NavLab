// Only expose PCT's discrete search. Each request gets fresh state even after failure.
#include "a_star/a_star_search.h"
#include <chrono>

extern "C" int search(int layers, int nx, int ny, double resolution, double threshold,
                      const double* cost, const double* height, const double* gateway,
                      const int* endpoints, int* output, int capacity, double* elapsed_ms) {
    using namespace Eigen;
    using Matrix = Eigen::Matrix<double, Dynamic, Dynamic, RowMajor>;
    auto grid = [&](const double* p) { return Map<const Matrix>(p, layers * nx, ny); };
    Astar solver;
    solver.Init(threshold, layers, resolution, 0.2, grid(cost), grid(height), grid(gateway));
    using Clock = std::chrono::steady_clock;
    auto start = Clock::now();
    bool found = solver.Search(Map<const Vector3i>(endpoints), Map<const Vector3i>(endpoints+3));
    *elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now()-start).count();
    if (!found) return 0;
    auto path = solver.GetResultMatrix();
    if (path.rows() > capacity) return -1;
    Map<Eigen::Matrix<int, Dynamic, 3, RowMajor>>(output, path.rows(), 3) = path.cast<int>();
    return path.rows();
}
