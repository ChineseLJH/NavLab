// Headless counterpart of traversability_generator3d/test/travgen3d_walkthrough.cpp.
#include "TraversabilityGenerator3d.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <unordered_map>
#include <filesystem>

int main(int argc, char** argv) {
    if (argc != 8 || std::filesystem::exists(argv[2]) ||
        std::filesystem::exists(std::string(argv[2])+".causes")) return 2;
    using namespace traversability_generator3d;
    using namespace maps::grid;
    using Clock = std::chrono::steady_clock;
    TraversabilityConfig cfg;
    cfg.gridResolution = std::stod(argv[3]);
    cfg.maxStepHeight = std::stod(argv[4]);
    cfg.robotHeight = 0.5;
    cfg.robotSizeX = cfg.robotSizeY = 0.6;
    cfg.maxSlope = 0.4;
    cfg.numThreads = 6;
    MLSConfig m;
    m.gapSize = .1;
    m.updateModel = MLSConfig::SLOPE;
    const double r = cfg.gridResolution;
    const Vector2ui dims(std::ceil(66/r), std::ceil(34/r));
    auto grid = std::make_shared<MLSMapSloped>(dims, Vector2d(r,r), m);
    grid->getLocalFrame().translation() << 7, 23, 0;
    std::ifstream in(argv[1], std::ios::binary);
    std::string line;
    while (std::getline(in, line) && line != "DATA binary") {}
    if (!in || line != "DATA binary") return 3;
    auto begin = Clock::now();
    float p[3];
    size_t count = 0;
    while (in.read(reinterpret_cast<char*>(p), sizeof(p))) {
        if (p[0]<-7 || p[0]>=59 || p[1]<-23 || p[1]>=11) return 4;
        grid->mergePoint(Eigen::Vector3d(p[0],p[1],p[2]));
        ++count;
    }
    if (count != 2509225 || in.gcount()) return 5;
    auto merged = Clock::now();
    TraversabilityGenerator3d generator(cfg);
    generator.setMLSGrid(grid);
    generator.expandAll(Eigen::Vector3d(std::stod(argv[5]),std::stod(argv[6]),std::stod(argv[7])));
    auto end = Clock::now();
    const auto& map = generator.getTraversabilityMap();
    std::unordered_map<const TraversabilityNodeBase*, int> ids;
    for (const auto& level : map)
        for (auto* n : level) ids.emplace(n, ids.size());
    std::cout << "points " << count << " nodes " << ids.size()
              << " mls_s " << std::chrono::duration<double>(merged-begin).count()
              << " expand_s " << std::chrono::duration<double>(end-merged).count() << std::endl;
    std::ofstream out(argv[2]);
    std::ofstream causes(std::string(argv[2])+".causes");
    out.precision(9);
    for (const auto& level : map) {
        for (auto* n : level) {
            Eigen::Vector3d pos;
            if (!map.fromGrid(n->getIndex(), pos)) return 6;
            causes << ids.at(n) << ' ' << int(n->getUserData().obstacleCause) << '\n';
            out << ids.at(n) << ' ' << pos.x() << ' ' << pos.y() << ' ' << n->getHeight()
                << ' ' << int(n->getUserData().nodeType);
            for (auto* a : n->getConnections()) out << ' ' << ids.at(a);
            out << '\n';
        }
    }
    out.close();
    causes.close();
    return !out || !causes || ids.empty();
}
