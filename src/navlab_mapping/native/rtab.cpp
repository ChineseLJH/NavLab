// Run RTAB-Map's graph backend with external odometry. IDs are archive indices + 1.
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
#include <pcl/io/pcd_io.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/SensorData.h>

using namespace rtabmap;

int main() try {
    ParametersMap params;
    std::ifstream settings("rtab.params");
    std::string key, value;
    while (settings >> key >> value) params[key] = value;
    if (params.empty()) throw std::runtime_error("No RTAB-Map settings");
    Rtabmap backend;
    backend.init(params, "rtabmap.db");
    std::ifstream input("frontend.tum");
    int count = 0;
    double stamp;
    float x, y, z, qx, qy, qz, qw;
    while (input >> stamp >> x >> y >> z >> qx >> qy >> qz >> qw) {
        pcl::PointCloud<pcl::PointXYZ> cloud;
        if (pcl::io::loadPCDFile("pcd/" + std::to_string(count) + ".pcd", cloud) < 0 || cloud.empty())
            throw std::runtime_error("Invalid archive cloud");
        cv::Mat points(1, cloud.size(), CV_32FC3);
        for (size_t i = 0; i < cloud.size(); ++i)
            points.at<cv::Vec3f>(0, i) = {cloud[i].x, cloud[i].y, cloud[i].z};
        SensorData data;
        data.setId(++count);
        data.setStamp(stamp);
        data.setLaserScan(LaserScan(points, 0, 0, LaserScan::kXYZ));
        if (!backend.process(data, Transform(x,y,z,qx,qy,qz,qw)))
            throw std::runtime_error("RTAB-Map rejected frame " + std::to_string(count));
    }
    std::map<int, Transform> poses;
    std::multimap<int, Link> links;
    backend.getGraph(poses, links, true, true);
    std::ofstream edges("closures.csv");
    edges << "from_id,to_id,type\n";
    std::set<std::pair<int,int>> seen;
    for (const auto& entry : links) {
        const Link& l = entry.second;
        if (l.isLoopClosure() && seen.insert(std::minmax(l.from(),l.to())).second)
            edges << l.from() << ',' << l.to() << ',' << l.type() << '\n';
    }
    std::ofstream out("rtab.txt");
    out << std::setprecision(17);
    for (int i = 1; i <= count; ++i) {
        const auto& p = poses.at(i);
        if (p.isNull()) throw std::runtime_error("Missing pose");
        out << p.x() << ' ' << p.y() << ' ' << p.z() << ' '
            << p.getQuaterniond().normalized().coeffs().transpose() << '\n';
    }
    backend.close();
    return count && out && edges ? 0 : 1;
} catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
