// Single-threaded adapter for the two Jazzy plugins. No ROS executor or TF lookup:
// the trial supplies poses, paths and cost snapshots in the same map frame.
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <nav2_core/controller.hpp>
#include <nav2_core/smoother.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <pluginlib/class_loader.hpp>
#include <array>
#include <cmath>

namespace py = pybind11;
namespace cm = nav2_costmap_2d;
using Pose = geometry_msgs::msg::PoseStamped;
using Triple = std::array<double, 3>;
using Costs = py::array_t<uint8_t, py::array::c_style>;

class Snapshot : public cm::Costmap2DROS {
public:
  Snapshot(int width, int height, double res, double x, double y, double radius)
  : cm::Costmap2DROS("trial_costmap") {
    global_frame_ = "map";
    robot_base_frame_ = "base_link";
    use_radius_ = true;
    robot_radius_ = radius;
    layered_costmap_ = std::make_unique<cm::LayeredCostmap>("map", false, false);
    layered_costmap_->resizeMap(width, height, res, x, y);
    setRobotFootprint(cm::makeFootprintFromRadius(radius));
  }
};

Pose pose(Triple p, int64_t ns) {
  Pose msg;
  msg.header.frame_id = "map";
  msg.header.stamp = rclcpp::Time(ns);
  msg.pose.position.x = p[0];
  msg.pose.position.y = p[1];
  msg.pose.orientation.z = std::sin(p[2] / 2);
  msg.pose.orientation.w = std::cos(p[2] / 2);
  return msg;
}

class Trial {
  pluginlib::ClassLoader<nav2_core::Controller> controllers{"nav2_core", "nav2_core::Controller"};
  pluginlib::ClassLoader<nav2_core::Smoother> smoothers{"nav2_core", "nav2_core::Smoother"};
  std::shared_ptr<nav2_util::LifecycleNode> node;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::shared_ptr<Snapshot> map;
  std::shared_ptr<cm::CostmapSubscriber> sub;
  std::shared_ptr<nav2_core::Controller> controller;
  std::shared_ptr<nav2_core::Smoother> smoother;

public:
  Trial(std::string yaml, bool mppi, bool smooth, int width, int height,
        double resolution, double x, double y, double radius) {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", yaml});
    node = std::make_shared<nav2_util::LifecycleNode>("trial", "", options);
    tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    map = std::make_shared<Snapshot>(width, height, resolution, x, y, radius);
    if (smooth) {
      sub = std::make_shared<cm::CostmapSubscriber>(node, "~/snapshot");
      smoother = smoothers.createSharedInstance("nav2_constrained_smoother/ConstrainedSmoother");
      smoother->configure(node, "smooth", tf, sub, nullptr);
      smoother->activate();
    }
    if (mppi) {
      node->declare_parameter("controller_frequency", 20.0);
      controller = controllers.createSharedInstance("nav2_mppi_controller::MPPIController");
      controller->configure(node, "follow", tf, map);
      controller->activate();
    }
  }

  ~Trial() {
    if (controller) {
      controller->deactivate();
      controller->cleanup();
    }
    if (smoother) {
      smoother->deactivate();
      smoother->cleanup();
    }
  }

  void update(Costs data) {
    auto grid = map->getCostmap();
    if (data.ndim() != 2 || data.shape(0) != grid->getSizeInCellsY() ||
        data.shape(1) != grid->getSizeInCellsX()) {
      throw std::invalid_argument("Costmap shape mismatch");
    }
    std::copy_n(data.data(), data.size(), grid->getCharMap());
    if (sub) {
      auto msg = std::make_shared<nav2_msgs::msg::Costmap>();
      msg->header.frame_id = "map";
      auto &meta = msg->metadata;
      meta.size_x = grid->getSizeInCellsX();
      meta.size_y = grid->getSizeInCellsY();
      meta.resolution = grid->getResolution();
      meta.origin.position.x = grid->getOriginX();
      meta.origin.position.y = grid->getOriginY();
      meta.origin.orientation.w = 1.;
      msg->data.assign(data.data(), data.data() + data.size());
      sub->costmapCallback(msg);
    }
  }

  std::vector<std::array<double, 2>> prepare(std::vector<Triple> points, int64_t ns) {
    if (points.size() < 2) throw std::invalid_argument("Path too short");
    nav_msgs::msg::Path path;
    for (auto p : points) path.poses.push_back(pose(p, ns));
    path.header = path.poses.front().header;
    if (smoother && !smoother->smooth(path, rclcpp::Duration::from_seconds(0.1))) {
      throw std::runtime_error("Smoothing failed");
    }
    if (controller) controller->setPlan(path);
    std::vector<std::array<double, 2>> xy;
    for (const auto &p : path.poses) xy.push_back({p.pose.position.x, p.pose.position.y});
    return xy;
  }

  Triple command(Triple position, Triple speed, int64_t ns) {
    if (!controller) throw std::logic_error("MPPI disabled");
    geometry_msgs::msg::Twist v;
    v.linear.x = speed[0];
    v.linear.y = speed[1];
    v.angular.z = speed[2];
    auto out = controller->computeVelocityCommands(pose(position, ns), v, nullptr).twist;
    return {out.linear.x, out.linear.y, out.angular.z};
  }
};

PYBIND11_MODULE(nav2_trial, m) {
  m.def("init", [] { rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None); });
  m.def("shutdown", [] { rclcpp::shutdown(); });
  py::class_<Trial>(m, "Trial")
    .def(py::init<std::string, bool, bool, int, int, double, double, double, double>())
    .def("update", &Trial::update)
    .def("prepare", &Trial::prepare)
    .def("command", &Trial::command);
}
