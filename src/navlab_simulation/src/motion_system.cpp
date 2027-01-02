// A free, gravity-disabled link. Gazebo integrates the pose and owns all sensors.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

namespace navlab {
using namespace gz::sim;
using Vec = gz::math::Vector3d;
using Duration = std::chrono::steady_clock::duration;

namespace {
Vec limit(const Vec &v, double maximum) {
  const double length = v.Length();
  return length > maximum ? v * (maximum / length) : v;
}

struct Twist {
  Vec linear, angular;
};

struct Command {
  Twist twist;
  Duration stamp{};
  bool valid = true;
};

Command planarCommand(const gz::msgs::Twist &msg, const Twist &twist) {
  const auto &time = msg.header().stamp();
  bool body = false;
  for (const auto &item : msg.header().data()) {
    if (item.key() == "frame_id") {
      if (body || item.value_size() != 1 || item.value(0) != "base_link")
        return {{}, {}, false};
      body = true;
    }
  }
  if (!body || time.sec() < 0 || time.sec() > 2147483647 ||
      time.nsec() < 0 || time.nsec() >= 1000000000 ||
      !twist.linear.IsFinite() || !twist.angular.IsFinite() ||
      twist.linear.Z() != 0 || twist.angular.X() != 0 || twist.angular.Y() != 0)
    return {{}, {}, false};
  return {twist, std::chrono::seconds(time.sec()) + std::chrono::nanoseconds(time.nsec())};
}
}  // namespace

class MotionSystem final : public System, public ISystemConfigure,
                           public ISystemPreUpdate, public ISystemReset {
  Link link;
  double speed, acceleration, deceleration, rate, angularAccel, timeout, pitchLimit;
  double commandPeriod, remaining = 0;
  Twist target, reference, world;
  std::optional<Duration> lastCommand, lastStep;
  std::mutex mutex;
  std::optional<Command> pending;
  gz::transport::Node node;
  bool platform = false;
  gz::transport::Node::Publisher appliedPub, statusPub;
  std::optional<Duration> lastFeedback, lastStamp;
  std::string status = "waiting";

  void receive(const gz::msgs::Twist &msg) {
    const auto &v = msg.linear();
    const auto &w = msg.angular();
    Twist cmd{{v.x(), v.y(), v.z()}, {w.x(), w.y(), w.z()}};
    if (!platform && (!cmd.linear.IsFinite() || !cmd.angular.IsFinite())) return;
    std::lock_guard<std::mutex> lock(mutex);
    pending = platform ? planarCommand(msg, cmd) : Command{cmd};
  }

  void brake(const char *reason) {
    lastCommand.reset();
    target = reference = {};
    remaining = 0;
    status = reason;
  }

  void accept(const Command &cmd, Duration now) {
    if (platform) {
      if (!cmd.valid || cmd.stamp <= Duration::zero() || cmd.stamp > now ||
          std::chrono::duration<double>(now - cmd.stamp).count() >= timeout) {
        brake("rejected");
        return;
      }
      // A replay must never extend the command's lifetime.
      if (lastStamp && cmd.stamp <= *lastStamp) return;
      lastStamp = cmd.stamp;
    }
    lastCommand = platform ? cmd.stamp : now;
    target = {limit(cmd.twist.linear, speed), limit(cmd.twist.angular, rate)};
    remaining = commandPeriod;
    status = "active";
  }

  void feedback(Duration now) {
    if (lastFeedback && now - *lastFeedback < std::chrono::milliseconds(20)) return;
    lastFeedback = now;
    gz::msgs::Twist msg;
    auto *header = msg.mutable_header();
    const auto sec = std::chrono::duration_cast<std::chrono::seconds>(now);
    header->mutable_stamp()->set_sec(sec.count());
    header->mutable_stamp()->set_nsec(
        std::chrono::duration_cast<std::chrono::nanoseconds>(now - sec).count());
    auto *frame = header->add_data();
    frame->set_key("frame_id");
    frame->add_value("base_link");
    msg.mutable_linear()->set_x(reference.linear.X());
    msg.mutable_linear()->set_y(reference.linear.Y());
    msg.mutable_angular()->set_z(reference.angular.Z());
    appliedPub.Publish(msg);
    gz::msgs::StringMsg state;
    state.set_data(status);
    statusPub.Publish(state);
  }

  // Pitch rate is the projection of world angular velocity onto horizontal
  // left. Reserve acceleration for the rotation of that axis during yaw.
  Vec angularStep(const gz::math::Quaterniond &q, const Vec &goal, double dt) const {
    const Vec axis(-std::sin(q.Yaw()), std::cos(q.Yaw()), 0);
    const double pitch = q.Pitch();
    const double step = angularAccel * dt;
    const double brake = angularAccel - rate * rate / (2 * std::cos(pitchLimit));
    auto allowed = [=](double distance) {
      const double margin = brake * dt;
      return std::sqrt(margin * margin + 2 * brake * std::max(0., distance)) - margin;
    };
    const Vec delta = limit(goal - world.angular, step);
    const double next = axis.Dot(world.angular + delta);
    const double safe = std::clamp(next, -allowed(pitchLimit + pitch), allowed(pitchLimit - pitch));
    if (next == safe) return world.angular + delta;

    // Give pitch braking priority, keeping the whole acceleration inside the ball.
    const double dp = std::clamp(safe - axis.Dot(world.angular), -step, step);
    const Vec tangent = delta - axis * delta.Dot(axis);
    return limit(world.angular + axis * dp +
                 limit(tangent, std::sqrt(std::max(0., step * step - dp * dp))), rate);
  }

 public:
  void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &params,
                 EntityComponentManager &ecm, EventManager &) override {
    link = Link(Model(entity).LinkByName(ecm, "lidar_link"));
    if (!link.Valid(ecm)) throw std::runtime_error("MotionSystem requires lidar_link");
    auto positive = [&](const std::string &key) {
      const auto [value, found] = params->Get<double>(key, 0.);
      if (!found || !std::isfinite(value) || value <= 0)
        throw std::runtime_error("Invalid MotionSystem parameter: " + key);
      return value;
    };
    speed = positive("max_linear_speed");
    acceleration = positive("max_linear_acceleration");
    deceleration = positive("max_linear_deceleration");
    rate = positive("max_angular_speed");
    angularAccel = positive("max_angular_acceleration");
    commandPeriod = positive("command_period");
    timeout = positive("command_timeout");
    pitchLimit = GZ_DTOR(positive("max_pitch_deg"));
    if (pitchLimit >= GZ_PI_2 || angularAccel <= rate * rate / (2 * std::cos(pitchLimit)))
      throw std::runtime_error("Insufficient angular acceleration for pitch limit");
    const char *mode = std::getenv("NAVLAB_SIM_CONTROL");
    platform = mode && std::string(mode) == "platform";
    if (platform) {
      appliedPub = node.Advertise<gz::msgs::Twist>("/platform/applied_velocity");
      statusPub = node.Advertise<gz::msgs::StringMsg>("/platform/status");
      if (!appliedPub || !statusPub) throw std::runtime_error("Cannot publish platform feedback");
    }
    const auto topic = platform ? "/platform/cmd_vel" : params->Get<std::string>("topic");
    if (!node.Subscribe(topic, &MotionSystem::receive, this))
      throw std::runtime_error("MotionSystem could not subscribe to velocity commands");
  }

  void Reset(const UpdateInfo &, EntityComponentManager &ecm) override {
    std::lock_guard<std::mutex> lock(mutex);
    pending.reset();
    lastStamp.reset();
    lastFeedback.reset();
    lastStep.reset();
    brake("waiting");
    world = {};
    link.SetLinearVelocity(ecm, {});
    link.SetAngularVelocity(ecm, {});
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (info.dt < Duration::zero() || (lastStep && info.simTime < *lastStep))
      return Reset(info, ecm);
    if (info.paused || info.dt == Duration::zero()) return;
    lastStep = info.simTime;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (pending) {
        accept(*pending, info.simTime);
        pending.reset();
      }
    }
    if (lastCommand && std::chrono::duration<double>(info.simTime - *lastCommand).count() >= timeout) {
      brake("timeout");
    }

    // Interpolate small target changes over a command period. With only a
    // hard acceleration cap, small steps would alternate braking and coasting.
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (remaining > dt) {
      reference.linear += (target.linear - reference.linear) * (dt / remaining);
      reference.angular += (target.angular - reference.angular) * (dt / remaining);
      remaining -= dt;
    } else {
      reference = target;
      remaining = 0;
    }
    const auto q = worldPose(link.Entity(), ecm).Rot();
    // Rotate the desired body twist every step. Limiting the world increment
    // accounts for omega x v even when the body command remains constant.
    const Vec goal = q.RotateVector(reference.linear);
    const Vec dv = goal - world.linear;
    const double a = dv.Dot(world.linear) < 0 ? deceleration : acceleration;
    world.linear += limit(dv, a * dt);
    world.angular = angularStep(q, q.RotateVector(reference.angular), dt);
    // Start the next interpolation at the applied twist, even during saturation.
    reference = {q.RotateVectorReverse(world.linear), q.RotateVectorReverse(world.angular)};
    link.SetLinearVelocity(ecm, reference.linear);
    link.SetAngularVelocity(ecm, reference.angular);
    if (platform) feedback(info.simTime);
  }
};
}  // namespace navlab

GZ_ADD_PLUGIN(navlab::MotionSystem, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
