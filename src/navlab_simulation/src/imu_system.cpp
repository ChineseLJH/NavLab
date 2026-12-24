// VelocityControl sets the link velocity directly. Measure its change over each
// IMU interval in world coordinates, including acceleration during turns.
#include <chrono>
#include <cstdlib>
#include <optional>
#include <string>
#include <stdexcept>
#include <gz/plugin/Register.hh>
#include <gz/sensors/ImuSensor.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <sdf/Imu.hh>
#include <sdf/Noise.hh>
#include <sdf/Sensor.hh>

namespace navlab {
using namespace gz;
using namespace gz::sim;

class ImuSystem final : public System, public ISystemConfigure, public ISystemPostUpdate {
  using Duration = std::chrono::steady_clock::duration;
  static constexpr auto period = std::chrono::milliseconds(5);
  Link link;
  sensors::ImuSensor sensor;
  std::optional<Duration> last;
  math::Vector3d velocity;
  math::Pose3d previous;
  bool haveVelocity = false;

  static sdf::Noise white(double sigma) {
    sdf::Noise noise;
    noise.SetType(sdf::NoiseType::GAUSSIAN);
    noise.SetStdDev(sigma);
    return noise;
  }

 public:
  void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &params,
                 EntityComponentManager &ecm, EventManager &) override {
    link = Link(Model(entity).LinkByName(ecm, "lidar_link"));
    if (!link.Valid(ecm)) throw std::runtime_error("IMU requires lidar_link");
    link.EnableVelocityChecks(ecm);
    sdf::Imu imu;
    const char *profile = std::getenv("NAVLAB_IMU_PROFILE");
    if (profile && std::string(profile) == "mid360") {
      auto acc = white(params->Get<double>("accel_stddev"));
      auto gyro = white(params->Get<double>("gyro_stddev"));
      imu.SetLinearAccelerationXNoise(acc);
      imu.SetLinearAccelerationYNoise(acc);
      imu.SetLinearAccelerationZNoise(acc);
      imu.SetAngularVelocityXNoise(gyro);
      imu.SetAngularVelocityYNoise(gyro);
      imu.SetAngularVelocityZNoise(gyro);
    }
    sdf::Sensor config;
    config.SetType(sdf::SensorType::IMU);
    config.SetName("imu");
    config.SetTopic("/lidar/imu");
    config.SetUpdateRate(200);
    config.SetImuSensor(imu);
    if (!sensor.Load(config) || !sensor.Init()) throw std::runtime_error("Cannot initialize IMU");
    sensor.SetFrameId("lidar_link");
    sensor.SetGravity(World(worldEntity(ecm)).Gravity(ecm).value());
  }

  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override {
    if (info.paused) return;
    if (last && info.simTime <= *last) { last.reset(); haveVelocity = false; }
    if (last && info.simTime - *last < period) return;
    if (!last && info.simTime % period != Duration::zero()) return;
    const auto pose = link.WorldPose(ecm);
    const auto w = link.WorldAngularVelocity(ecm);
    if (!pose || !w) return;
    if (last) {
      const double dt = std::chrono::duration<double>(info.simTime - *last).count();
      // WorldLinearVelocity may remain stale when a link stops moving.
      // Position differences give the actual interval-average velocity even at rest.
      const auto v = (pose->Pos() - previous.Pos()) / dt;
      if (haveVelocity) {
        sensor.SetWorldPose(*pose);
        sensor.SetAngularVelocity(pose->Rot() == previous.Rot() ?
            math::Vector3d::Zero : pose->Rot().RotateVectorReverse(*w));
        // ImuSensor subtracts gravity in the sensor frame and adds per-axis noise.
        sensor.SetLinearAcceleration(pose->Rot().RotateVectorReverse((v - velocity) / dt));
        sensor.Update(info.simTime);
      }
      velocity = v;
      haveVelocity = true;
    }
    previous = *pose;
    last = info.simTime;
  }
};
}  // namespace navlab

GZ_ADD_PLUGIN(navlab::ImuSystem, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPostUpdate)
