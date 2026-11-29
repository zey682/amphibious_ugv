#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <sstream>
#include <gz/math/Vector3.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace amphibious {
class WaterSystem : public gz::sim::System,
                    public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &) override {
    const gz::sim::Model model(entity);
    link_ = gz::sim::Link(model.LinkByName(ecm, sdf->Get<std::string>("link")));
    if (!link_.Valid(ecm)) throw std::runtime_error("WaterSystem: missing hull link");
    link_.EnableVelocityChecks(ecm);
    size_ = sdf->Get<gz::math::Vector3d>("hull_size");
    center_ = sdf->Get<gz::math::Vector3d>("hull_center");
    level_ = sdf->Get<double>("water_level");
    density_ = sdf->Get<double>("fluid_density");
    separation_ = sdf->Get<double>("thruster_separation");
    thruster_height_ = sdf->Get<double>("thruster_height", 0.13).first;
    immersion_depth_ = sdf->Get<double>("thruster_immersion_depth", 0.08).first;
    std::istringstream limits(sdf->Get<std::string>("water_bounds"));
    limits >> xmin_ >> xmax_ >> ymin_ >> ymax_;
    if (!limits || size_.Min() <= 0 || density_ <= 0 || xmin_ >= xmax_ || ymin_ >= ymax_)
      throw std::runtime_error("WaterSystem: invalid water geometry");
    node_.Subscribe("/amphibious/thruster_forces", &WaterSystem::OnThrust, this);
    fraction_pub_ = node_.Advertise<gz::msgs::Double>("/amphibious/submerged_fraction");
    force_pub_ = node_.Advertise<gz::msgs::Double>("/amphibious/buoyancy_n");
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    const double now = std::chrono::duration<double>(info.simTime).count();
    double command_left, command_right;
    {
      std::lock_guard<std::mutex> guard(mutex_);
      if (now < previous_time_) { left_ = right_ = 0; fresh_ = false; enabled_ = false; }
      if (fresh_) { command_time_ = now; fresh_ = false; }
      const bool active = enabled_ && now - command_time_ <= 0.5;
      command_left = active ? left_ : 0;
      command_right = active ? right_ : 0;
    }
    previous_time_ = now;
    const auto pose = link_.WorldPose(ecm);
    const auto velocity = link_.WorldLinearVelocity(ecm);
    const auto angular = link_.WorldAngularVelocity(ecm);
    if (!pose || !velocity || !angular) return;
    // Vertical column quadrature approximates partial submersion at moderate tilt.
    // Each force uses its own application point, retaining roll/pitch restoration.
    constexpr int nx = 10, ny = 6, nz = 6;
    const double dz = size_.Z() / nz;
    const double volume = size_.X() * size_.Y() * size_.Z() / (nx * ny * nz);
    double wet_volume = 0, buoyancy = 0;
    for (int ix = 0; ix < nx; ++ix) for (int iy = 0; iy < ny; ++iy)
      for (int iz = 0; iz < nz; ++iz) {
        gz::math::Vector3d local = center_ + gz::math::Vector3d(
          size_.X() * ((ix + 0.5) / nx - 0.5),
          size_.Y() * ((iy + 0.5) / ny - 0.5),
          size_.Z() * ((iz + 0.5) / nz - 0.5));
        const auto world = pose->Pos() + pose->Rot().RotateVector(local);
        if (!InWater(world)) continue;
        const double fraction = std::clamp((level_ - world.Z()) / dz + 0.5, 0.0, 1.0);
        if (fraction <= 0) continue;
        const double displaced = volume * fraction;
        const double force = density_ * 9.81 * displaced;
        wet_volume += displaced; buoyancy += force;
        const auto point_velocity = *velocity + angular->Cross(pose->Rot().RotateVector(local));
        // The per-volume vertical term dissipates heave without imposing a pose.
        link_.AddWorldForce(ecm, gz::math::Vector3d(0, 0,
          force - 650.0 * displaced * point_velocity.Z()), local);
      }
    const double fraction = wet_volume / (size_.X() * size_.Y() * size_.Z());
    if (fraction > 0) {
      const auto body_v = pose->Rot().RotateVectorReverse(*velocity);
      const auto body_w = pose->Rot().RotateVectorReverse(*angular);
      const gz::math::Vector3d drag_body(
        -wet_volume * (80 * body_v.X() + 120 * std::abs(body_v.X()) * body_v.X()),
        -wet_volume * (180 * body_v.Y() + 300 * std::abs(body_v.Y()) * body_v.Y()), 0);
      link_.AddWorldForce(ecm, pose->Rot().RotateVector(drag_body));
      link_.AddWorldWrench(ecm, gz::math::Vector3d::Zero,
        pose->Rot().RotateVector(gz::math::Vector3d(
          -50 * fraction * body_w.X(), -70 * fraction * body_w.Y(), -35 * fraction * body_w.Z())));
      for (int side : {-1, 1}) {
        const gz::math::Vector3d point(-size_.X()/2, side*separation_/2, thruster_height_);
        const auto world = pose->Pos() + pose->Rot().RotateVector(point);
        const double immersed = InWater(world) ? std::clamp((level_ - world.Z()) / immersion_depth_, 0.0, 1.0) : 0;
        // ROS generates force from measured GNSS/IMU odometry. This physics
        // system only applies the requested force at each propeller position.
        const double thrust = (side > 0 ? command_left : command_right) * immersed;
        link_.AddWorldForce(ecm, pose->Rot().RotateVector(gz::math::Vector3d(thrust,0,0)), point);
      }
    }
    if (now - last_publish_ >= 0.05 || now < last_publish_) {
      gz::msgs::Double msg; msg.set_data(fraction); fraction_pub_.Publish(msg);
      msg.set_data(buoyancy); force_pub_.Publish(msg); last_publish_ = now;
    }
  }
 private:
  bool InWater(const gz::math::Vector3d &p) const {
    return p.X() >= xmin_ && p.X() <= xmax_ && p.Y() >= ymin_ && p.Y() <= ymax_;
  }
  void OnThrust(const gz::msgs::Vector3d &msg) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!std::isfinite(msg.x()) || !std::isfinite(msg.y()) || !std::isfinite(msg.z())) return;
    left_ = std::clamp(msg.x(), -100.0, 100.0);
    right_ = std::clamp(msg.y(), -100.0, 100.0);
    enabled_ = msg.z() > 0.5;
    fresh_ = true;
  }
  gz::sim::Link link_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher fraction_pub_, force_pub_;
  gz::math::Vector3d size_, center_;
  std::mutex mutex_;
  double thruster_height_{0.13}, immersion_depth_{0.08};
  double level_{0.35}, density_{1000}, separation_{0.54};
  double xmin_{8}, xmax_{18}, ymin_{-4}, ymax_{4};
  double left_{0}, right_{0}, command_time_{-1}, previous_time_{0}, last_publish_{-1};
  bool fresh_{false}, enabled_{false};
};
}
GZ_ADD_PLUGIN(amphibious::WaterSystem, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
