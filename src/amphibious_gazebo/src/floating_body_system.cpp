#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/transport/Node.hh>

namespace amphibious {
/// Distributed buoyancy for a freely moving solid cylinder with local X axis.
/// Every force follows measured pose/velocity. The system never sets body pose.
class FloatingBodySystem : public gz::sim::System,
                           public gz::sim::ISystemConfigure,
                           public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &config,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &) override {
    const gz::sim::Model model(entity);
    name_ = model.Name(ecm);
    link_ = gz::sim::Link(model.LinkByName(ecm, config->Get<std::string>("link", "body").first));
    if (!link_.Valid(ecm)) throw std::runtime_error("FloatingBodySystem: missing cylinder link");
    link_.EnableVelocityChecks(ecm);
    radius_ = config->Get<double>("radius");
    length_ = config->Get<double>("length");
    level_ = config->Get<double>("water_level", 0.35).first;
    density_ = config->Get<double>("fluid_density", 1000.0).first;
    flow_ = config->Get<gz::math::Vector3d>("current", {0, 0.01, 0}).first;
    vertical_damping_ = config->Get<double>("vertical_damping_per_volume", 6000.0).first;
    linear_drag_ = config->Get<gz::math::Vector3d>("linear_drag", {6, 24, 0}).first;
    quadratic_drag_ = config->Get<gz::math::Vector3d>("quadratic_drag", {30, 100, 40}).first;
    angular_drag_ = config->Get<gz::math::Vector3d>("angular_drag", {1.5, 3, 3}).first;
    const auto inertia = ecm.Component<gz::sim::components::Inertial>(link_.Entity());
    if (!inertia) throw std::runtime_error("FloatingBodySystem: missing actual mass/inertia");
    mass_ = inertia->Data().MassMatrix().Mass();
    std::istringstream bounds(config->Get<std::string>("water_bounds"));
    bounds >> xmin_ >> xmax_ >> ymin_ >> ymax_;
    if (!bounds || radius_ <= 0 || length_ <= 0 || density_ <= 0 || mass_ <= 0 ||
        xmin_ >= xmax_ || ymin_ >= ymax_ || vertical_damping_ < 0 ||
        linear_drag_.Min() < 0 || quadratic_drag_.Min() < 0 || angular_drag_.Min() < 0)
      throw std::runtime_error("FloatingBodySystem: invalid physical parameters");
    constexpr double pi = 3.14159265358979323846;
    volume_ = pi * radius_ * radius_ * length_;
    if (mass_ >= density_ * volume_)
      throw std::runtime_error("FloatingBodySystem: configured cylinder cannot float in this fluid");
    // Equal-volume cylindrical quadrature: sqrt(radial area coordinate).
    // A narrow vertical smoothing band represents partial volume cells.
    constexpr int nx = 10, nr = 6, na = 24;
    for (int ix = 0; ix < nx; ++ix)
      for (int ir = 0; ir < nr; ++ir)
        for (int ia = 0; ia < na; ++ia) {
          const double radius = radius_ * std::sqrt((ir + 0.5) / nr);
          const double angle = 2 * pi * (ia + 0.5) / na;
          samples_.emplace_back(length_ * ((ix + 0.5) / nx - 0.5),
                                radius * std::cos(angle), radius * std::sin(angle));
        }
    sample_volume_ = volume_ / samples_.size();
    smoothing_height_ = radius_ / 6;
    telemetry_ = node_.Advertise<gz::msgs::StringMsg>("/" + name_ + "/hydrostatics");
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    const auto pose = link_.WorldPose(ecm);
    const auto velocity = link_.WorldLinearVelocity(ecm);
    const auto angular = link_.WorldAngularVelocity(ecm);
    if (!pose || !velocity || !angular) return;
    double displaced = 0;
    gz::math::Vector3d force(0, 0, 0), torque(0, 0, 0);
    const auto relative_velocity = *velocity - flow_;
    for (const auto &local : samples_) {
      const auto offset = pose->Rot().RotateVector(local);
      const auto world = pose->Pos() + offset;
      if (world.X() < xmin_ || world.X() > xmax_ || world.Y() < ymin_ || world.Y() > ymax_) continue;
      const double immersed = std::clamp((level_ - world.Z()) / smoothing_height_ + 0.5, 0.0, 1.0);
      if (immersed <= 0) continue;
      const double wet_volume = immersed * sample_volume_;
      displaced += wet_volume;
      const auto point_velocity = relative_velocity + angular->Cross(offset);
      const gz::math::Vector3d local_force(0, 0,
          density_ * 9.81 * wet_volume - vertical_damping_ * wet_volume * point_velocity.Z());
      force += local_force;
      torque += offset.Cross(local_force);
    }
    if (displaced > 0) {
      const double wet_gain = std::clamp(displaced / (mass_ / density_), 0.0, 2.0);
      const auto body_velocity = pose->Rot().RotateVectorReverse(relative_velocity);
      const auto body_angular = pose->Rot().RotateVectorReverse(*angular);
      gz::math::Vector3d drag, spin_drag;
      for (int axis = 0; axis < 3; ++axis) {
        drag[axis] = -wet_gain * (linear_drag_[axis] * body_velocity[axis] +
            quadratic_drag_[axis] * std::abs(body_velocity[axis]) * body_velocity[axis]);
        spin_drag[axis] = -wet_gain * angular_drag_[axis] * body_angular[axis];
      }
      force += pose->Rot().RotateVector(drag);
      torque += pose->Rot().RotateVector(spin_drag);
      link_.AddWorldWrench(ecm, force, torque);
    }
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (now < last_telemetry_ || now - last_telemetry_ >= 0.2) {
      const auto euler = pose->Rot().Euler();
      std::ostringstream stream;
      stream << "{\"sim_time_s\":" << now << ",\"model\":\"" << name_
             << "\",\"mass_kg\":" << mass_ << ",\"volume_m3\":" << volume_
             << ",\"displaced_volume_m3\":" << displaced
             << ",\"buoyancy_n\":" << density_ * 9.81 * displaced
             << ",\"submerged_fraction\":" << displaced / volume_
             << ",\"world_position_m\":[" << pose->Pos().X() << "," << pose->Pos().Y() << "," << pose->Pos().Z()
             << "],\"world_velocity_m_s\":[" << velocity->X() << "," << velocity->Y() << "," << velocity->Z()
             << "],\"rpy_rad\":[" << euler.X() << "," << euler.Y() << "," << euler.Z()
             << "],\"water_current_m_s\":[" << flow_.X() << "," << flow_.Y() << "," << flow_.Z()
             << "],\"force_n\":[" << force.X() << "," << force.Y() << "," << force.Z()
             << "],\"quadrature_samples\":" << samples_.size() << "}";
      gz::msgs::StringMsg message; message.set_data(stream.str()); telemetry_.Publish(message);
      last_telemetry_ = now;
    }
  }

 private:
  gz::sim::Link link_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher telemetry_;
  std::string name_;
  std::vector<gz::math::Vector3d> samples_;
  gz::math::Vector3d flow_, linear_drag_, quadratic_drag_, angular_drag_;
  double radius_{0}, length_{0}, volume_{0}, mass_{0}, level_{0.35}, density_{1000};
  double sample_volume_{0}, smoothing_height_{0}, vertical_damping_{6000};
  double xmin_{0}, xmax_{0}, ymin_{0}, ymax_{0}, last_telemetry_{-1};
};
}
GZ_ADD_PLUGIN(amphibious::FloatingBodySystem, gz::sim::System,
              amphibious::FloatingBodySystem::ISystemConfigure,
              amphibious::FloatingBodySystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(amphibious::FloatingBodySystem, "amphibious::FloatingBodySystem")
