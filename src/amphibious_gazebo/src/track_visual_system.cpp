#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/math/Color.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Visual.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Material.hh>
#include <sdf/Visual.hh>

namespace amphibious {
namespace {
constexpr double kPi = 3.14159265358979323846;
struct Sample { double travel{0}; double velocity{0}; double stamp{-1}; bool valid{false}; };
struct MovingPad { gz::sim::Entity pad; gz::sim::Entity grouser; double offset; };
struct Wheel { double x; double z; double radius; std::vector<gz::sim::Entity> spokes; };
struct Belt { gz::sim::Entity link; std::string name; int outward; std::vector<MovingPad> pads; std::vector<Wheel> wheels; };
}

/// Visual articulation driven by TrackController's limited surface travel.
/// Physical traction remains in the existing continuous track collision model.
class TrackVisualSystem : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &config,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &events) override {
    const gz::sim::Model model(entity);
    model_name_ = model.Name(ecm);
    radius_ = config->Get<double>("path_radius", 0.176).first;
    half_length_ = config->Get<double>("half_straight_length", 0.60).first;
    width_ = config->Get<double>("track_width", 0.18).first;
    scale_ = config->Get<double>("scale", 1.0).first;
    pad_count_ = config->Get<unsigned int>("pad_count", 36).first;
    update_rate_ = config->Get<double>("update_rate", 25.0).first;
    const bool replace = config->Get<bool>("replace_track_visuals", true).first;
    if (radius_ <= 0 || half_length_ <= 0 || width_ <= 0 || scale_ <= 0 ||
        pad_count_ < 12 || pad_count_ > 120 || update_rate_ <= 0)
      throw std::runtime_error("TrackVisualSystem: invalid belt geometry");
    radius_ *= scale_; half_length_ *= scale_; width_ *= scale_;
    length_ = 4 * half_length_ + 2 * kPi * radius_;
    gz::sim::SdfEntityCreator creator(ecm, events);
    for (int index = 0; index < 2; ++index) {
      auto &belt = belts_[index];
      belt.name = index == 0 ? "left_track" : "right_track";
      belt.outward = index == 0 ? 1 : -1;
      belt.link = model.LinkByName(ecm, belt.name);
      if (belt.link == gz::sim::kNullEntity)
        throw std::runtime_error("TrackVisualSystem: missing " + belt.name);
      if (replace) {
        const auto old_visuals = ecm.EntitiesByComponents(
            gz::sim::components::Visual(), gz::sim::components::ParentEntity(belt.link));
        for (const auto old_visual : old_visuals) ecm.RequestRemoveEntity(old_visual);
      }
      const double pitch = length_ / pad_count_;
      for (unsigned int i = 0; i < pad_count_; ++i) {
        const auto suffix = belt.name + "_pad_" + std::to_string(i);
        const auto pose = PathPose(i * pitch, 0);
        const auto pad = AddBox(creator, belt.link, suffix,
            {pitch * 0.87, width_ * 1.04, 0.025 * scale_}, pose,
            {0.105f, 0.115f, 0.125f, 1});
        // Individual raised grousers make circulation visible under flat light.
        const auto color = i % 9 == 0 ? gz::math::Color(0.72f, 0.45f, 0.12f, 1)
                                     : gz::math::Color(0.31f, 0.34f, 0.36f, 1);
        const auto grouser = AddBox(creator, belt.link, suffix + "_grouser",
            {0.028 * scale_, width_ * 1.13, 0.012 * scale_},
            PathPose(i * pitch, 0.018 * scale_), color);
        belt.pads.push_back({pad, grouser, i * pitch});
      }
      // Two end idlers and four inner road wheels, all in the same track frame.
      for (int i = 0; i < 6; ++i) {
        const bool end = i == 0 || i == 5;
        const double x = end ? (i == 0 ? -half_length_ : half_length_)
                             : half_length_ * (-0.6 + 0.4 * (i - 1));
        const double wheel_radius = end ? radius_ - 0.013 * scale_ : radius_ * 0.77;
        const double z = end ? 0 : -0.03 * scale_;
        AddCylinder(creator, belt.link, belt.name + "_wheel_" + std::to_string(i),
            wheel_radius, width_ * 0.76, {x, 0, z, kPi / 2, 0, 0},
            {0.065f, 0.075f, 0.085f, 1});
        Wheel wheel{x, z, wheel_radius, {}};
        for (int spoke = 0; spoke < 3; ++spoke) {
          const double angle = spoke * kPi / 3;
          wheel.spokes.push_back(AddBox(creator, belt.link,
              belt.name + "_wheel_" + std::to_string(i) + "_spoke_" + std::to_string(spoke),
              {1.65 * wheel_radius, 0.012 * scale_, 0.025 * scale_},
              {x, belt.outward * width_ * 0.40, z, 0, angle, 0},
              {0.46f, 0.49f, 0.52f, 1}));
        }
        AddCylinder(creator, belt.link, belt.name + "_hub_" + std::to_string(i),
            wheel_radius * 0.22, width_ * 0.87,
            {x, 0, z, kPi / 2, 0, 0}, {0.59f, 0.37f, 0.14f, 1});
        belt.wheels.push_back(wheel);
      }
      const auto topic = "/model/" + model_name_ + "/link/" + belt.name + "/odometry";
      if (!node_.Subscribe<gz::msgs::Odometry>(topic, [this, index](const gz::msgs::Odometry &message) {
            const double travel = message.pose().position().x();
            const double velocity = message.twist().linear().x();
            if (!std::isfinite(travel) || !std::isfinite(velocity)) return;
            std::lock_guard<std::mutex> lock(mutex_);
            samples_[index] = {travel, velocity,
                message.header().stamp().sec() + message.header().stamp().nsec() * 1e-9, true};
          })) throw std::runtime_error("TrackVisualSystem: subscription failed for " + topic);
    }
    state_pub_ = node_.Advertise<gz::msgs::StringMsg>("/amphibious/track_visual_state");
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (info.paused) return;
    if (now < last_update_) last_update_ = -1;
    if (now - last_update_ < 1.0 / update_rate_) return;
    last_update_ = now;
    std::array<Sample, 2> samples;
    { std::lock_guard<std::mutex> lock(mutex_); samples = samples_; }
    for (int index = 0; index < 2; ++index) {
      const auto &sample = samples[index];
      if (!sample.valid) continue;
      // Short interpolation between the controller's actual 50Hz travel samples.
      // Stale streams hold their final position and never invent continuing motion.
      const double age = now - sample.stamp;
      const double travel = sample.travel + ((age >= 0 && age <= 0.08) ? sample.velocity * age : 0);
      auto &belt = belts_[index];
      for (const auto &pad : belt.pads) {
        SetPose(ecm, pad.pad, PathPose(pad.offset + travel, 0));
        SetPose(ecm, pad.grouser, PathPose(pad.offset + travel, 0.018 * scale_));
      }
      for (const auto &wheel : belt.wheels) {
        const double spin = std::remainder(travel / wheel.radius, 2 * kPi);
        for (std::size_t spoke = 0; spoke < wheel.spokes.size(); ++spoke)
          SetPose(ecm, wheel.spokes[spoke],
              {wheel.x, belt.outward * width_ * 0.40, wheel.z, 0, spin + spoke * kPi / 3, 0});
      }
    }
    if (now < last_state_ || now - last_state_ >= 0.2) {
      std::ostringstream text;
      text << "{\"sim_time_s\":" << now << ",\"pad_count_per_side\":" << pad_count_
           << ",\"path_length_m\":" << length_ << ",\"source\":\"TrackController limited travel\"";
      for (int index = 0; index < 2; ++index)
        text << ",\"" << belts_[index].name << "\":{\"valid\":" << (samples[index].valid ? "true" : "false")
             << ",\"travel_m\":" << samples[index].travel << ",\"velocity_m_s\":" << samples[index].velocity << "}";
      text << "}";
      gz::msgs::StringMsg message; message.set_data(text.str()); state_pub_.Publish(message);
      last_state_ = now;
    }
  }

 private:
  gz::math::Pose3d PathPose(double travel, double outward) const {
    double s = std::fmod(travel, length_); if (s < 0) s += length_;
    double x, z, tx, tz;
    const double straight = 2 * half_length_;
    if (s < straight) { x = half_length_ - s; z = -radius_; tx = -1; tz = 0; }
    else if ((s -= straight) < kPi * radius_) {
      const double angle = -kPi / 2 - s / radius_;
      x = -half_length_ + radius_ * std::cos(angle); z = radius_ * std::sin(angle);
      tx = std::sin(angle); tz = -std::cos(angle);
    } else if ((s -= kPi * radius_) < straight) {
      x = -half_length_ + s; z = radius_; tx = 1; tz = 0;
    } else {
      s -= straight; const double angle = kPi / 2 - s / radius_;
      x = half_length_ + radius_ * std::cos(angle); z = radius_ * std::sin(angle);
      tx = std::sin(angle); tz = -std::cos(angle);
    }
    // The path is clockwise in X/Z. The local pad +Z points outward.
    return {x - outward * tz, 0, z + outward * tx, 0, -std::atan2(tz, tx), 0};
  }
  static void SetPose(gz::sim::EntityComponentManager &ecm, gz::sim::Entity entity,
                      const gz::math::Pose3d &pose) {
    auto component = ecm.Component<gz::sim::components::Pose>(entity);
    if (!component) return;
    component->SetData(pose, [](const auto &a, const auto &b) { return a == b; });
    ecm.SetChanged(entity, gz::sim::components::Pose::typeId, gz::sim::ComponentState::PeriodicChange);
  }
  static gz::sim::Entity AddVisual(gz::sim::SdfEntityCreator &creator, gz::sim::Entity parent,
      const std::string &name, const sdf::Geometry &geometry,
      const gz::math::Pose3d &pose, const gz::math::Color &color) {
    sdf::Visual visual; visual.SetName("track_dynamic_" + name); visual.SetRawPose(pose);
    visual.SetGeom(geometry); visual.SetCastShadows(false);
    sdf::Material material; material.SetAmbient(color); material.SetDiffuse(color);
    material.SetSpecular({0.12f, 0.12f, 0.12f, 1}); visual.SetMaterial(material);
    const auto entity = creator.CreateEntities(&visual); creator.SetParent(entity, parent); return entity;
  }
  static gz::sim::Entity AddBox(gz::sim::SdfEntityCreator &creator, gz::sim::Entity parent,
      const std::string &name, const gz::math::Vector3d &size,
      const gz::math::Pose3d &pose, const gz::math::Color &color) {
    sdf::Box box; box.SetSize(size); sdf::Geometry geometry; geometry.SetType(sdf::GeometryType::BOX);
    geometry.SetBoxShape(box); return AddVisual(creator, parent, name, geometry, pose, color);
  }
  static gz::sim::Entity AddCylinder(gz::sim::SdfEntityCreator &creator, gz::sim::Entity parent,
      const std::string &name, double radius, double length,
      const gz::math::Pose3d &pose, const gz::math::Color &color) {
    sdf::Cylinder cylinder; cylinder.SetRadius(radius); cylinder.SetLength(length);
    sdf::Geometry geometry; geometry.SetType(sdf::GeometryType::CYLINDER); geometry.SetCylinderShape(cylinder);
    return AddVisual(creator, parent, name, geometry, pose, color);
  }
  std::string model_name_;
  std::array<Belt, 2> belts_{};
  std::array<Sample, 2> samples_{};
  std::mutex mutex_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher state_pub_;
  unsigned int pad_count_{36};
  double radius_{0.176}, half_length_{0.60}, width_{0.18}, scale_{1};
  double update_rate_{25}, length_{0}, last_update_{-1}, last_state_{-1};
};
}
GZ_ADD_PLUGIN(amphibious::TrackVisualSystem, gz::sim::System,
              amphibious::TrackVisualSystem::ISystemConfigure,
              amphibious::TrackVisualSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(amphibious::TrackVisualSystem, "amphibious::TrackVisualSystem")
