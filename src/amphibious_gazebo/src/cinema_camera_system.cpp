#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/Element.hh>

namespace amphibious {
namespace {

struct CameraShot {
  bool world_birdseye;
  double cam_x;
  double cam_y;
  double cam_z;
  double look_x;
  double look_y;
  double look_z;
};

CameraShot selectMissionShot(double vx) {
  // 1. Muddy start: front-quarter close-up showing 8-camera rack & bow stereo RGB-D
  if (vx < -12.5) {
    return {false, 2.55, -1.75, 1.18, 0.0, 0.0, 0.48};
  }
  // 2. Off-road hills: rear-quarter chase view toward broken bridge & river
  if (vx < -3.0) {
    return {false, -3.20, -2.15, 1.95, 1.30, 0.0, 0.45};
  }
  // 3. West bank ramp & water entry: right-side profile tracking hull submergence
  if (vx < 5.8) {
    return {false, 0.45, -3.35, 1.18, 0.0, 0.0, 0.35};
  }
  // 4. River crossing around drifting logs: high bird's-eye overhead view
  if (vx < 16.8) {
    return {true, -1.80, -0.80, 13.80, 1.60, 0.0, 0.20};
  }
  // 5. Stern propulsion approaching east shore: rear-left thruster wake close-up
  if (vx < 24.5) {
    return {false, -2.50, 1.70, 1.28, 0.55, 0.0, 0.38};
  }
  // 6. East bank climb onto road: front-quarter climb close-up
  if (vx < 33.5) {
    return {false, 2.65, -1.85, 1.28, 0.0, 0.0, 0.44};
  }
  // 7. Urban street entry: street-corridor over-the-roof chase view
  if (vx < 48.5) {
    return {false, -2.85, -0.75, 1.72, 2.20, 0.0, 0.50};
  }
  // 8. Urban traffic cone detection & lane-change avoidance: high bird's-eye overhead
  if (vx < 58.8) {
    return {true, -1.40, -0.35, 14.60, 1.40, 0.0, 0.25};
  }
  // 9. Final urban goal arrival: front-quarter street close-up
  return {false, 2.55, -0.92, 1.25, 0.0, 0.0, 0.48};
}

CameraShot selectPatrolShot(double dist) {
  // 1. South street departure: front-quarter close-up on roof rack & yellow line
  if (dist < 8.5) {
    return {false, 2.45, -0.82, 1.22, 0.0, 0.0, 0.46};
  }
  // 2. Corner 1 & East street: high bird's-eye overhead view of 90-deg turn & block
  if (dist < 22.0) {
    return {true, -1.40, -1.10, 15.20, 0.80, 0.80, 0.25};
  }
  // 3. Corner 2 & North street: over-the-roof forward line-tracking chase
  if (dist < 38.5) {
    return {false, -2.75, -0.65, 1.68, 2.00, 0.0, 0.40};
  }
  // 4. Corner 3 & West riverfront street: open riverfront side-profile close-up
  if (dist < 52.0) {
    return {false, 0.45, -2.45, 1.18, 0.0, 0.0, 0.42};
  }
  // 5. Corner 4 loop closure: high bird's-eye overhead view of return turn
  if (dist < 60.5) {
    return {true, -1.40, -0.80, 14.80, 0.80, 0.40, 0.25};
  }
  // 6. Return to start point & auto-stop: front-quarter arrival close-up
  return {false, 2.40, -0.82, 1.24, 0.0, 0.0, 0.46};
}

}  // namespace

class CinemaCameraSystem : public gz::sim::System,
                           public gz::sim::ISystemConfigure,
                           public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &,
                 gz::sim::EventManager &) override {
    camera_entity_ = entity;
    if (sdf) {
      target_name_ = sdf->Get<std::string>("target_model", "amphibious").first;
      mode_ = sdf->Get<std::string>("mode", "mission").first;
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) {
      return;
    }
    if (target_entity_ == gz::sim::kNullEntity) {
      target_entity_ = ecm.EntityByComponents(
          gz::sim::components::Model(),
          gz::sim::components::Name(target_name_));
      if (target_entity_ == gz::sim::kNullEntity) {
        return;
      }
    }

    const auto *pose_comp = ecm.Component<gz::sim::components::Pose>(target_entity_);
    if (!pose_comp) {
      return;
    }
    const gz::math::Pose3d &vpose = pose_comp->Data();
    const gz::math::Vector3d &vpos = vpose.Pos();
    const double vyaw = vpose.Rot().Yaw();

    const double dt = std::clamp(
        std::chrono::duration<double>(info.dt).count(), 0.0005, 0.1);

    if (!initialized_) {
      prev_vpos_ = vpos;
      smooth_vpos_ = vpos;
      sin_yaw_ = std::sin(vyaw);
      cos_yaw_ = std::cos(vyaw);
    } else {
      const double step = std::hypot(vpos.X() - prev_vpos_.X(), vpos.Y() - prev_vpos_.Y());
      if (step < 1.0) {
        travel_distance_ += step;
      }
      prev_vpos_ = vpos;
      const double alpha_v = 1.0 - std::exp(-dt / 0.22);
      smooth_vpos_ += alpha_v * (vpos - smooth_vpos_);
      sin_yaw_ += alpha_v * (std::sin(vyaw) - sin_yaw_);
      cos_yaw_ += alpha_v * (std::cos(vyaw) - cos_yaw_);
    }

    const double syaw = std::atan2(sin_yaw_, cos_yaw_);
    const double cy = std::cos(syaw);
    const double sy = std::sin(syaw);

    const CameraShot shot = (mode_ == "patrol")
                                ? selectPatrolShot(travel_distance_)
                                : selectMissionShot(smooth_vpos_.X());

    gz::math::Vector3d desired_cam;
    gz::math::Vector3d desired_look;
    if (shot.world_birdseye) {
      desired_cam.Set(
          smooth_vpos_.X() + shot.cam_x,
          smooth_vpos_.Y() + shot.cam_y,
          smooth_vpos_.Z() + shot.cam_z);
      desired_look.Set(
          smooth_vpos_.X() + shot.look_x,
          smooth_vpos_.Y() + shot.look_y,
          smooth_vpos_.Z() + shot.look_z);
    } else {
      desired_cam.Set(
          smooth_vpos_.X() + cy * shot.cam_x - sy * shot.cam_y,
          smooth_vpos_.Y() + sy * shot.cam_x + cy * shot.cam_y,
          smooth_vpos_.Z() + shot.cam_z);
      desired_look.Set(
          smooth_vpos_.X() + cy * shot.look_x - sy * shot.look_y,
          smooth_vpos_.Y() + sy * shot.look_x + cy * shot.look_y,
          smooth_vpos_.Z() + shot.look_z);
    }

    if (!initialized_) {
      cam_pos_ = desired_cam;
      look_pos_ = desired_look;
      initialized_ = true;
    } else {
      const double alpha_cam = 1.0 - std::exp(-dt / 0.55);
      cam_pos_ += alpha_cam * (desired_cam - cam_pos_);
      look_pos_ += alpha_cam * (desired_look - look_pos_);
    }

    const gz::math::Vector3d dir = look_pos_ - cam_pos_;
    const double horiz = std::max(1e-4, std::hypot(dir.X(), dir.Y()));
    const double cam_yaw = std::atan2(dir.Y(), dir.X());
    const double cam_pitch = std::atan2(-dir.Z(), horiz);
    const gz::math::Pose3d cam_pose(
        cam_pos_, gz::math::Quaterniond(0.0, cam_pitch, cam_yaw));

    gz::sim::Model(camera_entity_).SetWorldPoseCmd(ecm, cam_pose);
  }

 private:
  gz::sim::Entity camera_entity_{gz::sim::kNullEntity};
  gz::sim::Entity target_entity_{gz::sim::kNullEntity};
  std::string target_name_{"amphibious"};
  std::string mode_{"mission"};
  bool initialized_{false};
  double travel_distance_{0.0};
  gz::math::Vector3d prev_vpos_;
  gz::math::Vector3d smooth_vpos_;
  double sin_yaw_{0.0};
  double cos_yaw_{1.0};
  gz::math::Vector3d cam_pos_;
  gz::math::Vector3d look_pos_;
};

}  // namespace amphibious

GZ_ADD_PLUGIN(amphibious::CinemaCameraSystem,
              gz::sim::System,
              amphibious::CinemaCameraSystem::ISystemConfigure,
              amphibious::CinemaCameraSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(amphibious::CinemaCameraSystem, "amphibious::CinemaCameraSystem")
