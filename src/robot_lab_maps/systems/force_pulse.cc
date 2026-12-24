// Copyright 2026 Robot Lab contributors. SPDX-License-Identifier: Apache-2.0
// One timed force pulse on a model's base link, for push and fall tests (ROADMAP R5.2).
//
// The stock ApplyLinkWrench system applies a wrench from the moment a message
// arrives until another one clears it, so its length would depend on wall-clock
// latency. This one follows simulation time and matches the MuJoCo and Isaac
// pulses: a world-axis force at the link's centre of mass.
#include <chrono>
#include <stdexcept>
#include <string>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/CanonicalLink.hh>
#include <ignition/gazebo/components/Inertial.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/math/Vector3.hh>
#include <ignition/plugin/Register.hh>

namespace robot_lab {
namespace gz = ignition::gazebo;

class ForcePulse final : public gz::System, public gz::ISystemConfigure, public gz::ISystemPreUpdate {
 public:
  void Configure(const gz::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::EntityComponentManager &, gz::EventManager &) override {
    this->model = sdf->Get<std::string>("model", "").first;
    this->force = sdf->Get<ignition::math::Vector3d>("force", ignition::math::Vector3d::Zero).first;
    this->start = sdf->Get<double>("start", 0.0).first;
    this->duration = sdf->Get<double>("duration", 0.0).first;
    if (this->model.empty() || !this->force.IsFinite() || !(this->duration > 0))
      throw std::runtime_error("robot_lab::ForcePulse needs a model, a finite force and a duration > 0");
  }

  void PreUpdate(const gz::UpdateInfo &info, gz::EntityComponentManager &ecm) override {
    if (info.paused) return;
    // The time at the start of this step, as in the other simulators.
    const double now = std::chrono::duration<double>(info.simTime - info.dt).count();
    if (now < this->start || now >= this->start + this->duration) return;
    if (this->link == gz::kNullEntity) {
      const auto entity = ecm.EntityByComponents(gz::components::Name(this->model), gz::components::Model());
      if (entity == gz::kNullEntity) return;
      const auto links = ecm.ChildrenByComponents(entity, gz::components::CanonicalLink());
      if (links.empty()) return;
      this->link = links.front();
      ignmsg << "Robot Lab force pulse on " << this->model << ": " << this->force << " N from "
             << now << " s" << std::endl;
    }
    // Link::AddWorldForce does nothing without a WorldPose component (2026-12-24), so the
    // centre of mass is placed here.
    const auto inertial = ecm.Component<gz::components::Inertial>(this->link);
    if (!inertial) return;
    const auto arm = gz::worldPose(this->link, ecm).Rot().RotateVector(inertial->Data().Pose().Pos());
    gz::Link(this->link).AddWorldWrench(ecm, this->force, arm.Cross(this->force));
  }

 private:
  std::string model;
  ignition::math::Vector3d force;
  double start{0.0};
  double duration{0.0};
  gz::Entity link{gz::kNullEntity};
};
}  // namespace robot_lab

IGNITION_ADD_PLUGIN(robot_lab::ForcePulse, ignition::gazebo::System,
                    robot_lab::ForcePulse::ISystemConfigure, robot_lab::ForcePulse::ISystemPreUpdate)
