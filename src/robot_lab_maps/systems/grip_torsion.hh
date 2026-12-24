// Copyright 2026 Robot Lab contributors. SPDX-License-Identifier: Apache-2.0
// Torsional friction of a pinch grip about the closing axis (ROADMAP R5.7).
//
// DART's contacts are rigid points without torsional friction. Along the line
// where a finger pad touches a part they are redundant, and the solver may put
// the whole squeeze on one of them: a part held beside its centre of mass then
// swings about that point until it meets the palm (2026-12-24). Real pads have
// an area. This adds its friction torque, at most
//   coefficient [m] * squeeze force [N] per finger,
// which is MuJoCo's torsional friction (geom friction[1], 0.005 m by default).
// It acts between the fingers and a link that both of them touch, resists
// rotation about the closing axis only, and slips beyond its limit.
#pragma once
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <vector>

#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/gazebo/components/Inertial.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/math/Pose3.hh>

namespace robot_lab {

class GripTorsion {
 public:
  // The two finger links, the closing axis in the first one's frame.
  void Configure(ignition::gazebo::EntityComponentManager &ecm, const std::vector<ignition::gazebo::Entity> &links,
                 const ignition::math::Vector3d &closing, double torque) {
    if (links.size() != 2 || !(torque > 0) || !(closing.Length() > 0))
      throw std::runtime_error("robot_lab::GripTorsion needs two finger links, a closing axis and a torque > 0");
    this->fingers = links;
    this->axis = closing.Normalized();
    this->limit = 2.0 * torque;
    for (const auto link : links)
      for (const auto collision : ignition::gazebo::Link(link).Collisions(ecm))
        if (!ecm.Component<ignition::gazebo::components::ContactSensorData>(collision))
          ecm.CreateComponent(collision, ignition::gazebo::components::ContactSensorData());
  }

  void Update(ignition::gazebo::EntityComponentManager &ecm, double dt, bool squeezing) {
    const auto part = squeezing && dt > 0 ? this->Held(ecm) : ignition::gazebo::kNullEntity;
    if (part == ignition::gazebo::kNullEntity) {
      this->held = part;
      return;
    }
    const auto finger = ignition::gazebo::worldPose(this->fingers[0], ecm);
    const auto pose = ignition::gazebo::worldPose(part, ecm);
    const auto relative = finger.Rot().Inverse() * pose.Rot();
    if (part != this->held) {
      this->held = part;
      this->previous = relative;
      this->strain = 0.0;
    }
    // Turn about the closing axis since the last step.
    auto turn = relative * this->previous.Inverse();
    if (turn.W() < 0) turn = -turn;
    const double step = 2.0 * (turn.X() * this->axis.X() + turn.Y() * this->axis.Y() + turn.Z() * this->axis.Z());
    this->previous = relative;
    // Stiff enough to hold and soft enough for one explicit step.
    const auto direction = finger.Rot().RotateVector(this->axis);
    const double inertia = this->Inertia(ecm, part, pose, direction);
    if (!(inertia > 0)) return;
    const double stiffness = 0.1 * inertia / (dt * dt), damping = 0.5 * inertia / dt;
    this->strain = std::clamp(this->strain + step, -this->limit / stiffness, this->limit / stiffness);
    const double torque = std::clamp(-stiffness * this->strain - damping * step / dt, -this->limit, this->limit);
    const ignition::math::Vector3d none;
    ignition::gazebo::Link(part).AddWorldWrench(ecm, none, direction * torque);
    for (const auto link : this->fingers)
      ignition::gazebo::Link(link).AddWorldWrench(ecm, none, direction * (-0.5 * torque));
  }

 private:
  // The one link both fingers touch, or none.
  ignition::gazebo::Entity Held(const ignition::gazebo::EntityComponentManager &ecm) const {
    std::set<ignition::gazebo::Entity> common;
    for (std::size_t i = 0; i < this->fingers.size(); ++i) {
      std::set<ignition::gazebo::Entity> touched;
      for (const auto collision : ignition::gazebo::Link(this->fingers[i]).Collisions(ecm)) {
        const auto data = ecm.Component<ignition::gazebo::components::ContactSensorData>(collision);
        if (!data) continue;
        for (const auto &contact : data->Data().contact()) {
          const auto other = contact.collision1().id() == collision ? contact.collision2().id() : contact.collision1().id();
          const auto parent = ecm.Component<ignition::gazebo::components::ParentEntity>(other);
          if (parent && (i == 0 || common.count(parent->Data()))) touched.insert(parent->Data());
        }
      }
      common = touched;
    }
    for (const auto link : this->fingers) common.erase(link);
    return common.size() == 1 ? *common.begin() : ignition::gazebo::kNullEntity;
  }

  // Of the part about the closing axis through its centre of mass: the least it can be.
  double Inertia(const ignition::gazebo::EntityComponentManager &ecm, ignition::gazebo::Entity part,
                 const ignition::math::Pose3d &pose, const ignition::math::Vector3d &direction) const {
    const auto inertial = ecm.Component<ignition::gazebo::components::Inertial>(part);
    if (!inertial) return 0.0;
    const auto centre = pose * inertial->Data().Pose();
    const auto local = centre.Rot().RotateVectorReverse(direction);
    return local.Dot(inertial->Data().MassMatrix().Moi() * local);
  }

  std::vector<ignition::gazebo::Entity> fingers;
  ignition::math::Vector3d axis;
  ignition::math::Quaterniond previous;
  ignition::gazebo::Entity held{ignition::gazebo::kNullEntity};
  double limit{0.0};
  double strain{0.0};
};
}  // namespace robot_lab
