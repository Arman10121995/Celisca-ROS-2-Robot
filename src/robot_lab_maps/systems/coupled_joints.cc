// Copyright 2026 Robot Lab contributors. SPDX-License-Identifier: Apache-2.0
// One motor driving several joints, for grippers whose fingers move together (ROADMAP R5.7).
//
// Fortress does not enforce URDF <mimic>, and two free finger servos that push
// against each other hold an object with no net force: the Panda's fingers
// carried parts up to 20 mm sideways (2026-12-24). This system replaces the
// per-joint JointPositionControllers of a coupled group. Every joint is a
// velocity servo within its own effort limit, as before; the group's common
// coordinate follows the position command and each joint is held to it:
//   follower = offset + multiplier * driver
// While something blocks the group its drive runs only slightly ahead of the
// measured speed. At full speed a joint could lag the group by drive / coupling
// before its command turned round: the 2F-85's knuckles floated 5 mrad apart
// and let a held cube slide along the pads (2026-12-25).
// With <stop_margin> the command stays that far inside every joint's limits.
// Held exactly on their stops, the Panda's open fingers jammed there or were
// thrown inwards by DART's limit constraint (2026-12-24).
// Without a <follower> it is a plain position servo with a finite gain:
// Fortress's JointPositionController ignores p_gain with use_velocity_commands
// and jumps to every new command within one step.
// With <initial_position> (of the driver) the group starts there instead of at
// zero, which lies outside some joints' ranges (the Franka FER's fourth).
// With <grip_torsion> two prismatic fingers also get the torsional friction of
// their grip while they squeeze; see grip_torsion.hh. They close towards lower
// positions, or with <grip_closing> 1 towards higher ones. A linkage gripper
// names its two pad links (<grip_pad>), their closing axis in the first one's
// frame (<grip_axis>) and the force they press with (<grip_force>, N).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/ChildLinkName.hh>
#include <ignition/gazebo/components/JointAxis.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointPositionReset.hh>
#include <ignition/gazebo/components/JointType.hh>
#include <ignition/gazebo/components/JointVelocityCmd.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/msgs/double.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

#include "grip_torsion.hh"

namespace robot_lab {
namespace gz = ignition::gazebo;

class CoupledJoints final : public gz::System, public gz::ISystemConfigure, public gz::ISystemPreUpdate {
 public:
  void Configure(const gz::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::EntityComponentManager &ecm, gz::EventManager &) override {
    gz::Model model(entity);
    const double margin = sdf->Get<double>("stop_margin", 0.0).first;
    if (!(margin >= 0)) throw std::runtime_error("robot_lab::CoupledJoints needs a stop_margin >= 0");
    double lowest = -std::numeric_limits<double>::infinity(), highest = -lowest;
    const auto add = [&](const std::string &name, double multiplier, double offset) {
      const auto joint = model.JointByName(ecm, name);
      if (joint == gz::kNullEntity) throw std::runtime_error("robot_lab::CoupledJoints: no joint " + name);
      if (!ecm.Component<gz::components::JointPosition>(joint))
        ecm.CreateComponent(joint, gz::components::JointPosition());
      this->joints.push_back({joint, multiplier, offset});
      const auto axis = ecm.Component<gz::components::JointAxis>(joint);
      if (!(margin > 0) || !axis || multiplier == 0) return;
      const auto tighten = [&](double inside, double &low, double &high) {
        const double first = (axis->Data().Lower() + inside - offset) / multiplier;
        const double second = (axis->Data().Upper() - inside - offset) / multiplier;
        low = std::max(low, std::min(first, second));
        high = std::min(high, std::max(first, second));
      };
      tighten(margin, this->lower, this->upper);
      tighten(0.0, lowest, highest);
    };
    add(sdf->Get<std::string>("joint_name"), 1.0, 0.0);
    // The const element API has no typed iteration, so read a clone.
    const auto copy = sdf->Clone();
    for (auto follower = copy->FindElement("follower"); follower; follower = follower->GetNextElement("follower"))
      add(follower->Get<std::string>("joint_name"), follower->Get<double>("multiplier", 1.0).first,
          follower->Get<double>("offset", 0.0).first);
    if (!(this->lower <= this->upper)) throw std::runtime_error("robot_lab::CoupledJoints: limits leave no room");
    if (sdf->HasElement("initial_position")) {
      const double initial = sdf->Get<double>("initial_position");
      if (!(initial >= lowest - 1e-9 && initial <= highest + 1e-9))
        throw std::runtime_error("robot_lab::CoupledJoints: initial_position outside the limits");
      // An open or closed gripper starts at a limit: keep it the margin away, like a command.
      this->initial = std::clamp(initial, this->lower, this->upper);
    }
    this->gain = sdf->Get<double>("p_gain", this->gain).first;
    this->coupling = sdf->Get<double>("coupling_gain", this->coupling).first;
    this->speed = sdf->Get<double>("max_speed", 0.0).first;
    const auto topic = sdf->Get<std::string>("topic", "").first;
    if (topic.empty() || !(this->speed > 0) || !(this->gain > 0) || !(this->coupling > 0))
      throw std::runtime_error("robot_lab::CoupledJoints needs a topic, max_speed > 0 and gains > 0");
    if (!this->node.Subscribe(topic, &CoupledJoints::OnCommand, this))
      throw std::runtime_error("robot_lab::CoupledJoints cannot subscribe to " + topic);
    if (const double torsion = sdf->Get<double>("grip_torsion", 0.0).first; torsion != 0.0)
      this->ConfigureTorsion(model, ecm, torsion, *copy);
    this->closing = sdf->Get<double>("grip_closing", this->closing).first;
    if (std::abs(this->closing) != 1.0) throw std::runtime_error("robot_lab::CoupledJoints: grip_closing is 1 or -1");
    ignmsg << "Robot Lab coupled joints: " << this->joints.size() << " joints on " << topic << std::endl;
  }

  void PreUpdate(const gz::UpdateInfo &info, gz::EntityComponentManager &ecm) override {
    if (info.paused) return;
    if (this->initial) {
      for (const auto &joint : this->joints)
        ecm.SetComponentData<gz::components::JointPositionReset>(
            joint.entity, {joint.offset + joint.multiplier * *this->initial});
      this->initial.reset();
      return;
    }
    // Common coordinate: the least-squares driver position over the group.
    double sum = 0.0, weight = 0.0;
    std::vector<double> measured;
    for (const auto &joint : this->joints) {
      const auto position = ecm.Component<gz::components::JointPosition>(joint.entity);
      if (!position || position->Data().empty()) return;
      measured.push_back(position->Data()[0]);
      sum += joint.multiplier * (measured.back() - joint.offset);
      weight += joint.multiplier * joint.multiplier;
    }
    const double common = sum / weight;
    double target;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      // Before the first command the group holds the position it started in.
      if (!this->target) this->target = common;
      target = std::clamp(*this->target, this->lower, this->upper);
    }
    double drive = std::clamp(this->gain * (target - common), -this->speed, this->speed);
    // A correction must not overshoot within one step.
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (this->joints.size() > 1 && dt > 0) {
      const double moved = this->previous ? (common - *this->previous) / dt : 0.0;
      const double lead = LEAD * this->speed;
      drive = drive > 0 ? std::min(drive, std::max(moved, 0.0) + lead) : std::max(drive, std::min(moved, 0.0) - lead);
      this->previous = common;
    }
    const double hold = dt > 0 ? std::min(this->coupling, 0.5 / dt) : this->coupling;
    for (std::size_t i = 0; i < this->joints.size(); ++i) {
      const auto &joint = this->joints[i];
      const double velocity = joint.multiplier * drive + hold * (joint.offset + joint.multiplier * common - measured[i]);
      ecm.SetComponentData<gz::components::JointVelocityCmd>(joint.entity, {velocity});
    }
    // Fingers blocked short of a closing command press with their full effort.
    if (this->torsion) this->torsion->Update(ecm, dt, this->closing * (target - common) > SQUEEZE);
  }

 private:
  struct Joint {
    gz::Entity entity;
    double multiplier;
    double offset;
  };

  static constexpr double LEAD = 0.05;  // of max_speed per step: a free group is at speed after 20 steps
  static constexpr double SQUEEZE = 0.001;  // m or rad between the command and blocked fingers

  void ConfigureTorsion(gz::Model &model, gz::EntityComponentManager &ecm, double coefficient, sdf::Element &sdf) {
    std::vector<gz::Entity> links;
    ignition::math::Vector3d axis;
    if (sdf.HasElement("grip_pad")) {
      for (auto pad = sdf.GetElement("grip_pad"); pad; pad = pad->GetNextElement("grip_pad")) {
        links.push_back(model.LinkByName(ecm, pad->Get<std::string>()));
        if (links.back() == gz::kNullEntity)
          throw std::runtime_error("robot_lab::CoupledJoints: no link " + pad->Get<std::string>());
      }
      axis = sdf.Get<ignition::math::Vector3d>("grip_axis", axis).first;
      const double force = sdf.Get<double>("grip_force", 0.0).first;
      if (!(coefficient > 0) || !(force > 0) || !std::isfinite(force))
        throw std::runtime_error("robot_lab::CoupledJoints: grip_pad needs grip_torsion and grip_force > 0");
      this->torsion.emplace();
      this->torsion->Configure(ecm, links, axis, coefficient * force);
      return;
    }
    double effort = std::numeric_limits<double>::infinity();
    for (const auto &joint : this->joints) {
      const auto type = ecm.Component<gz::components::JointType>(joint.entity);
      const auto data = ecm.Component<gz::components::JointAxis>(joint.entity);
      const auto child = ecm.Component<gz::components::ChildLinkName>(joint.entity);
      if (!type || type->Data() != sdf::JointType::PRISMATIC || !data || !child)
        throw std::runtime_error("robot_lab::CoupledJoints: grip_torsion needs prismatic fingers");
      links.push_back(model.LinkByName(ecm, child->Data()));
      if (links.back() == gz::kNullEntity) throw std::runtime_error("robot_lab::CoupledJoints: no link " + child->Data());
      if (links.size() == 1) {
        const auto pose = ecm.Component<gz::components::Pose>(joint.entity);
        axis = (pose ? pose->Data().Rot() : ignition::math::Quaterniond::Identity).RotateVector(data->Data().Xyz());
      }
      effort = std::min(effort, data->Data().Effort());
    }
    if (!(coefficient > 0) || !std::isfinite(effort))
      throw std::runtime_error("robot_lab::CoupledJoints: grip_torsion needs a coefficient > 0 and finite finger efforts");
    this->torsion.emplace();
    this->torsion->Configure(ecm, links, axis, coefficient * effort);
  }

  void OnCommand(const ignition::msgs::Double &message) {
    if (!std::isfinite(message.data())) return;
    std::lock_guard<std::mutex> lock(this->mutex);
    this->target = message.data();
  }

  std::vector<Joint> joints;
  ignition::transport::Node node;
  std::mutex mutex;
  std::optional<double> target;
  std::optional<double> initial;
  std::optional<double> previous;  // common coordinate one step ago
  double gain{20.0};
  double coupling{200.0};
  double speed{0.0};
  std::optional<GripTorsion> torsion;
  double closing{-1.0};  // sign of the finger motion that closes the grip
  double lower{-std::numeric_limits<double>::infinity()};  // of the driver, from every joint's limits
  double upper{std::numeric_limits<double>::infinity()};
};
}  // namespace robot_lab

IGNITION_ADD_PLUGIN(robot_lab::CoupledJoints, ignition::gazebo::System,
                    robot_lab::CoupledJoints::ISystemConfigure, robot_lab::CoupledJoints::ISystemPreUpdate)
