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
#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/JointPosition.hh>
#include <ignition/gazebo/components/JointVelocityCmd.hh>
#include <ignition/msgs/double.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace robot_lab {
namespace gz = ignition::gazebo;

class CoupledJoints final : public gz::System, public gz::ISystemConfigure, public gz::ISystemPreUpdate {
 public:
  void Configure(const gz::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::EntityComponentManager &ecm, gz::EventManager &) override {
    gz::Model model(entity);
    const auto add = [&](const std::string &name, double multiplier, double offset) {
      const auto joint = model.JointByName(ecm, name);
      if (joint == gz::kNullEntity) throw std::runtime_error("robot_lab::CoupledJoints: no joint " + name);
      if (!ecm.Component<gz::components::JointPosition>(joint))
        ecm.CreateComponent(joint, gz::components::JointPosition());
      this->joints.push_back({joint, multiplier, offset});
    };
    add(sdf->Get<std::string>("joint_name"), 1.0, 0.0);
    // The const element API has no typed iteration, so read a clone.
    const auto copy = sdf->Clone();
    for (auto follower = copy->FindElement("follower"); follower; follower = follower->GetNextElement("follower"))
      add(follower->Get<std::string>("joint_name"), follower->Get<double>("multiplier", 1.0).first,
          follower->Get<double>("offset", 0.0).first);
    this->gain = sdf->Get<double>("p_gain", this->gain).first;
    this->coupling = sdf->Get<double>("coupling_gain", this->coupling).first;
    this->speed = sdf->Get<double>("max_speed", 0.0).first;
    const auto topic = sdf->Get<std::string>("topic", "").first;
    if (this->joints.size() < 2 || topic.empty() || !(this->speed > 0) || !(this->gain > 0) || !(this->coupling > 0))
      throw std::runtime_error("robot_lab::CoupledJoints needs a follower, a topic, max_speed > 0 and gains > 0");
    if (!this->node.Subscribe(topic, &CoupledJoints::OnCommand, this))
      throw std::runtime_error("robot_lab::CoupledJoints cannot subscribe to " + topic);
    ignmsg << "Robot Lab coupled joints: " << this->joints.size() << " joints on " << topic << std::endl;
  }

  void PreUpdate(const gz::UpdateInfo &info, gz::EntityComponentManager &ecm) override {
    if (info.paused) return;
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
      target = *this->target;
    }
    const double drive = std::clamp(this->gain * (target - common), -this->speed, this->speed);
    // A correction must not overshoot within one step.
    const double dt = std::chrono::duration<double>(info.dt).count();
    const double hold = dt > 0 ? std::min(this->coupling, 0.5 / dt) : this->coupling;
    for (std::size_t i = 0; i < this->joints.size(); ++i) {
      const auto &joint = this->joints[i];
      const double velocity = joint.multiplier * drive + hold * (joint.offset + joint.multiplier * common - measured[i]);
      ecm.SetComponentData<gz::components::JointVelocityCmd>(joint.entity, {velocity});
    }
  }

 private:
  struct Joint {
    gz::Entity entity;
    double multiplier;
    double offset;
  };

  void OnCommand(const ignition::msgs::Double &message) {
    if (!std::isfinite(message.data())) return;
    std::lock_guard<std::mutex> lock(this->mutex);
    this->target = message.data();
  }

  std::vector<Joint> joints;
  ignition::transport::Node node;
  std::mutex mutex;
  std::optional<double> target;
  double gain{20.0};
  double coupling{200.0};
  double speed{0.0};
};
}  // namespace robot_lab

IGNITION_ADD_PLUGIN(robot_lab::CoupledJoints, ignition::gazebo::System,
                    robot_lab::CoupledJoints::ISystemConfigure, robot_lab::CoupledJoints::ISystemPreUpdate)
