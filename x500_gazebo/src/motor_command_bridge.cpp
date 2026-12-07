// Copyright 2026 Honu Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "motor_command_bridge.hpp"

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/double.pb.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/transport/Node.hh>

namespace x500_gazebo
{
/// \brief More actuators than this in one model is a mistake in its SDF.
constexpr int kMaxActuators = 64;

/// \brief What the topics' callbacks and the update share.
struct Commands
{
  /// \brief Guards values.
  std::mutex mutex;

  /// \brief The last number heard for each actuator; 0 before any.
  std::vector<double> values;
};

/// \brief Private data of MotorCommandBridge.
class MotorCommandBridgePrivate
{
public:
  /// \brief The model the plugin is in.
  gz::sim::Entity model{gz::sim::kNullEntity};

  /// \brief The commands, shared with the callbacks so that one still
  /// running when the system goes has something to write to.
  std::shared_ptr<Commands> commands{std::make_shared<Commands>()};

  /// \brief Transport node. Last, so it is destroyed first.
  gz::transport::Node node;
};

//////////////////////////////////////////////////
MotorCommandBridge::MotorCommandBridge()
: dataPtr(std::make_unique<MotorCommandBridgePrivate>())
{
}

//////////////////////////////////////////////////
MotorCommandBridge::~MotorCommandBridge() = default;

//////////////////////////////////////////////////
void MotorCommandBridge::Configure(
  const gz::sim::Entity & _entity,
  const std::shared_ptr<const sdf::Element> & _sdf,
  gz::sim::EntityComponentManager & _ecm, gz::sim::EventManager &)
{
  if (!gz::sim::Model(_entity).Valid(_ecm)) {
    gzerr << "[MotorCommandBridge] must be inside a <model>; it does "
          << "nothing here\n";
    return;
  }

  // Each topic and the actuator it commands
  std::vector<std::pair<std::size_t, std::string>> topics;
  std::set<int> seen;
  std::size_t count = 0;
  auto sdf = _sdf->Clone();
  for (auto elem = sdf->FindElement("command_topic"); elem;
    elem = elem->GetNextElement("command_topic"))
  {
    const int actuator = elem->Get<int>("actuator", -1).first;
    const std::string topic = elem->Get<std::string>();
    if (actuator < 0 || actuator >= kMaxActuators || topic.empty()) {
      gzerr << "[MotorCommandBridge] <command_topic> needs a topic and an "
            << "actuator attribute from 0 to " << kMaxActuators - 1
            << "; [" << topic << "] is left out\n";
      continue;
    }
    // Two topics for one actuator would leave the motor meant for the
    // second one at 0, without a word.
    if (!seen.insert(actuator).second) {
      gzerr << "[MotorCommandBridge] actuator " << actuator << " has a "
            << "<command_topic> already; [" << topic << "] is left out\n";
      continue;
    }
    topics.emplace_back(static_cast<std::size_t>(actuator), topic);
    count = std::max(count, static_cast<std::size_t>(actuator) + 1);
  }
  if (topics.empty()) {
    gzerr << "[MotorCommandBridge] no <command_topic>; it does nothing\n";
    return;
  }

  this->dataPtr->commands->values.assign(count, 0.0);
  for (const auto & [actuator, topic] : topics) {
    std::shared_ptr<Commands> commands = this->dataPtr->commands;
    const std::size_t i = actuator;
    std::function<void(const gz::msgs::Double &)> onCommand =
      [commands, i](const gz::msgs::Double & _msg)
      {
        const std::lock_guard<std::mutex> lock(commands->mutex);
        commands->values[i] = std::isfinite(_msg.data()) ? _msg.data() : 0.0;
      };
    if (!this->dataPtr->node.Subscribe(topic, onCommand)) {
      gzerr << "[MotorCommandBridge] cannot subscribe to [" << topic
            << "]; actuator " << i << " stays at 0\n";
    }
  }
  this->dataPtr->model = _entity;
  gzmsg << "[MotorCommandBridge] " << topics.size() << " motors of ["
        << gz::sim::Model(_entity).Name(_ecm) << "]\n";
}

//////////////////////////////////////////////////
void MotorCommandBridge::PreUpdate(
  const gz::sim::UpdateInfo & _info,
  gz::sim::EntityComponentManager & _ecm)
{
  if (this->dataPtr->model == gz::sim::kNullEntity || _info.paused) {
    return;
  }

  gz::msgs::Actuators msg;
  {
    const std::lock_guard<std::mutex> lock(this->dataPtr->commands->mutex);
    for (const double value : this->dataPtr->commands->values) {
      msg.add_velocity(value);
    }
  }
  // The motor models read the component in their own PreUpdate: with this
  // plugin before theirs in the model, in the same step.
  _ecm.SetComponentData<gz::sim::components::Actuators>(
    this->dataPtr->model, msg);
}
}  // namespace x500_gazebo

GZ_ADD_PLUGIN(
  x500_gazebo::MotorCommandBridge,
  gz::sim::System,
  x500_gazebo::MotorCommandBridge::ISystemConfigure,
  x500_gazebo::MotorCommandBridge::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  x500_gazebo::MotorCommandBridge,
  "x500_gazebo::MotorCommandBridge")
