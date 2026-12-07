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

#ifndef MOTOR_COMMAND_BRIDGE_HPP_
#define MOTOR_COMMAND_BRIDGE_HPP_

#include <memory>

#include <gz/sim/System.hh>

namespace x500_gazebo
{
// Forward declaration
class MotorCommandBridgePrivate;

/// \brief Joins one number per motor into the one command the motor
/// models take. Put it in a model, before its motor plugins:
///
/// ```xml
/// <plugin filename="x500-motor-command-bridge-system"
///         name="x500_gazebo::MotorCommandBridge">
///   <command_topic actuator="0">/x500/rotor_0/cmd</command_topic>
///   <command_topic actuator="1">/x500/rotor_1/cmd</command_topic>
///   <command_topic actuator="2">/x500/rotor_2/cmd</command_topic>
///   <command_topic actuator="3">/x500/rotor_3/cmd</command_topic>
/// </plugin>
/// ```
///
/// ArduPilotPlugin publishes each channel as a `gz.msgs.Double` on a topic
/// of its own. MulticopterMotorModel takes the speeds of all the motors
/// together, as a `gz.msgs.Actuators`, from a topic or from the model's
/// `Actuators` component. Each step this writes that component: a
/// `<command_topic>` gives the speed, in rad/s, of the actuator its
/// attribute names, from 0. An actuator nothing was heard for is 0, and so
/// is a value that is not a finite number. An actuator takes one topic: a
/// second `<command_topic>` for it is reported and left out.
///
/// While the component is there the motor models do not listen to their
/// topic: a model with this plugin is flown by what publishes the numbers.
class MotorCommandBridge
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  /// \brief Constructor.
  MotorCommandBridge();

  /// \brief Destructor.
  ~MotorCommandBridge() override;

  // Documentation inherited
  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm,
    gz::sim::EventManager & _eventMgr) override;

  // Documentation inherited
  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override;

private:
  /// \brief Private data.
  std::unique_ptr<MotorCommandBridgePrivate> dataPtr;
};
}  // namespace x500_gazebo

#endif  // MOTOR_COMMAND_BRIDGE_HPP_
