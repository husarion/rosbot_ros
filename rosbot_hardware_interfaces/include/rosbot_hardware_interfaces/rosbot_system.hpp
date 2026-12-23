// Copyright 2024 Husarion S.A.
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

#ifndef ROSBOT_HARDWARE_INTERFACES__ROSBOT_SYSTEM_HPP_
#define ROSBOT_HARDWARE_INTERFACES__ROSBOT_SYSTEM_HPP_

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rosbot_hardware_interfaces/visibility_control.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

namespace rosbot_hardware_interfaces {
using return_type = hardware_interface::return_type;
using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using StateInterface = hardware_interface::StateInterface;
using CommandInterface = hardware_interface::CommandInterface;

using JointState = sensor_msgs::msg::JointState;
using Float32MultiArray = std_msgs::msg::Float32MultiArray;
using DiagnosticArray = diagnostic_msgs::msg::DiagnosticArray;

class RosbotSystem : public hardware_interface::SystemInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RosbotSystem)

  ROSBOT_HARDWARE_INTERFACES_PUBLIC
  CallbackReturn
  on_init(const hardware_interface::HardwareComponentInterfaceParams &params)
      override;

  ROSBOT_HARDWARE_INTERFACES_PUBLIC
  CallbackReturn
  on_configure(const rclcpp_lifecycle::State &previous_state) override;

  ROSBOT_HARDWARE_INTERFACES_PUBLIC
  CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &previous_state) override;

  ROSBOT_HARDWARE_INTERFACES_PUBLIC
  CallbackReturn
  on_activate(const rclcpp_lifecycle::State &previous_state) override;

  ROSBOT_HARDWARE_INTERFACES_PUBLIC
  CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

  ROSBOT_HARDWARE_INTERFACES_PUBLIC
  CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &previous_state) override;

  ROSBOT_HARDWARE_INTERFACES_PUBLIC
  CallbackReturn
  on_error(const rclcpp_lifecycle::State &previous_state) override;

  ROSBOT_HARDWARE_INTERFACES_PUBLIC
  return_type read(const rclcpp::Time &time,
                   const rclcpp::Duration &period) override;

  ROSBOT_HARDWARE_INTERFACES_PUBLIC
  return_type write(const rclcpp::Time &time,
                    const rclcpp::Duration &period) override;

protected:
  void cleanup_node();

  realtime_tools::RealtimeThreadSafeBox<std::shared_ptr<JointState>>
      received_motor_state_msg_ptr_{nullptr};

  std::shared_ptr<rclcpp::Publisher<Float32MultiArray>>
      motor_command_publisher_ = nullptr;

  std::shared_ptr<realtime_tools::RealtimePublisher<Float32MultiArray>>
      realtime_motor_command_publisher_ = nullptr;
  Float32MultiArray motor_command_msg_;

  rclcpp::Subscription<JointState>::SharedPtr motor_state_subscriber_ = nullptr;

  std::map<std::string, double> vel_commands_;
  std::map<std::string, double> pos_state_;
  std::map<std::string, double> vel_state_;
  std::map<std::string, double> eff_state_;

  // Interfaces are exported by the base class from the URDF; these handles
  // are resolved once in on_activate so read()/write() avoid name lookups.
  std::map<std::string, StateInterface::SharedPtr> pos_state_handles_;
  std::map<std::string, StateInterface::SharedPtr> vel_state_handles_;
  std::map<std::string, StateInterface::SharedPtr> eff_state_handles_;
  std::map<std::string, CommandInterface::SharedPtr> vel_command_handles_;

  std::shared_ptr<rclcpp::Node> node_;

  void motor_state_cb(const std::shared_ptr<JointState> msg);

  // Reports only: returning an error from read() would deactivate the drive
  // for good, while the link usually comes back within seconds.
  void check_feedback_age(const std::shared_ptr<JointState> &motor_state);

  std::shared_ptr<rclcpp::Publisher<DiagnosticArray>> diagnostics_publisher_ =
      nullptr;
  std::shared_ptr<realtime_tools::RealtimePublisher<DiagnosticArray>>
      realtime_diagnostics_publisher_ = nullptr;
  DiagnosticArray diagnostics_msg_;

  std::shared_ptr<JointState> last_motor_state_;
  // Steady clock: an NTP step must not fake or hide a gap.
  std::chrono::steady_clock::time_point last_feedback_time_;
  std::chrono::steady_clock::time_point last_report_time_;
  bool feedback_stale_ = false;

  std::vector<std::string> velocity_command_joint_order_;

  uint connection_check_period_ms_;
  uint connection_timeout_ms_;
};

} // namespace rosbot_hardware_interfaces

#endif // ROSBOT_HARDWARE_INTERFACES__ROSBOT_SYSTEM_HPP_
