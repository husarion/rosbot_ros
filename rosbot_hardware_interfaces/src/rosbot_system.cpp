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

#include "rosbot_hardware_interfaces/rosbot_system.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <tuple>
#include <vector>

#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace rosbot_hardware_interfaces {
namespace {
// Above the MCU command timeout (300 ms) and well above the worst gap measured
// on that link under full CPU load (78 ms, commands direction).
constexpr std::chrono::milliseconds kFeedbackTimeout{500};
constexpr std::chrono::seconds kDiagnosticsPeriod{1};
} // namespace

CallbackReturn RosbotSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &params) {
  RCLCPP_INFO(rclcpp::get_logger("RosbotSystem"), "Initializing");

  if (hardware_interface::SystemInterface::on_init(params) !=
      CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  for (const hardware_interface::ComponentInfo &joint : info_.joints) {
    if (joint.command_interfaces.size() != 1) {
      RCLCPP_FATAL(rclcpp::get_logger("RosbotSystem"),
                   "Joint '%s' has %zu command interfaces found. 1 expected.",
                   joint.name.c_str(), joint.command_interfaces.size());
      return CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[0].name !=
        hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_FATAL(
          rclcpp::get_logger("RosbotSystem"),
          "Joint '%s' have %s command interfaces found. '%s' expected.",
          joint.name.c_str(), joint.command_interfaces[0].name.c_str(),
          hardware_interface::HW_IF_VELOCITY);
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 2 &&
        joint.state_interfaces.size() != 3) {
      RCLCPP_FATAL(rclcpp::get_logger("RosbotSystem"),
                   "Joint '%s' has %zu state interface. 2 or 3 expected.",
                   joint.name.c_str(), joint.state_interfaces.size());
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
      RCLCPP_FATAL(
          rclcpp::get_logger("RosbotSystem"),
          "Joint '%s' have '%s' as first state interface. '%s' expected.",
          joint.name.c_str(), joint.state_interfaces[0].name.c_str(),
          hardware_interface::HW_IF_POSITION);
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY) {
      RCLCPP_FATAL(
          rclcpp::get_logger("RosbotSystem"),
          "Joint '%s' have '%s' as second state interface. '%s' expected.",
          joint.name.c_str(), joint.state_interfaces[1].name.c_str(),
          hardware_interface::HW_IF_VELOCITY);
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() == 3 &&
        joint.state_interfaces[2].name != hardware_interface::HW_IF_EFFORT) {
      RCLCPP_FATAL(
          rclcpp::get_logger("RosbotSystem"),
          "Joint '%s' have '%s' as third state interface. '%s' expected.",
          joint.name.c_str(), joint.state_interfaces[2].name.c_str(),
          hardware_interface::HW_IF_EFFORT);
      return CallbackReturn::ERROR;
    }
  }

  for (auto &j : info_.joints) {
    RCLCPP_INFO(rclcpp::get_logger("RosbotSystem"), "Joint '%s' found",
                j.name.c_str());

    pos_state_[j.name] = 0.0;
    vel_state_[j.name] = 0.0;
    vel_commands_[j.name] = 0.0;
    if (j.state_interfaces.size() == 3) {
      eff_state_[j.name] = 0.0;
    }
  }

  connection_timeout_ms_ =
      std::stoul(info_.hardware_parameters["connection_timeout_ms"]);
  connection_check_period_ms_ =
      std::stoul(info_.hardware_parameters["connection_check_period_ms"]);

  node_ = get_node();
  auto ns = node_->get_namespace();
  RCLCPP_INFO(node_->get_logger(), "Creating node with namespace: %s", ns);

  std::string velocity_command_joint_order_raw =
      info_.hardware_parameters["velocity_command_joint_order"];
  // remove whitespaces
  velocity_command_joint_order_raw.erase(
      std::remove_if(
          velocity_command_joint_order_raw.begin(),
          velocity_command_joint_order_raw.end(),
          [](char c) { return std::isspace(static_cast<unsigned char>(c)); }),
      velocity_command_joint_order_raw.end());
  std::stringstream velocity_command_joint_order_stream(
      velocity_command_joint_order_raw);
  std::string joint_name;
  while (getline(velocity_command_joint_order_stream, joint_name, ',')) {
    velocity_command_joint_order_.push_back(joint_name);
  }

  if (velocity_command_joint_order_.size() != info_.joints.size()) {
    RCLCPP_FATAL(rclcpp::get_logger("RosbotSystem"),
                 "Joint order size is invalid");
    return CallbackReturn::ERROR;
  }

  for (auto &j : info_.joints) {
    if (std::find(velocity_command_joint_order_.begin(),
                  velocity_command_joint_order_.end(),
                  j.name) == velocity_command_joint_order_.end()) {
      RCLCPP_FATAL(rclcpp::get_logger("RosbotSystem"),
                   "Joint '%s' missing from velocity command joint order",
                   j.name.c_str());
      return CallbackReturn::ERROR;
    }
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn RosbotSystem::on_configure(const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(rclcpp::get_logger("RosbotSystem"), "Configuring");
  return CallbackReturn::SUCCESS;
}

CallbackReturn RosbotSystem::on_cleanup(const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(rclcpp::get_logger("RosbotSystem"), "Cleaning up");
  return CallbackReturn::SUCCESS;
}

CallbackReturn RosbotSystem::on_activate(const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(rclcpp::get_logger("RosbotSystem"), "Activating");

  for (const auto &x : pos_state_) {
    pos_state_[x.first] = 0.0;
    vel_state_[x.first] = 0.0;
    vel_commands_[x.first] = 0.0;
  }
  for (auto &x : eff_state_) {
    x.second = 0.0;
  }

  pos_state_handles_.clear();
  vel_state_handles_.clear();
  eff_state_handles_.clear();
  vel_command_handles_.clear();
  for (const auto &joint : info_.joints) {
    const auto &name = joint.name;
    pos_state_handles_[name] = get_state_interface_handle(
        name + "/" + hardware_interface::HW_IF_POSITION);
    vel_state_handles_[name] = get_state_interface_handle(
        name + "/" + hardware_interface::HW_IF_VELOCITY);
    std::ignore = set_state(pos_state_handles_[name], 0.0, true);
    std::ignore = set_state(vel_state_handles_[name], 0.0, true);
    if (eff_state_.count(name)) {
      eff_state_handles_[name] = get_state_interface_handle(
          name + "/" + hardware_interface::HW_IF_EFFORT);
      std::ignore = set_state(eff_state_handles_[name], 0.0, true);
    }
    vel_command_handles_[name] = get_command_interface_handle(
        name + "/" + hardware_interface::HW_IF_VELOCITY);
    std::ignore = set_command(vel_command_handles_[name], 0.0, true);
  }

  motor_command_publisher_ = node_->create_publisher<Float32MultiArray>(
      "_motors/cmd", rclcpp::SensorDataQoS());
  realtime_motor_command_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<Float32MultiArray>>(
          motor_command_publisher_);
  motor_command_msg_.data.assign(velocity_command_joint_order_.size(), 0.0f);

  diagnostics_publisher_ =
      node_->create_publisher<DiagnosticArray>("diagnostics", 10);
  realtime_diagnostics_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<DiagnosticArray>>(
          diagnostics_publisher_);
  diagnostics_msg_.status.resize(1);
  diagnostics_msg_.status[0].name = "rosbot_system: Wheel feedback";
  diagnostics_msg_.status[0].hardware_id = "rosbot_system";
  last_motor_state_.reset();
  last_report_time_ = {};
  feedback_stale_ = false;

  motor_state_subscriber_ = node_->create_subscription<JointState>(
      "_motors/feedback", rclcpp::SensorDataQoS(),
      std::bind(&RosbotSystem::motor_state_cb, this, std::placeholders::_1));

  std::shared_ptr<JointState> motor_state;
  for (uint wait_time = 0; wait_time <= connection_timeout_ms_;
       wait_time += connection_check_period_ms_) {
    if (!rclcpp::ok()) {
      RCLCPP_WARN(rclcpp::get_logger("RosbotSystem"),
                  "ROS shutdown signal detected while waiting for motor "
                  "feedback messages.");
      return CallbackReturn::ERROR;
    }

    RCLCPP_WARN_SKIPFIRST_THROTTLE(
        rclcpp::get_logger("RosbotSystem"), *node_->get_clock(), 5000,
        "Feedback message from motors wasn't received yet");
    // on_activate blocks a CM executor thread, so do not rely on the executor
    // to deliver the first message: with a single-threaded executor it never
    // would.
    JointState taken_msg;
    rclcpp::MessageInfo taken_info;
    while (motor_state_subscriber_->take(taken_msg, taken_info)) {
      motor_state_cb(std::make_shared<JointState>(taken_msg));
    }
    received_motor_state_msg_ptr_.get(
        [&](const auto &msg) { motor_state = msg; });

    if (motor_state) {
      RCLCPP_DEBUG(node_->get_logger(),
                   "Subscriber and publisher are now active.");
      return CallbackReturn::SUCCESS;
    }

    rclcpp::sleep_for(std::chrono::milliseconds(connection_check_period_ms_));
  }

  RCLCPP_FATAL(node_->get_logger(), "Activation failed, timeout reached while "
                                    "waiting for feedback from motors");
  return CallbackReturn::ERROR;
}

CallbackReturn RosbotSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(rclcpp::get_logger("RosbotSystem"), "Deactivating");
  cleanup_node();
  received_motor_state_msg_ptr_.set(nullptr);
  return CallbackReturn::SUCCESS;
}

CallbackReturn RosbotSystem::on_shutdown(const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(rclcpp::get_logger("RosbotSystem"), "Shutting down");
  cleanup_node();
  return CallbackReturn::SUCCESS;
}

CallbackReturn RosbotSystem::on_error(const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(rclcpp::get_logger("RosbotSystem"), "Handling error");
  cleanup_node();
  return CallbackReturn::SUCCESS;
}

void RosbotSystem::cleanup_node() {
  motor_state_subscriber_.reset();
  realtime_motor_command_publisher_.reset();
  motor_command_publisher_.reset();
  realtime_diagnostics_publisher_.reset();
  diagnostics_publisher_.reset();
}

void RosbotSystem::motor_state_cb(const std::shared_ptr<JointState> msg) {
  RCLCPP_DEBUG(node_->get_logger(), "Received motors response");
  received_motor_state_msg_ptr_.set(
      [&](auto &msg_ref) { msg_ref = std::move(msg); });
}

void RosbotSystem::check_feedback_age(
    const std::shared_ptr<JointState> &motor_state) {
  const auto now = std::chrono::steady_clock::now();
  if (motor_state != last_motor_state_) {
    last_motor_state_ = motor_state;
    last_feedback_time_ = now;
  }
  const auto age = now - last_feedback_time_;
  const bool stale = age > kFeedbackTimeout;
  const bool changed = stale != feedback_stale_;
  feedback_stale_ = stale;

  if (stale) {
    RCLCPP_ERROR_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "No wheel feedback for %.1f s: reported wheel speeds and odometry are "
        "out of date",
        std::chrono::duration<double>(age).count());
  } else if (changed) {
    RCLCPP_INFO(node_->get_logger(), "Wheel feedback is back");
  }

  if (!changed && now - last_report_time_ < kDiagnosticsPeriod) {
    return;
  }
  auto &status = diagnostics_msg_.status[0];
  status.level = stale ? diagnostic_msgs::msg::DiagnosticStatus::ERROR
                       : diagnostic_msgs::msg::DiagnosticStatus::OK;
  status.message =
      stale ? "No feedback from motors, wheel speeds are out of date" : "OK";
  diagnostics_msg_.header.stamp = node_->now();
  if (realtime_diagnostics_publisher_->try_publish(diagnostics_msg_)) {
    last_report_time_ = now;
  }
}

return_type RosbotSystem::read(const rclcpp::Time &, const rclcpp::Duration &) {
  std::shared_ptr<JointState> motor_state;
  received_motor_state_msg_ptr_.get(
      [&](const auto &msg) { motor_state = msg; });

  RCLCPP_DEBUG(rclcpp::get_logger("RosbotSystem"), "Reading motors state");

  if (!motor_state) {
    RCLCPP_ERROR(rclcpp::get_logger("RosbotSystem"),
                 "Feedback message from motors wasn't received");
    return return_type::ERROR;
  }

  check_feedback_age(motor_state);

  if (motor_state->position.size() < motor_state->name.size() ||
      motor_state->velocity.size() < motor_state->name.size()) {
    RCLCPP_ERROR(rclcpp::get_logger("RosbotSystem"),
                 "Malformed motors feedback: %zu names, %zu positions, %zu "
                 "velocities",
                 motor_state->name.size(), motor_state->position.size(),
                 motor_state->velocity.size());
    return return_type::ERROR;
  }

  for (auto i = 0u; i < motor_state->name.size(); i++) {
    if (pos_state_.find(motor_state->name[i]) == pos_state_.end() ||
        vel_state_.find(motor_state->name[i]) == vel_state_.end()) {
      RCLCPP_ERROR(rclcpp::get_logger("RosbotSystem"),
                   "Position or velocity feedback not found for joint %s",
                   motor_state->name[i].c_str());
      return return_type::ERROR;
    }

    const auto &name = motor_state->name[i];
    pos_state_[name] = motor_state->position[i];
    vel_state_[name] = motor_state->velocity[i];
    std::ignore = set_state(pos_state_handles_[name], pos_state_[name], true);
    std::ignore = set_state(vel_state_handles_[name], vel_state_[name], true);

    auto eff_it = eff_state_.find(name);
    if (eff_it != eff_state_.end() && i < motor_state->effort.size()) {
      eff_it->second = motor_state->effort[i];
      std::ignore = set_state(eff_state_handles_[name], eff_it->second, true);
    }

    RCLCPP_DEBUG(rclcpp::get_logger("RosbotSystem"),
                 "Position feedback: %f, velocity feedback: %f",
                 pos_state_[motor_state->name[i]],
                 vel_state_[motor_state->name[i]]);
  }
  return return_type::OK;
}

return_type RosbotSystem::write(const rclcpp::Time &,
                                const rclcpp::Duration &) {
  RCLCPP_DEBUG(rclcpp::get_logger("RosbotSystem"),
               "Wrtiting motors cmd message");

  for (std::size_t i = 0; i < velocity_command_joint_order_.size(); ++i) {
    const auto &name = velocity_command_joint_order_[i];
    double command = 0.0;
    // Interfaces exported from the URDF start as NaN until a controller
    // writes them; never forward that to the motors.
    if (get_command(vel_command_handles_[name], command, true) &&
        std::isfinite(command)) {
      vel_commands_[name] = command;
    } else {
      vel_commands_[name] = 0.0;
    }
    motor_command_msg_.data[i] = vel_commands_[name];
  }

  realtime_motor_command_publisher_->try_publish(motor_command_msg_);

  return return_type::OK;
}

} // namespace rosbot_hardware_interfaces

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(rosbot_hardware_interfaces::RosbotSystem,
                       hardware_interface::SystemInterface)
