// Copyright 2026 Husarion S.A.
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

// robot_localization's own ekf_node is a lifecycle node that waits for an
// external configure/activate. Driving those transitions from another process
// is racy: when both start together, the change_state response can be dropped
// before discovery completes ("failed to send response ... (timeout)"), the
// caller blocks and the EKF never activates. A launch `lifecycle_node` action
// is not an option either (see CLAUDE.md, 2026-08-12). This node runs the same
// filter and walks it to active in-process, so there is nothing to race.

#include <memory>

#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_localization/ros_filter_types.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  // RosFilter takes its default node name from the first argument; the launch
  // file still renames it through __node.
  options.arguments({"ekf_node"});
  options.clock_type(RCL_ROS_TIME);
  auto filter = std::make_shared<robot_localization::RosEkf>(options);

  using lifecycle_msgs::msg::State;
  if (filter->configure().id() != State::PRIMARY_STATE_INACTIVE) {
    RCLCPP_FATAL(filter->get_logger(), "Failed to configure the EKF");
    rclcpp::shutdown();
    return 1;
  }
  if (filter->activate().id() != State::PRIMARY_STATE_ACTIVE) {
    RCLCPP_FATAL(filter->get_logger(), "Failed to activate the EKF");
    rclcpp::shutdown();
    return 1;
  }

  // Leave the lifecycle cleanly while the context is still valid, so the node
  // does not end in its destructor while still active.
  rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback(
      [filter]() { filter->shutdown(); });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(filter->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
