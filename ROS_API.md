# ROSbot Series - Software

Detailed information about content of rosbot package for ROS2.

## Control

### Gamepad

After running the ROSbot XL Manipulation Package, you should be able to control the manipulator. The easiest way to move the manipulator is to connect a gamepad and steer the robot. The graphic below shows how to steer the manipulator using a gamepad.

![gamepad_rosbot](.docs/gamepad_rosbot.drawio.png)

Drive controls are defined in `rosbot_joy/config/<robot_model>/config.yaml` ([ROSbot](rosbot_joy/config/rosbot/config.yaml), [ROSbot XL](rosbot_joy/config/rosbot_xl/config.yaml)) and published to `manual/cmd_vel`, the highest-priority input of [velocity command arbitration](#velocity-command-arbitration) — a held gamepad always overrides navigation. The manipulator gamepad mappings (XL only) are hardcoded in [`rosbot_moveit/src/joy2servo.cpp`](rosbot_moveit/src/joy2servo.cpp).

## ROS API

### Namespace policy

Set the `namespace` launch arg (or the `ROBOT_NAMESPACE` env variable) and
every topic below moves under `/<namespace>/` — that is how you run several
robots on one network without them talking over each other.

A few topics stay global on purpose:

- `/tf`, `/tf_static` — bridged via [tf_namespace_bridge](https://github.com/husarion/tf_namespace_bridge).
- `/parameter_events`, `/rosout` — ROS 2 infrastructure.
- `/clock` — simulation only.
- `/asset_providers` — so one router can find every robot on a single topic.

This is hard-coded; there is no runtime switch. Details in
[Namespacing and multirobot](ARCHITECTURE.md#5-namespacing-and-multirobot).

### Velocity command arbitration

Several things may try to drive the robot at once — you with a gamepad, a
navigation stack, your own script. `twist_mux_controller` decides who wins:
**the highest-priority source that sent a command in the last 0.2 s.**

| Input | Topic | Priority | Who usually publishes it |
| --- | --- | --- | --- |
| `manual` | `manual/cmd_vel` | 100 | gamepad (`rosbot_joy`), keyboard teleop |
| `autonomous` | `autonomous/cmd_vel` | 10 | nav2 |
| `unknown` | `cmd_vel` | 1 | anything else |

So grabbing the gamepad overrides navigation, and letting go hands control
back automatically — no button, no mode switch. Plain `cmd_vel` still works,
it is just the lowest priority now.

`twist_mux_controller/source` tells you who is driving. On ROSbot XL the LED
strip follows it, see [LED animations](#led-animations).

Priorities and the 0.2 s timeout live in
[`rosbot_controller/config/<model>/controllers.yaml`](rosbot_controller/config/).

### LED animations

ROSbot XL only. The 18-LED strip around the body shows who is driving, in the
same visual language as the Husarion UGV (Panther, Lynx) lights: dim white at
the front and dim red at the rear, with a moving pattern on top. The
`animation_publisher` node picks the state from `twist_mux_controller/source`
and publishes it on `led_strip`; when the driver publishes nothing the firmware
falls back to its own animations.

The previews show the strip from above, the arrow points to the front of the
robot.

| State | Preview&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; | Shown when, look |
| --- | --- | --- |
| **Standby** <br/> `standby` | ![standby](.docs/led_strip/standby.gif) | Nobody drives: source `not_published` (no input within 0.2 s). <br/> Dim white front, dim red rear. A soft bright pulse runs from the front and rear centres to the sides in 2 s, then rests for 1 s. |
| **Manual** <br/> `manual_action` | ![manual action](.docs/led_strip/manual_action.gif) | A human drives: source `manual` (gamepad, keyboard teleop, Cockpit), or `unknown` (plain `cmd_vel`, which is reported only while it is moving the robot). <br/> The two centre LEDs brighten to white at the front and to red at the rear, then fade while the glow spreads sideways; one pulse every 0.76 s. |
| **Autonomous** <br/> `autonomous_action` | ![autonomous action](.docs/led_strip/autonomous_action.gif) | nav2 drives: source `autonomous`. <br/> As manual, but both pulses are cyan. |
| **Firmware idle** | ![firmware idle](.docs/led_strip/firmware_idle.gif) | No frame from the driver for 1 s and the robot stands still. <br/> Fills from the front centre to the rear, alternating white and red every 3 s. |
| **Firmware moving** | ![firmware moving](.docs/led_strip/firmware_moving.gif) | No frame from the driver for 1 s while a wheel is commanded or turns faster than 0.5 rad/s (held for 1 s after the wheels stop). Firmware newer than v2.5.0. <br/> As manual, but both pulses are orange (255, 80, 0). |
| **Rainbow** <br/> `rainbow` | ![rainbow](.docs/led_strip/rainbow.gif) | Only when selected by hand. <br/> Rainbow colours run around the robot. |
| **Off** <br/> `turn_off` | – | Only when selected by hand. <br/> Strip dark, also while driving. |

The driver stops publishing when `led_strip/enable` is called with `false`,
with the `led_strip:=False` launch arg, when `current_animation` is `none` with
`follow_cmd_vel_source: false` (in follow mode the next source change replaces
`none`), or when the driver is not running.

Which animation each state plays is set by the `standby_animation`,
`manual_action_animation` and `autonomous_action_animation` parameters in
`rosbot_utils/config/rosbot_xl/config.yaml`. Set `follow_cmd_vel_source: false`
there to stop following the source and pick an animation by hand with
`ros2 param set /<namespace>/animation_publisher current_animation <name>`
(your own PNGs go in `<config_dir>/rosbot_utils/animations`). An animation from
the driver always wins over the firmware ones, so a dark or still one also hides
that the robot is moving.

The names used before the UGV-style states still work: `ready` is an alias of
`standby` and `navigation` of `autonomous_action`, and the old
`ready_animation` / `navigation_animation` parameters are still read when the
new ones are not set (`ready_animation` now sets only STANDBY, not
MANUAL_ACTION).

### Available Nodes

[controller_manager/controller_manager]: https://github.com/ros-controls/ros2_control/blob/master/controller_manager
[rosbot_controller/manipulator_supervisor]: rosbot_controller/scripts/manipulator_supervisor
[diff_drive_controller/diff_drive_controller]: https://github.com/ros-controls/ros2_controllers/tree/master/diff_drive_controller
[gz_ros2_control/gz_ros2_control]: https://github.com/ros-controls/gz_ros2_control
[husarion_asset_server/asset_server]: https://github.com/husarion/husarion_asset_server
[imu_sensor_broadcaster/imu_sensor_broadcaster]: https://github.com/ros-controls/ros2_controllers/tree/master/imu_sensor_broadcaster
[joint_state_broadcaster/joint_state_broadcaster]: https://github.com/ros-controls/ros2_controllers/tree/master/joint_state_broadcaster
[robot_localization/ekf_node]: https://github.com/cra-ros-pkg/robot_localization
[robot_state_publisher/robot_state_publisher]: https://github.com/ros/robot_state_publisher
[rosbot_hardware_interfaces/rosbot_imu_sensor]: https://github.com/husarion/rosbot_hardware_interfaces/blob/main/src/rosbot_imu_sensor.cpp
[rosbot_hardware_interfaces/rosbot_system]: https://github.com/husarion/rosbot_hardware_interfaces/blob/main/src/rosbot_system.cpp
[rosbot_utils/battery_alert]: rosbot_utils/scripts/battery_alert
[ros_gz_bridge/parameter_bridge]: https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge

| 🤖  | 🖥️  | NODE                          | DESCRIPTION                                                                                                                                                                                                                                                                                                                                         |
| --- | --- | ----------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| ✅  | ❌  | **`battery_alert`**           | ROSbot XL only. Watches `battery` and plays `low_battery.wav` on the on-board speaker when the charge drops below `percentage_threshold`, at most once per `interval_sec` (the cooldown does not reset when the charge jitters back above the threshold; 0% / NaN samples are ignored as firmware glitches). The ALSA playback device is auto-detected from `/proc/asound` (the USB sound card the speaker PCB sits behind); set `audio_device` to pin it. Toggle with the `battery_alert` launch arg. <br /> *[rosbot_utils/battery_alert]* |
| ✅  | ✅  | **`controller_manager`**      | Controller Manager performs two main functions. First, it manages controllers and their required interfaces, handling tasks like loading, activating, deactivating, and unloading. Second, it interacts with hardware components, ensuring access to their interfaces. <br /> *[controller_manager/controller_manager]*                             |
| ✅  | ✅  | **`manipulator_controller_manager`** | ROSbot XL `manipulation*` only. Second `controller_manager` that owns `OpenManipulatorXSystem`, `manipulator_controller`, `gripper_controller` and `manipulator_joint_state_broadcaster` (publishes the arm joints on `joint_states` next to `joint_state_broadcaster`). Split from `controller_manager` so a missing arm cannot take the drive down. Hardware: started and restarted by `manipulator_supervisor`; simulation: a second `gz_ros2_control` plugin. <br /> *[controller_manager/controller_manager]* |
| ✅  | ✅  | **`differential_drive_controller`** / **`mecanum_drive_controller`**  | The controller managing a mobile robot with a differential or omni drive (mecanum wheels). Converts speed commands for the robot body to wheel commands for the base. It also calculates odometry based on hardware feedback and shares it.`DiffDriveController` or `MecanumDriveController` <br /> *[diff_drive_controller/diff_drive_controller]* |
| ✅  | ✅  | **`ekf_node`**                | Used to fuse wheel odometry and IMU data. Parameters are defined in `rosbot_localization/config/config.yaml` <br /> *[robot_localization/ekf_node]*                                                                                                                                                                                                         |
| ❌  | ✅  | **`/gz_bridge`**              | Transmits Gazebo simulation data to the ROS layer <br /> *[ros_gz_bridge/parameter_bridge]*                                                                                                                                                                                                                                         |
| ❌  | ✅  | **`gz_ros_control`**         | Responsible for integrating the ros2_control controller architecture with the Gazebo simulator. <br /> *[gz_ros2_control/gz_ros2_control]*                                                                                                                                                                                                                                         |
| ✅  | ❌  | **`husarion_asset_server`**  | Serves this robot's `package://` meshes/URDF resources over a `get_asset` service; auto-derives owned packages from the co-located `robot_description`. Toggle with the `asset_server` launch arg. <br /> *[husarion_asset_server/asset_server]*                                                                                                                                  |
| ✅  | ✅  | **`imu_broadcaster`**         | The broadcaster to publish readings of IMU sensors <br /> *[imu_sensor_broadcaster/imu_sensor_broadcaster]*                                                                                                                                                                                                                                         |
| ✅  | ❌  | **`imu_sensor_node`**         | The node responsible for subscriptions to IMU data from the hardware <br /> *[rosbot_hardware_interfaces/rosbot_imu_sensor]*                                                                                                                                                                                                                        |
| ✅  | ✅  | **`joint_state_broadcaster`** | The broadcaster reads all state interfaces and reports them on specific topics <br /> *[joint_state_broadcaster/joint_state_broadcaster]*                                                                                                                                                                                                           |
| ✅  | ✅  | **`manipulator_supervisor`** | ROSbot XL `manipulation*` only. On hardware waits for the arm (Dynamixel ID 11 on `manipulator_serial_port`), then starts `manipulator_controller_manager` and spawns the arm controllers. Restarts them when the manager exits, `OpenManipulatorXSystem` leaves `active`/`inactive`, or the hardware does not initialize within `hardware_init_timeout` (30 s); failed restarts back off from 5 s up to `max_retry_period` (300 s). Publishes the arm description on `manipulator_controller_manager/robot_description`. In simulation it only publishes the description and spawns the controllers. <br /> *[rosbot_controller/manipulator_supervisor]* |
| ✅  | ✅  | **`robot_state_publisher`**   | Uses the URDF specified by the parameter robot\*description and the joint positions from the topic joint\*states to calculate the forward kinematics of the robot and publish the results using tf <br /> *[robot_state_publisher/robot_state_publisher]*                                                                                             |
| ✅  | ❌  | **`rosbot_system_node`**      | The node communicating with the hardware responsible for receiving and sending data related to engine control <br /> *[rosbot_hardware_interfaces/rosbot_system]*                                                                                                                                                                                   |
| ❌  | ✅  | **`rosbot_gz_bridge`**        | Transmits data about the robot between the Gazebo simulator and ROS. <br /> *[ros_gz_bridge/parameter_bridge]* |
| ✅  | ❌  | **`rosbot_mcu`**             | Microcontroller unit (MCU) communication node: `rosbot_mavlink_bridge`, translating the MCU's MAVLink link to ROS 2. <br /> *[rosbot_mavlink_bridge/rosbot_mavlink_bridge]*                                                                                                                                                                                                                      |
| ✅  | ✅  | **`twist_mux_controller`**   | Chainable controller arbitrating velocity commands from several sources by priority and forwarding the winner straight into the drive controller's reference interfaces — the arbitration runs inside the 100 Hz control loop, not over topics. See [Velocity command arbitration](#velocity-command-arbitration). <br /> *[twist_mux_controller/TwistMuxController]* |

### Available Topics

[control_msgs/DynamicJointState]: https://github.com/ros-controls/control_msgs/blob/master/control_msgs/msg/DynamicJointState.msg
[diagnostic_msgs/DiagnosticArray]: https://docs.ros.org/en/jazzy/p/diagnostic_msgs/msg/DiagnosticArray.html
[geometry_msgs/PoseWithCovarianceStamped]: https://docs.ros.org/en/jazzy/p/geometry_msgs/msg/PoseWithCovarianceStamped.html
[geometry_msgs/TwistStamped]: https://docs.ros.org/en/jazzy/p/geometry_msgs/msg/TwistStamped.html
[nav_msgs/Odometry]: https://docs.ros.org/en/jazzy/p/nav_msgs/msg/Odometry.html
[sensor_msgs/Imu]: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/Imu.html
[sensor_msgs/JointState]: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/JointState.html
[sensor_msgs/Joy]: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/Joy.html
[sensor_msgs/LaserScan]: https://docs.ros.org/en/jazzy/p/sensor_msgs/msg/LaserScan.html
[std_msgs/String]: https://docs.ros.org/en/jazzy/p/std_msgs/msg/String.html
[tf2_msgs/TFMessage]: https://docs.ros.org/en/jazzy/p/tf2_msgs/msg/TFMessage.html

| 🤖  | 🖥️  | TOPIC                                          | DESCRIPTION                                                                                                                   |
| --- | --- | ---------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| ✅  | ✅  | **`autonomous/cmd_vel`**                       | Velocity commands from an autonomy stack (nav2). Priority 10 — yields to `manual/cmd_vel`. <br /> *[geometry_msgs/TwistStamped]* |
| ✅  | ✅  | **`cmd_vel`**                                  | Velocity commands from an unclassified source. Priority 1 — the lowest, kept for backwards compatibility. <br /> *[geometry_msgs/TwistStamped]* |
| ✅  | ✅  | **`diagnostics`**                              | Contains diagnostic information about the robot's systems. <br /> *[diagnostic_msgs/DiagnosticArray]*                         |
| ✅  | ✅  | **`dynamic_joint_states`**                     | Publishes information about the dynamic state of joints. <br /> *[control_msgs/DynamicJointState]*                            |
| ✅  | ✅  | **`imu/data`**                      | Broadcasts IMU (Inertial Measurement Unit) data. <br /> *[sensor_msgs/Imu]*                                                   |
| ✅  | ✅  | **`joint_states`**                             | Publishes information about the state of robot joints. On hardware the `effort` field carries wheel motor torque (measured on ROSbot XL rev 1.1, back-EMF estimate otherwise); in simulation `effort` is `NaN`. <br /> *[sensor_msgs/JointState]*                                      |
| ✅  | ✅  | **`joy`**                             | Publishes joystick input data. <br /> *[sensor_msgs/Joy]*                                      |
| ✅  | ✅  | **`manual/cmd_vel`**                           | Velocity commands from a human operator (gamepad, keyboard teleop). Priority 100 — the highest, so it overrides autonomy. <br /> *[geometry_msgs/TwistStamped]* |
| ✅  | ✅  | **`odometry/filtered`**                        | Publishes filtered odometry data. <br /> *[nav_msgs/Odometry]*                                                                |
| ✅  | ✅  | **`odometry/wheels`**              | Provides odometry data from the base controller of the ROSbot XL. <br /> *[nav_msgs/Odometry]*                                |
| ✅  | ✅  | **`robot_description`**                        | Publishes the robot's description. <br /> *[std_msgs/String]*                                                                 |
| ✅  | ✅  | **`scan`**                                     | Publishes raw laser scan data. <br /> *[sensor_msgs/LaserScan]*                                                               |
| ✅  | ✅  | **`set_pose`**                                 | Changes the robot's `odometry/filtered` pose. <br /> *[geometry_msgs/PoseWithCovarianceStamped]*                                     |
| ✅  | ✅  | **`tf`**                                       | Publishes transformations between coordinate frames over time. <br /> *[tf2_msgs/TFMessage]*                                  |
| ✅  | ✅  | **`tf_static`**                                | Publishes static transformations between coordinate frames. <br /> *[tf2_msgs/TFMessage]*                                     |
| ✅  | ✅  | **`twist_mux_controller/source`**              | Name of the input currently driving the robot: `manual`, `autonomous`, `unknown` or `not_published`. Latched (`transient_local`), republished only on handover. On ROSbot XL `animation_publisher` follows it, so the LED strip shows who is driving. <br /> *[std_msgs/String]* |

There are also additional topics related with the ROSbot firmware. For more information about them, please refer to the [ROSbot Firmware documentation](https://github.com/husarion/rosbot-firmware/blob/jazzy/ROS_API.md).

### Available Services

[std_srvs/SetBool]: https://docs.ros.org/en/jazzy/p/std_srvs/srv/SetBool.html
[husarion_asset_msgs/srv/GetAsset]: https://github.com/husarion/husarion_asset_msgs

| 🤖  | 🖥️  | SERVICE                | DESCRIPTION                                                                                                                                                                |
| --- | --- | ---------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| ✅  | ❌  | **`husarion_asset_server/get_asset`** | Resolves a `package://PKG/REL` URI to bytes (ranged fetch) for the description packages `husarion_asset_server` owns. <br /> *[husarion_asset_msgs/srv/GetAsset]* |
| ✅  | ❌  | **`led_strip/enable`** | ROSbot XL only. Enables (`data: true`) or disables (`data: false`) the LED strip animation. While disabled the `animation_publisher` node neither computes nor publishes the `led_strip` image, and the firmware animation shows instead (idle, or orange MOVING while the wheels move with firmware newer than v2.5.0). The `current_animation` parameter is remembered across the gate, so enabling resumes whatever was selected. <br /> *[std_srvs/SetBool]* |

## Packages

One-line purpose per package; full detail (launch flows, internals) in
[ARCHITECTURE.md](ARCHITECTURE.md#2-packages).

| Package | Description |
| --- | --- |
| [`rosbot`](rosbot/) | Meta-package — pins sibling repos via `*.repos`, no code. |
| [`rosbot_bringup`](rosbot_bringup/) | Hardware entry point: per-model bringup + MCU MAVLink bridge. *Local-only.* |
| [`rosbot_controller`](rosbot_controller/) | ros2_control setup — spawns drive, IMU and joint-state controllers (plus the manipulator on XL). |
| [`rosbot_description`](rosbot_description/) | URDF/xacro for hardware and simulation, robot configurations, `robot_state_publisher`. |
| [`rosbot_gazebo`](rosbot_gazebo/) | Gazebo simulation launch and robot spawning. *Local-only.* |
| [`rosbot_hardware_interfaces`](rosbot_hardware_interfaces/) | C++ ros2_control plugins (`RosbotSystem`, `RosbotImuSensor`) — the firmware ABI. |
| [`rosbot_joy`](rosbot_joy/) | Joystick teleop for driving (`joy_node` + `teleop_twist_joy`). |
| [`rosbot_localization`](rosbot_localization/) | EKF fusing wheel odometry + IMU → `odometry/filtered`. |
| [`rosbot_moveit`](rosbot_moveit/) | MoveIt manipulation for the OpenMANIPULATOR-X (XL only) — see [MANIPULATOR.md](MANIPULATOR.md). |
| [`rosbot_utils`](rosbot_utils/) | Utilities: firmware flashing, robot configuration, udev rules, battery alert, LED strip. |
