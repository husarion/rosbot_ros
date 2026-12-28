# ARCHITECTURE.md — `rosbot_ros`

How the repo is wired: packages, roles, integration points. Public topics → [ROS_API.md](ROS_API.md). Build/test workflow → [CLAUDE.md](CLAUDE.md).

---

## 1. Big picture

```text
                         ┌────────────────────────────────┐
   ros2 launch ...       │    rosbot_bringup / *_gazebo   │   entry point (single launch call)
                         │    rosbot.yaml / rosbot_xl.yaml│
                         │    simulation.yaml             │
                         └─────────────┬──────────────────┘
                ┌──────────────────────┼──────────────────────────┐
                ▼                      ▼                          ▼
       ┌────────────────┐    ┌─────────────────┐         ┌──────────────────┐
       │ mavlink.launch │    │ rosbot_controller│         │  rosbot_joy      │
       │  (HW only)     │    │   controller.yaml│         │   joy.yaml       │
       └───────┬────────┘    └─────────┬───────┘         └──────────────────┘
               │                       │ include
               │                       ▼
               │            ┌──────────────────────┐
               │            │ rosbot_description    │ — URDF/xacro + robot_state_publisher
               │            └──────┬───────────────┘
               ▼                   ▼ <ros2_control> in URDF
       ┌──────────────────────┐   ┌─────────────────────────────┐
       │ rosbot_mavlink_bridge│   │ controller_manager + drivers │
       │  (MAVLink ↔ ROS 2)   │   │  diff/mecanum, imu_broadcaster│
       │                      │   │  joint_state_broadcaster      │
       └─────────┬────────────┘   │  (manipulator_controller XL)  │
                 │                └──────────────┬───────────────┘
                 ▼                               ▼
       ┌──────────────────────────────┐    ┌──────────────────────────┐
       │ STM32 firmware               │    │ rosbot_hardware_interfaces│ (HW only)
       │  ${FIRMWARE_VERSION}         │    │  RosbotSystem, RosbotImuSensor │
       │  MAVLink v2                  │    └──────────────────────────┘
       └──────────────────────────────┘

       ┌────────────────────────┐    ┌──────────────────────┐
       │ rosbot_localization    │    │ rosbot_utils          │
       │  ekf → odom/filtered   │    │  battery_alert        │
       └────────────────────────┘    │  flash_firmware, LED  │
                                     └──────────────────────┘

       ┌────────────────────────────────────────┐
       │ rosbot_moveit  (XL manipulation only)  │ — move_group, servo, dock/home
       └────────────────────────────────────────┘
```

**HW vs sim split:** HW → `mavlink.launch.py` (`rosbot_mavlink_bridge`), then `controller_manager` runs with `RosbotSystem`/`RosbotImuSensor` plugins. Sim → `rosbot_gazebo/spawn_robot.yaml` skips `controller_manager` (hosted by `gz_ros2_control/GazeboSimSystem` plugin inside Gazebo).

---

## 2. Packages

### `rosbot` — meta

`ament_cmake`, no code. Ships [rosbot/rosbot_hardware.repos](rosbot/rosbot_hardware.repos) + [rosbot/rosbot_simulation.repos](rosbot/rosbot_simulation.repos) — pin commits of `husarion_components_description`, `husarion_controllers`, `husarion_gz_worlds`, `tf_namespace_bridge`, `rosbot-firmware` (HW only — provides `rosbot_mavlink_bridge`), `husarion_asset_msgs` (HW only — message contract for `husarion_asset_server`). `dynamixel_hardware_interface` / `open_manipulator` commented out (apt-installed; pinned for reference).

### `rosbot_bringup` — HW entry point

- [rosbot.yaml](rosbot_bringup/launch/rosbot.yaml) / [rosbot_xl.yaml](rosbot_bringup/launch/rosbot_xl.yaml) per model; [bringup.yaml](rosbot_bringup/launch/bringup.yaml) dispatches by `robot_model`.
- [mavlink.launch.py](rosbot_bringup/launch/mavlink.launch.py) — included when `hardware_bridge:=True`. Runs `configure_robot` (firmware version check against `FIRMWARE_VERSION` + `NS:<ns>` handshake; rc≠0 → `Shutdown`), then `rosbot_mavlink_bridge` (serial 921600 on ROSbot, Ethernet on XL).
- `husarion_asset_server` node (`pkg: husarion_asset_server`, `exec: asset_server`), toggled by the `asset_server` arg (default `True`). Runs inside the driver's own `push_ros_namespace` group, so it gets the right namespace at startup — no separate re-announce-on-restart step needed. Auto-derives its owned `package://` set from the co-located `robot_description`.
- XL extras: `led_strip`, `led_animation`, `battery_alert` args.
- Tests: [test_bringup.py](rosbot_bringup/test/test_bringup.py), [test_launch_offline.py](rosbot_bringup/test/test_launch_offline.py), [test_namespace_isolation.py](rosbot_bringup/test/test_namespace_isolation.py) (shared helpers in [bringup_helpers.py](rosbot_bringup/test/bringup_helpers.py)). Driven with `hardware_bridge:=False` + `asset_server:=False` + fake HW topics, so they run in CI without a network fetch.

### `husarion_asset_server` — vendored asset provider (external binary)

[husarion_asset_server/CMakeLists.txt](husarion_asset_server/CMakeLists.txt) fetches + sha256-verifies the prebuilt release binary from [husarion/husarion_asset_server](https://github.com/husarion/husarion_asset_server) and installs it as an ordinary ament package (`lib/husarion_asset_server/asset_server`) — same package name upstream's own `ament_cargo` manifest would produce, so `ros2 launch`/`ros2 run` resolve it identically. Not built from source: the Rust/r2r + `colcon-ros-cargo`/`cargo-ament-build` toolchain isn't part of this workspace's build environment (dev machines, CI, the `rosbot-snap` build). Bump `ASSET_SERVER_VERSION` (CMakeLists.txt) to pull a newer release — that is the only pin; `<version>` in package.xml tracks rosbot_ros releases and is rewritten repo-wide by the release tooling, so the two never match. Runtime depends on `husarion_asset_msgs` (message contract, vcs-imported via `rosbot_hardware.repos`).

### `rosbot_controller` — ros2_control + manipulator

- [controller.yaml](rosbot_controller/launch/controller.yaml) — sed-resolves `controllers.yaml` → `/tmp/rosbot_controller_<ns>.yaml` (substitutes `<namespace>/`, `<manipulator_state>`, `<mecanum>`, `<drive_controller>`), starts `controller_manager` (HW only), spawns `{differential,mecanum}_drive_controller` + `imu_broadcaster` + `joint_state_broadcaster` + `twist_mux_controller` after 3 s. If `configuration` starts with `manipulation` → `manipulator.yaml` after 5 s (MoveIt, servo, home). The arm controllers live on a separate `manipulator_controller_manager`, driven by `manipulator_supervisor` — see [§12](#12-manipulator-controller_manager-isolation).
- [manipulator.yaml](rosbot_controller/launch/manipulator.yaml) — `manipulator_controller` + `gripper_controller` (both JTC), `move_group.launch.py`, `servo.launch.py`, `home.launch.py` (after 10 s, with MoveIt config injection).
- Spawner remaps drive controller's `~/cmd_vel:=cmd_vel`, `~/odom:=odometry/wheels`, `~/imu:=imu/data` — canonical public names. The `~/cmd_vel` remap is inert while `twist_mux_controller` is active (chained mode) and only takes over if the mux fails to spawn.
- **Velocity arbitration** — `twist_mux_controller` (from `husarion_controllers`) claims the drive controller's reference interfaces and forwards the highest-priority input that published within 0.2 s: `manual/cmd_vel` (100) > `autonomous/cmd_vel` (10) > `cmd_vel` (1). Arbitration runs in the 100 Hz control loop, not over topics. It is pointed at the right controller by `drive_controller` + `holonomic`, both sed-substituted from the `mecanum` arg; the mux derives the interface names itself, because the two drive controllers name them differently (`diff_drive`: `linear|angular/velocity`; husarion mecanum: `linear/{x,y}` + `angular/z`). Contract guarded by [test_controllers_yaml.py](rosbot_controller/test/test_controllers_yaml.py).
- `scripts/arm_control active|inactive [--namespace NS]` — toggles `OpenManipulatorXSystem` + arm controllers on `/<ns>/manipulator_controller_manager` (`NS` defaults to `ROBOT_NAMESPACE`).
- `scripts/manipulator_supervisor` — owns the arm's `manipulator_controller_manager` ([§12](#12-manipulator-controller_manager-isolation)).

### `rosbot_description` — URDF, configurations

- xacro in [urdf/](rosbot_description/urdf/): `rosbot[_xl].urdf.xacro` (top-level, args: `mecanum`, `controller_config`, `namespace`, `use_sim`, `components_config`, XL+`manipulator_serial_port`, `configuration`); `common/ros2_control.urdf.xacro` (HW vs Gazebo `<plugin>`); `common/gazebo.urdf.xacro` (sim-specific + namespace remap block for CM services); `open_manipulator/` for XL manipulation.
- XL configurations in [config/rosbot_xl/](rosbot_description/config/rosbot_xl/): `basic`, `telepresence`, `autonomy` (LDR06+CAM11), `manipulation`, `manipulation_pro`, `custom`. Component schema from `husarion_components_description`.
- [launch/rosbot[_xl].yaml](rosbot_description/launch/) starts `robot_state_publisher` (URDF → `/tmp/rosbot[_xl]_description_<ns>.urdf`, `/` in `<ns>` replaced by `_`); `tf_namespace_bridge` runs as a separate process started from `rosbot_bringup/launch/rosbot[_xl].yaml` and `rosbot_gazebo/launch/spawn_robot.yaml`. **Do not compose them into a `node_container`** — see CLAUDE.md §9 2026-08-12 for why (`LoadComposableNodes` races with `on_exit: shutdown` on `ros2_control_node` via a shared `launch_ros` internal singleton, corrupting shutdown for every bringup, not just crashes). `tf_namespace_bridge` is a public arg (bool); its config path is an internal `let` resolved from `config_dir`, same pattern as `components_config` — owned by this package (`config/tf_namespace_bridge.yaml`), not duplicated per caller. Optional `joint_state_publisher` mock_joints. [launch/rviz.yaml](rosbot_description/launch/rviz.yaml).
- `hooks/setup_envs.sh.in` appends `share/` to `GZ_SIM_RESOURCE_PATH` + `GAZEBO_MODEL_PATH`.
- Tests: [test_xacro.py](rosbot_description/test/test_xacro.py).

### `rosbot_gazebo` — simulation

- [simulation.yaml](rosbot_gazebo/launch/simulation.yaml) → `gz_sim` (via `husarion_gz_worlds`) + `parameter_bridge` (`/clock`) + delegates to [spawn_robot.yaml](rosbot_gazebo/launch/spawn_robot.yaml).
- `spawn_robot.yaml`: sed-resolves [rosbot_bridge.yaml](rosbot_gazebo/config/rosbot_bridge.yaml) → `push_ros_namespace` group + `use_sim_time:=True` → `tf_namespace_bridge` (if ns≠'') → `cmd_vel` bridge + `ros_gz_sim/create` → `husarion_components_gazebo/gz_components.launch.py` (sensor bridges) → `rosbot_controller/controller.yaml use_sim:=True` (no CM — Gazebo plugin) → `rosbot_joy` / `rosbot_localization` / optional RViz.
- Tests: [test_launch_offline.py](rosbot_gazebo/test/test_launch_offline.py) — offline launch/schema checks. Real-Gazebo tests were removed; this runs in CI.

### `rosbot_hardware_interfaces` — ros2_control plugins (C++)

`pluginlib` exports:

- `RosbotSystem` (`SystemInterface`) — 4 wheel joints, `velocity` cmd → MCU via `motors_cmd` `Float32MultiArray` (order from `velocity_command_joint_order` param). State interfaces per joint: `position`, `velocity`, and optional `effort` (motor torque from `_motors/feedback`; declared in the HW URDF, absent in sim → effort published as `NaN` there).
- `RosbotImuSensor` (`SensorInterface`) — subscribes `_imu/data` from MCU, exposes 10 state interfaces.
- Params: `connection_timeout_ms`, `connection_check_period_ms`. Defined in [common/ros2_control.urdf.xacro](rosbot_description/urdf/common/ros2_control.urdf.xacro).
- `on_activate` waits for the first MCU message by calling `Subscription::take()` itself. It runs inside a controller_manager executor callback, so waiting for the executor to deliver the message deadlocks a single-threaded or events executor. Guard: [test_activation.cpp](rosbot_hardware_interfaces/test/test_activation.cpp).

- `RosbotSystem::read()` keeps returning the last wheel state when `_motors/feedback` stops. After 0.5 s it logs an error and publishes ERROR on `diagnostics`; it does not deactivate the hardware or change the reported speeds.

**This is the firmware ABI** — topic / payload changes require synchronized firmware update.

### `rosbot_joy` — joystick (drive only)

Config-only, one `config/<robot_model>/config.yaml` per model (turbo speed follows the drive controller limit). `joy.yaml` starts standard `joy/joy_node` + `teleop_twist_joy/teleop_node` (mapped to `manual/cmd_vel` via the `joy_vel` arg — the top-priority arbitration input, so the pad beats nav2). Arm control (`joy2servo`) moved to `rosbot_moveit` in 2026-05-15. Pad layout: `.docs/gamepad_*.drawio.png`.

### `rosbot_localization` — EKF

[ekf.yaml](rosbot_localization/launch/ekf.yaml) → `robot_localization/ekf_node` fusing `odometry/wheels` (vx, vy, vyaw) + `imu/data` (yaw, dyaw) → `odometry/filtered` @ 50 Hz, `two_d_mode: true`. EKF publishes `odom→base_link` TF (drive controllers have `enable_odom_tf: false`). Covariances **empirically tuned** — "values measured experimentally" comments are NOT placeholders.

### `rosbot_moveit` — manipulation (XL only)

- MoveIt config for `rosbot_xl` + OpenMANIPULATOR-X (SRDF, kinematics, OMPL, Pilz, joint_limits, moveit_servo, moveit_controllers, initial_positions). 4-DoF arm → `kinematics.yaml` keeps `position_only_ik: true` (KDL can't satisfy orientation otherwise).
- [move_group.launch.py](rosbot_moveit/launch/move_group.launch.py) — `MoveItConfigsBuilder`, overrides `robot_description` with same xacro as bringup (`configuration:='manipulation'`).
- [servo.launch.py](rosbot_moveit/launch/servo.launch.py) — `moveit_servo/servo_node` + `joy2servo`. `moveit_servo.yaml` uses relative `monitored_planning_scene_topic` (upstream `/planning_scene` strips namespace). Both nodes are gated by `servo_enabled` (default inherited from [manipulator.yaml](rosbot_controller/launch/manipulator.yaml)'s `arm_activate`) — `servo_node` isn't a lifecycle node, its collision loop can't be paused once started (~91% of one core, see [MANIPULATOR.md](MANIPULATOR.md)), so skipping the launch is the only way to avoid the cost when the arm isn't used.
- [rviz.launch.py](rosbot_moveit/launch/rviz.launch.py) — RViz + MotionPlanning + servo; sed-resolved `/tmp/rosbot_moveit_<ns>.rviz`.
- C++: [arm_pose_mover](rosbot_moveit/src/arm_pose_mover.cpp) shared lib (RAII executor + retry loop + namespaced MGI Options) used by [dock](rosbot_moveit/src/dock.cpp) + [home](rosbot_moveit/src/home.cpp). [joy2servo](rosbot_moveit/src/joy2servo.cpp): two modes (`X`=JOINT_JOG, `Y`=Cartesian XYZ via local KDL IK with `position_only_ik` → JointJog to skip servo's singularity guard). TWIST removed (pseudo-inverse Jacobian singularity check fails <6 DoF — see [moveit_msgs#185](https://github.com/moveit/moveit_msgs/issues/185)). All three pass `node->get_namespace()` as 3rd `MGI::Options` arg.
- OMPL trimmed to 3 planners (`RRTConnect`, `RRTstar`, `PRMstar`); gripper group keeps single `RRTConnect` (named-target moves still go through OMPL). Joystick gripper bypasses MoveIt — `joy2servo` publishes `JointTrajectory` directly on `gripper_controller/joint_trajectory`.
- See [MANIPULATOR.md](MANIPULATOR.md) for limits, troubleshooting, safety.

### `rosbot_utils` — utilities

- Scripts (in `lib/rosbot_utils`): `flash_firmware` (flashes `rosbot[_xl]-${FIRMWARE_VERSION}.bin` from [firmware/](rosbot_utils/firmware/) ), `configure_robot` (pre-comm: FW string check + `NS:` handshake), `create_config_dir <dst>` (snap config), `install_udev_rules` (FTDI 0403:6015 → `/dev/rosbot`, 0403:6014 → `/dev/manipulator`), `battery_alert` (Python node with `generate_parameter_library` schema), `animation_publisher` (C++ node publishing `led_strip`; animation picked by the `current_animation` parameter from PNGs auto-discovered in `share/rosbot_utils/animations` plus an optional user dir, the reserved `none` publishes nothing; a `led_strip/enable` `SetBool` service stops/resumes computing + publishing the image at runtime without losing the selection). Supersedes the retired `led_strip_car_wave` / `led_strip_rainbow` nodes.
- Python modules: `mcu_manager_ftdi.py`, `mcu_manager_uart.py`, `utils.py`, `firmware_version.py` (single FW version source).
- Launches: `battery_alert.yaml`.
- Per-model configs: [config/rosbot_xl/config.yaml](rosbot_utils/config/rosbot_xl/config.yaml) — `battery_alert` thresholds plus `animation_publisher`'s `led_count` and its `twist_mux_controller/source` following (`follow_cmd_vel_source`, `standby_animation`, `manual_action_animation`, `autonomous_action_animation`). Loaded by `rosbot_xl.yaml` ahead of the launch-arg parameters, so `led_animation` / `config_dir` still win.

---

## 3. Launch flows

### 3.1 Real ROSbot (XL)

1. `ros2 launch rosbot_bringup rosbot_xl.yaml`.
2. `mavlink.launch.py` runs `configure_robot` (FW check vs `FIRMWARE_VERSION` + `NS:<ns>` ACK + `END` close) → on success starts `rosbot_mavlink_bridge`.
3. `rosbot_controller/controller.yaml` → sed-resolves `controllers.yaml`, `robot_state_publisher` with resolved URDF (`use_sim=False`, `<ros2_control>` uses `RosbotSystem`/`RosbotImuSensor`), after 3 s `controller_manager` + spawners, after 5 s `manipulator.yaml` if `configuration ∈ {manipulation, manipulation_pro}`.
4. `rosbot_joy/joy.yaml`, `rosbot_localization/ekf.yaml`, (XL) `animation_publisher` if `led_strip:=True`.

### 3.2 Simulation (XL)

1. `ros2 launch rosbot_gazebo simulation.yaml robot_model:=rosbot_xl`.
2. `gz_sim` with `husarion_world.sdf` + `/clock` bridge.
3. `spawn_robot.yaml` group: resolve `rosbot_bridge.yaml` → cmd_vel bridge → `ros_gz_sim/create -topic robot_description` → `gz_components` sensor bridges → `controller.yaml use_sim:=True` → joy / EKF / RViz.

### 3.3 Manipulator (HW XL `configuration:=manipulation`)

- Arm idle on startup unless `arm_activate:=True`.
- Runtime: `ros2 run rosbot_controller arm_control active`.
- Control: pad OR RViz MotionPlanning. **Not both at once.**
- Safe shutdown: `arm_control inactive` (warning: arm falls under gravity — hold it).

---

## 4. External configuration (`config_dir`)

Every launch accepts `config_dir` (default `''`). When non-empty, paths flip from `<pkg-share>/config/…` to `<config_dir>/<pkg>/config/…`. Snap relies on this for native editing without rebuild.

```bash
ros2 run rosbot_utils create_config_dir ~/my_rosbot_config
```

Creates: `rosbot_controller/config/`, `rosbot_description/config/`, `rosbot_joy/config/`, `rosbot_localization/config/`, `rosbot_moveit/config/`, `rosbot_utils/config/` + `firmware/`.

---

## 5. Namespacing + multirobot

- `ROBOT_NAMESPACE` env → `namespace` arg. Inside launch: `push_ros_namespace` prefixes every node with `/<ns>/`.
- TF namespaced via `set_remap /tf → tf` and `/tf_static → tf_static` in every launch. Global `/tf` (for nav2 / multirobot RViz) bridged by [tf_namespace_bridge](https://github.com/husarion/tf_namespace_bridge) — `tf_namespace_bridge:=True` + `namespace≠''`. `frame_filters` (glob on `child_frame_id`) controls which frames bridge; default `['*']` = pass-through. Runs as its own process, launched from `rosbot_bringup` / `rosbot_gazebo` (not composed with `robot_state_publisher`, see §2). Single config, owned by `rosbot_description`: [rosbot_description/config/tf_namespace_bridge.yaml](rosbot_description/config/tf_namespace_bridge.yaml) (override via `config_dir` like any other package config).
- Multirobot sim: `spawn_robot.yaml` per robot with distinct `namespace` + `(x,y,z)`.
- IMU `sensor_name: <namespace>/imu` (placeholder sed-replaced) — Gazebo needs unique sensor names.

### Sim vs HW divergence (intentional, upstream constraint)

- **HW** — every node lives in `GroupAction` with `push_ros_namespace`. Canonical idiom, handles every service/topic/action.
- **Sim** — `controller_manager` is hosted by `gz_ros2_control-system` plugin inside the Gazebo process, loaded by `gz_sim` BEFORE `LaunchContext` can apply `push_ros_namespace`. The plugin's `<ros><namespace>` handles relative names; absolute names (`/controller_manager/list_controllers` etc. + `/diagnostics` / `/tf` / `/tf_static` / introspection topics) need explicit URDF `<remapping>` entries in [common/gazebo.urdf.xacro](rosbot_description/urdf/common/gazebo.urdf.xacro). The `controller` macro emits the block per plugin instance, keyed by `controller_manager_name` (one for `controller_manager`, one for `manipulator_controller_manager`) — 14 entries each, the full public CM surface in `ros-jazzy-controller-manager` (11 services + 3 diagnostic topics).

Regression guards: [test_namespace_isolation.py](rosbot_bringup/test/test_namespace_isolation.py) (HW), [test_xacro::test_gazebo_urdf_namespace_remappings](rosbot_description/test/test_xacro.py) (sim URDF).

---

## 6. Public topics (excerpt)

Full list → [ROS_API.md](ROS_API.md). All namespaced when `ROBOT_NAMESPACE` set.

| Direction | Topic | Comment |
|---|---|---|
| sub | `manual/cmd_vel` (TwistStamped) | twist_mux input, priority 100 — gamepad / teleop |
| sub | `autonomous/cmd_vel` (TwistStamped) | twist_mux input, priority 10 — nav2 |
| sub | `cmd_vel` (TwistStamped) | twist_mux input, priority 1 — unclassified |
| pub | `twist_mux_controller/source` | which input currently drives the robot |
| pub | `odometry/wheels` | drive controller, covariances tuned empirically |
| pub | `imu/data` | imu_broadcaster (HW: rosbot_imu_sensor → broadcaster) |
| pub | `odometry/filtered` | EKF fusion |
| pub | `tf`, `tf_static` | rsp + drive (`enable_odom_tf:false`, so mostly EKF) |
| pub | `joint_states` | joint_state_broadcaster |
| pub | `scan` | raw lidar |
| pub/sub | `joy` | manual control |
| pub | `dynamic_joint_states`, `diagnostics`, `robot_description` | ros2_control standard |

---

## 7. Firmware + pre-communication

- One binary per model: `rosbot_utils/firmware/rosbot[_xl]-${FIRMWARE_VERSION}.bin` (MAVLink only). Version pinned in [`rosbot_utils.firmware_version`](rosbot_utils/rosbot_utils/firmware_version.py) — `configure_robot` rejects any other FW string.
- Flash: `ros2 run rosbot_utils flash_firmware --robot-model rosbot[_xl]`. XL → `--usb` auto (FTDI); ROSbot → UART over GPIO (gpiochip reset).
- Pre-comm serial protocol: MCU emits `FW: ${FIRMWARE_VERSION}\n` → host `NS:<namespace>\n` → MCU `ACK\n` → host `END\n` (closes pre-comm without waiting on the 2.5 s firmware timeout; older firmware ignores it).
- USB-B PC development: see [CONTRIBUTING.md](CONTRIBUTING.md) (requires manual `btn1`/`btn2` + reset).

---

## 8. Where to find what

| Looking for... | Go to... |
|---|---|
| public topic / node names | [ROS_API.md](ROS_API.md) |
| launch arguments | [README.md](README.md), `ros2 launch <p> <f> -s` |
| build / commit | [CLAUDE.md](CLAUDE.md), [CONTRIBUTING.md](CONTRIBUTING.md) |
| XL arm behavior / restart | [MANIPULATOR.md](MANIPULATOR.md) |
| Dynamixel comm errors / arm jumps | section 10 below |
| why the arm is tuned the way it is | section 11 below |
| drive parameters | `rosbot_controller/config/<model>/controllers.yaml` |
| EKF parameters | `rosbot_localization/config/config.yaml` |
| YAML launch example | any `*.yaml` under `*/launch/` |
| URDF geometry | `rosbot_description/urdf/<model>/body.urdf.xacro` |
| MoveIt SRDF / IK | `rosbot_moveit/config/rosbot_xl.srdf`, `kinematics.yaml` |
| HW plugins | `rosbot_hardware_interfaces/src/*.cpp`, `rosbot_hardware_interfaces.xml` |
| firmware + protocol | `rosbot_utils/firmware/`, `rosbot_utils/scripts/configure_robot` |
| Docker | `docker/Dockerfile.{hardware,simulation}`, `docker/compose.*.yaml` |
| CI | `.github/workflows/{ci,tests,build-docker,backport}.yaml` |

---

## 9. External boundaries

- `husarion_components_description` — component schema, per-type xacro macros (LDR06, CAM11, …). Change = URDF rebuild.
- `husarion_controllers/husarion_mecanum_drive_controller` — mecanum controller.
- `husarion_gz_worlds` — SDF world + plugins. Default: `husarion_world.sdf`.
- `tf_namespace_bridge` — TF bridge code.
- `husarion_asset_msgs` — `GetAsset`/`AssetProviderInfo` message contract; spec-by-README for third-party providers/clients.
- `husarion_asset_server` — the `asset_server` binary itself; vendored (not built from source), see the package section above.
- `rosbot-firmware` (<https://github.com/husarion/rosbot-firmware>) — STM32 firmware. MCU topics documented in its own `ROS_API.md`.

- `open_manipulator_description` — upstream OpenMANIPULATOR-X description. Its ros2_control xacro is vendored locally, see section 10.

All pinned in `rosbot/rosbot_*.repos`. Bump = check `test_xacro` + `controllers.yaml` collisions.

---

## 10. Dynamixel communication

At `update_rate: 100` Hz the controller_manager loop has a 10 ms budget. Under realistic load
(`servo_node` running, i.e. `arm_activate:=True`) the Dynamixel `read()` intermittently blocks
for **13-20 ms**, overrunning that budget. `joint_trajectory_controller` then advances
`traj_time_` by the whole elapsed period and samples the trajectory with no interpolation over
the skipped span, so the arm visibly freezes for a fraction of a second and then jumps.

**The bus is not at fault.** HW-measured 2026-09-11 with the driver stopped: 20 000
back-to-back `FastSyncRead` transactions over the same U2D2, hubs and cabling produced zero
errors; all five XM430-W350 report `Hardware Error Status` 0x00, `Return Delay Time` 0, baud
1 Mbps consistent. Same result with all six CPU cores saturated.

**Nor is it the protocol.** Normal `SyncRead` issues one USB round-trip per servo and
`FastSyncRead` only one in total, yet both show the same 13-25 ms spikes. The RT thread also
already holds `SCHED_FIFO` (the `realtime` group grants rtprio 98), so plain preemption does
not explain it either. The blocking most likely comes from USB contention -- the U2D2 shares
the USB 2.0 controller with the RPLidar and the STM32's FTDI -- but this was **not** confirmed.

**Fix.** `rosbot_description/urdf/open_manipulator/open_manipulator_x_position.ros2_control.xacro`
is a local copy of the upstream xacro whose only deviation is `is_async="true"` on the
`<ros2_control>` tag. The hardware component then runs its read/write in its own FIFO thread,
so a slow read no longer stalls the arm's control loop. (Since §12 the drive controllers run
under a separate controller_manager.) Keep the file in sync with `open_manipulator_description`.

HW-measured over ~8 min each, 100 Hz, `servo_node` active:

| | overruns | comm errors | hardware deactivations |
|---|---|---|---|
| without `is_async` | **7** | 0 | 0 |
| with `is_async` | **0** | 2 | 0 |

The handful of comm errors that appear with async self-recover and never deactivate
`OpenManipulatorXSystem`; without async the loop instead met its deadline but skipped
trajectory. Trading a logged, recovered read for a missed control cycle is the better deal.

**Known upstream trap.** `dynamixel_hardware_interface` probes Fast Sync Read at startup and
sets `fast_read_permanent_` on the **first success**, which makes its fallback-to-normal-
`SyncRead` branch unreachable for the rest of the process lifetime. A bus that is healthy at
startup but degrades later can therefore never fall back. Not hit here, but it is why a
degrading bus produces an unbounded error stream rather than a protocol downgrade. Upstream
reports of the same symptom: ROBOTIS-GIT/dynamixel_hardware_interface#83, #84, #79.

**Gotcha.** An XML comment inside the `ros2_control` macro must not contain `": "` -- the
launch passes `robot_description` through `yaml.safe_load()`, where colon-space is a mapping
indicator. `xacro` renders such a file happily; the failure only shows at launch. Validate
generated URDFs with `yaml.safe_load`, not just a successful xacro run.

## 11. Manipulator control internals

The "why" behind choices that [MANIPULATOR.md](MANIPULATOR.md) only states as instructions.

**`joy2servo` runs its own IK instead of using `moveit_servo`'s Cartesian path.**
`moveit_servo`'s POSE/TWIST paths run a singularity guard on the full 6xN Jacobian, which
trips on any 4-DoF pose (see [moveit_msgs#185](https://github.com/moveit/moveit_msgs/issues/185)).
The JointJog path does not run that guard, so `joy2servo` integrates stick velocity into a
target EE pose, solves position-only IK with KDL in-process, and publishes joint velocities
as JointJog.

**`cartesian_max_joint_velocity` is a safety bound, not a comfort setting.**
KDL IK "branch jumps" near singularities can produce multi-rad/s spikes. Without the cap
those overshoot `self_collision_proximity_threshold` within a single `collision_check_rate`
tick, i.e. the arm moves further than the collision checker can react to. The cap is applied
as one scaling factor across all joints so the EE direction is preserved.

**`servo_node` cannot be paused at runtime.** It is a plain `rclcpp::Node`, not a lifecycle
node, so once started its collision-checking loop runs continuously: measured at ~91% of one
CPU core on a Jetson Orin Nano with the arm idle. Hence `servo_enabled` is a launch-time
switch only; `arm_control inactive` does not stop it.

**`dock.launch.py` exists to inject kinematics parameters.** The wrapper passes
`robot_description_kinematics` etc. so the `MoveGroupInterface` inside `dock` does not log
`No kinematics plugins defined`. The executable still runs bare for a quick test:
`ros2 run rosbot_moveit dock --ros-args -r __ns:=/$ROBOT_NAMESPACE`.

---

## 12. Manipulator controller_manager isolation

**Problem.** ros2_control loads hardware all-or-nothing: in `ResourceManager::load_and_initialize_components`
(4.48) the first component whose `on_init` fails breaks the loop and `resource_storage_->clear()`
drops **every** component, and `DynamixelHardware` pings the servos inside `on_init`. A ROSbot XL
configured as `manipulation*` without the arm (production tests the bare robot) therefore lost
the drive as well; the node then segfaulted in `pal_statistics` introspection of the cleared
interfaces, and `on_exit: shutdown` took the whole driver down.

**Design.** The same two-controller_manager layout on hardware and in simulation, so controller
manager names, spawners, `arm_control` and the snap's arm scripts are identical in both.

- `rosbot_xl.urdf.xacro` has `robot_ros2_control` / `manipulator_ros2_control` switches; the
  defaults (`True` / `False`) are the drive's description, which `robot_state_publisher`
  publishes: all links, no arm `<ros2_control>`.
  `manipulator_supervisor` gets the complement (arm block only) as a parameter and publishes
  it on `manipulator_controller_manager/robot_description`, repeatedly until the arm
  controller_manager's services appear. Those are created only after a successful hardware
  init (`init_services()` follows `load_and_initialize_components`), so their absence after
  `hardware_init_timeout` means a failed init — the node would otherwise wait forever for a new
  description. A single latched sample was HW-observed to miss a restarted subscriber.
- Hardware: `manipulator_supervisor` pings Dynamixel ID 11, then runs `ros2_control_node` (renamed
  `controller_manager:__node:=manipulator_controller_manager` — a bare `__node:=` would also
  rename the Dynamixel plugin's internal node and duplicate the name) and the spawners as child
  processes. It restarts them when the child exits or `OpenManipulatorXSystem` leaves
  `active`/`inactive`. Children get `PR_SET_PDEATHSIG` so a killed supervisor never leaves an
  orphan holding the serial port.
- Failed restarts back off (5 s doubling to `max_retry_period`, 300 s). A flaky arm used to
  restart the stack every ~35 s; each cycle creates and destroys DDS participants and writers,
  and that churn hits a Fast DDS 2.14.7 deadlock (`PDP::removeWriterProxyData` holds the PDP
  mutex while `WriterProxy::stop` waits for the event thread, which waits for the PDP mutex in
  `check_remote_participant_liveliness`). The affected process keeps running but leaves the
  graph; HW-observed on `rosbot_mcu` (no battery, IMU or wheel states) on 2026-11-05.
- The arm has its own `manipulator_joint_state_broadcaster`; `joint_states` now has two
  publishers. `robot_state_publisher` and MoveIt merge partial messages; `joy2servo` ignores
  messages without the arm joints so a wheels-only message cannot seed IK with zeros.
- Simulation: the drive's description carries a second `gz_ros2_control` plugin
  (`controller_manager_name` = `manipulator_controller_manager`, its `robot_description` remapped
  to the supervisor's topic, own service remapping block — see §5). The plugin blocks the model
  load until that description arrives, and `gz_ros2_control` cannot restart it on its own, so in
  sim the supervisor skips the ping and restarts: it publishes the description until the
  services appear, spawns the controllers and stays up.
- `hardware_components_initial_state` for the arm lives only on `manipulator_controller_manager`;
  the drive's controller_manager has no arm entries at all.

**MoveIt model.** `move_group` and `servo_node` get no `robot_description` parameter, so MoveIt's
`rdf_loader` falls back to the latched `robot_description` topic from `robot_state_publisher`
(`SynchronizedStringParameter`, moveit 2.12.4). Before, both built their own URDF from
`manipulation.yaml`, so on `manipulation_pro` MoveIt did not know about the `man01_bracket` + ZED
on `link5` and could not keep them off the platform. The SRDF disables only the three pairs
that were in contact in 100% of 2000 random arm states (`link4`/`link5` – bracket, bracket – ZED);
bracket/ZED vs `body_link`, wheels, lidar and antenna stay checked (7–10% of random states hit
`body_link`).

HW-verified 2026-09-29 on ROSbot XL + OpenMANIPULATOR-X: arm connected (inactive and active +
auto-home), port missing at startup (drive active, supervisor waiting), arm port appearing at
runtime (arm up in ~10 s, drive untouched), a Dynamixel init failing on CRC errors (restarted),
and the arm disconnected while running (`SYNC_READ_FAIL` → `unconfigured` detected in ~6 s,
reconnected ~5 s after re-plugging; drive controllers active throughout). Sim-verified the same
day in Gazebo (namespaced, `manipulation_pro`): both plugins up, auto-home and dock via MoveIt.
