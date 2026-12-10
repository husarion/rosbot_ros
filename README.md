# ROSbot ROS

ROS 2 packages for Husarion ROSbot Series.

<p align="center">
  <img src="https://husarion.com/img/howToStart/rosbot3/rosbot3-preview2.png" alt="ROSbot" width="45%"/>
  <img src="https://husarion.com/img/rosbot_xl/RbXL_5_medium.png" alt="ROSbot XL" width="40%"/>
</p>

| ROS distro | Supported |
| ---------- | --------- |
| Jazzy      | ✅ |
| Humble     | ❌ last supported: [`humble`](https://github.com/husarion/rosbot_ros/tree/humble) tag |
| Noetic     | ❌ last supported: [`noetic`](https://github.com/husarion/rosbot_ros/tree/noetic) tag |

## 📚 ROS API

Documentation is available in ROS_API.md.

## 🚀 Quick Start

### ⚙️ Prerequisites

1. Install all necessary tools:

   ```bash
   sudo apt-get update
   sudo apt-get install -y python3-pip ros-dev-tools
   ```

2. Create a workspace folder and clone the rosbot_ros repository:

   ```bash
   mkdir rosbot_ws
   cd rosbot_ws
   git clone -b jazzy https://github.com/husarion/rosbot_ros.git src/rosbot_ros
   ```

### Build

```bash
source /opt/ros/$ROS_DISTRO/setup.bash

vcs import src < src/rosbot_ros/rosbot/rosbot_hardware.repos
vcs import src < src/rosbot_ros/rosbot/rosbot_simulation.repos

# Optional: speed up build by removing unnecessary packages
# For hardware build only, see the tip below.
# For simulation build only, remove hardware package:
# rm -rf src/rosbot_ros/rosbot_bringup

export PIP_BREAK_SYSTEM_PACKAGES=1
sudo rosdep init
rosdep update --rosdistro $ROS_DISTRO
rosdep install -i --from-path src --rosdistro $ROS_DISTRO -y

colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

> [!TIP]
> For a hardware-only build (no Gazebo), import only `rosbot_hardware.repos` and limit `rosdep` and `colcon` to the packages the robot needs. `src` still contains `husarion_components_gazebo`, so `rosdep install --from-path src` would pull in Gazebo:
>
> ```bash
> rosdep install -i --from-paths $(colcon list --packages-up-to rosbot_bringup --paths-only) --rosdistro $ROS_DISTRO -y
> colcon build --symlink-install --packages-up-to rosbot_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release
> ```

#### Run the Robot

For ROSbot XL, you can specify a particular configuration using the launch `configuration` argument. If you are using the `manipulation` configuration, please refer to [MANIPULATOR.md](MANIPULATOR.md) for detailed instructions — including the **gamepad controls** for the OpenMANIPULATOR-X.

**Real robot:**

```bash
source install/setup.bash
ros2 launch rosbot_bringup <rosbot/rosbot_xl>.yaml
```

> [!NOTE]
> The ROSbot ROS Driver is strongly dependent on the firmware version. If you change driver version or ROS distro, ensure the firmware is compatible. Firmware can be updated with the `flash_firmware` script.
>
> ```bash
> source install/setup.bash
> ros2 run rosbot_utils flash_firmware --robot-model <rosbot/rosbot_xl>
> ```
>
> The MCU talks MAVLink to `rosbot_mavlink_bridge`. micro-ROS was supported up to firmware `v2.1.0-jazzy`; firmware `v2.2.0-jazzy` and this driver no longer ship it.

**Simulation:**

```bash
source install/setup.bash
ros2 launch rosbot_gazebo simulation.yaml robot_model:=<rosbot/rosbot_xl>
```

> [!TIP]
> You can spawn multiple robots in the simulation. To do that, run the launch file multiple times with different namespaces and initial positions (x, y, z). For example:
>
> ```bash
> source install/setup.bash
> ros2 launch rosbot_gazebo spawn_robot.yaml robot_model:=<rosbot/rosbot_xl> namespace:=robot1 x:=0 y:=0
> ```
>
> All topics/services/actions are namespaced under `/<namespace>/` on HW
> and sim — see [Namespace policy](ROS_API.md#namespace-policy).

### Launch Arguments

| Symbol | Meaning                      |
| ------ | ---------------------------- |
| 🤖     | Available for physical robot |
| 🖥️     | Available in simulation      |

| 🤖  | 🖥️  | Argument            | Description <br/> **_Type:_** `Default`                                                                                                                                                            |
| --- | --- | ------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| ✅  | ✅  | `arm_activate`    | Whether to activate the manipulator arm on startup. <br/> **_bool:_** `False` (`True` for simulation)                                                                          |
| ✅  | ❌  | `asset_server`    | Launch `husarion_asset_server`, serving this robot's `package://` meshes/URDF resources to the bridge's `get_asset` service. <br/> **_bool:_** `True`                                                                          |
| ✅  | ❌  | `battery_alert`   | ROSbot XL only. Play the low-battery alert on the on-board speaker. The speaker PCB is wired behind a USB sound card on every SBC, so without one there is no audio output at all and the node logs a single warning; `audio_device` in `rosbot_utils/config/rosbot_xl/config.yaml` overrides the auto-detected ALSA device. <br/> **_bool:_** `True` |
| ✅  | ✅  | `config_dir`    | Path to the common configuration directory. You can create such common configuration directory with `ros2 run rosbot_utils create_config_dir {directory}`. <br/> **_string:_** `""`                                                                          |
| ✅  | ✅  | `configuration` | Specify configuration packages. ROSbot XL has the full set; ROSbot 2/3 only `basic`/`pro`/`custom` (`basic` = OAK-D Lite + RPLIDAR C1 for ROSbot 3, `pro` = OAK-D Pro + RPLIDAR S2 for ROSbot 3 PRO). Packages: `basic`, `pro`, `telepresence`, `autonomy`, `manipulation`, `manipulation_pro`, `custom`. <br/> **_string:_** `basic`                                                                          |
| ✅  | ✅  | `controller_manager_timeout` | Seconds the spawner waits for `controller_manager` to load + activate the controllers (raised from 20 for slower SBCs such as the Raspberry Pi 5 on ROSbot 3). <br/> **_int:_** `60`                                                                          |
| ✅  | ✅  | `joy_vel`       | The topic name to which velocity commands will be published. Defaults to the highest-priority arbitration input, so the gamepad overrides autonomy. <br/> **_string:_** `manual/cmd_vel` |
| ✅  | ❌  | `led_animation`   | ROSbot XL only. Animation published at startup. `none` publishes nothing, so the firmware animation shows (idle, or orange MOVING while the wheels move with firmware newer than v2.5.0). Switch live with `ros2 param set /<ns>/animation_publisher current_animation <name>` — the `<name>.png` and `<name>.yaml` are re-read from disk on every switch, so an animation added after startup needs no restart. While the strip follows `twist_mux_controller/source` (the default) this is replaced by the state animation as soon as the source is known, see [LED animations](ROS_API.md#led-animations). `ready` and `navigation` still work as aliases of `standby` and `autonomous_action`. <br/> **_string:_** `standby` (choices: `standby`, `manual_action`, `autonomous_action`, `rainbow`, `turn_off`, `none`) |
| ✅  | ❌  | `led_strip`       | ROSbot XL only. Enable or disable the LED strip. Publishing can also be gated at runtime with the `led_strip/enable` service. <br/> **_bool:_** `True` |
| ✅  | ✅  | `mecanum`           | Whether to use mecanum drive controller, otherwise use diff drive. <br/> **_bool:_** `True` for `rosbot_xl`, `False` otherwise                                                                                       |
| ✅  | ✅  | `namespace`         | Add namespace to all launched nodes. <br/> **_string:_** `env(ROBOT_NAMESPACE)`                                                                                                                       |
| ✅  | ✅  | `robot_model`       | Specify robot model. <br/> **_string:_** `env(ROBOT_MODEL)` (choices: `rosbot`, `rosbot_xl`)                                                                                                                       |
| ✅  | ❌  | `hardware_bridge`   | Whether to launch the SBC↔MCU MAVLink bridge (`rosbot_mavlink_bridge`). Set to `False` to skip it entirely (e.g. when running the bridge in a separate container). <br/> **_bool:_** `True`                                                                                                                       |
| ✅  | ❌  | `manipulator_serial_port`  | Port to connect to the manipulator. <br/> **_string:_** `/dev/manipulator`                                                                                                                                  |
| ✅  | ❌  | `serial_baudrate`   | ROSbot only. Baud rate for serial communication. <br/> **_string:_** `921600`                                                                                                                                  |
| ✅  | ❌  | `serial_port`       | ROSbot only. Serial port the MAVLink bridge opens to the MCU. <br/> **_string:_** `/dev/ttySERIAL`                                                                                                           |
| ✅  | ✅  | `servo_enabled`   | **ROSbot XL manipulation only.** Whether to start `servo_node` + `joy2servo` (joystick teleop backend for the arm). `servo_node` is not a lifecycle node — its collision-checking loop runs continuously once started (~91% of one CPU core, measured on a Jetson Orin Nano) and cannot be paused. Defaults to `arm_activate`, but can be set independently to keep the arm active while skipping the joystick backend. <br/> **_bool:_** `arm_activate` |
| ✅  | ✅  | `tf_namespace_bridge` | Bridge robot's namespaced TF to the global /tf and /tf_static. Only active when `namespace` is set. <br/> **_bool:_** `True`                                                              |
| ❌  | ✅  | `gz_gui`            | Run simulation with specific GUI layout. <br/> **_string:_** [`teleop.config`](https://github.com/husarion/husarion_gz_worlds/blob/main/config/teleop.config)                                      |
| ❌  | ✅  | `gz_headless_mode`  | Run the simulation in headless mode. Useful when a GUI is not needed or to reduce the number of calculations. <br/> **_bool:_** `False`                                                            |
| ❌  | ✅  | `gz_log_level`      | Adjust the level of console output. <br/> **_int:_** `1` (choices: `0`, `1`, `2`, `3`, `4`)                                                                                                        |
| ❌  | ✅  | `gz_world`          | Absolute path to SDF world file. <br/> **_string:_** [`husarion_world.sdf`](https://github.com/husarion/husarion_gz_worlds/blob/main/worlds/husarion_world.sdf)                                    |
| ❌  | ✅  | `rviz`          | Run RViz simultaneously. <br/> **_bool:_** `True`                                    |
| ❌  | ✅  | `x`                 | Initial robot position in the global 'x' axis. <br/> **_float:_** `0.0`                                                                                                                            |
| ❌  | ✅  | `y`                 | Initial robot position in the global 'y' axis. <br/> **_float:_** `0.0`                                                                                                                            |
| ❌  | ✅  | `z`                 | Initial robot position in the global 'z' axis. <br/> **_float:_** `0.0`                                                                                                                            |
| ❌  | ✅  | `roll`              | Initial robot 'roll' orientation. <br/> **_float:_** `0.0`                                                                                                                                         |
| ❌  | ✅  | `pitch`             | Initial robot 'pitch' orientation. <br/> **_float:_** `0.0`                                                                                                                                        |
| ❌  | ✅  | `yaw`               | Initial robot 'yaw' orientation. <br/> **_float:_** `0.0`                                                                                                                                          |

> [!TIP]
> To read the arguments for individual launch files, add the `-s` flag to the `ros2 launch` command (e.g. `ros2 launch <pkg> <launch> ​​-s`)

## 🕹️ Demo

Explore demos showcasing the capabilities of ROSbots:

| 📎 Link                                                                | 📖 Description                                                                                   |
| ---------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------ |
| [rosbot-telepresence](https://github.com/husarion/rosbot-telepresence) | Stream live video from Orbbec Astra to a PC and control the robot using `teleop-twist-keyboard`  |
| [rosbot-autonomy](https://github.com/husarion/rosbot-autonomy)         | Enables simultaneous mapping and navigation, allowing the robot to move in unknown environments. |
