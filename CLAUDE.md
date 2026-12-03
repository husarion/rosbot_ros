# CLAUDE.md — `rosbot_ros` working guide

How to work here. Architecture and inter-package contracts → [ARCHITECTURE.md](ARCHITECTURE.md).

> **Top rule:** draft a short spec + flag sensitive spots **before** coding non-trivial changes.

---

## 1. Context

- ROS 2 **jazzy** (Ubuntu 24.04) packages for Husarion **ROSbot 2/3** and **ROSbot XL** (optional OpenMANIPULATOR-X arm).
- Workspace: `~/Husarion/Workspaces/rosbot_ws/`, repo as `src/rosbot_ros`.
- Main / PR target branch: **`jazzy`** (not `main`).
- Targets: real robot (MAVLink via `rosbot_mavlink_bridge`) **or** Gazebo Harmonic sim — shared URDF + ros2_control.
- Packages: `rosbot` (meta), `rosbot_bringup`, `rosbot_controller`, `rosbot_description`, `rosbot_gazebo`, `rosbot_hardware_interfaces`, `rosbot_joy`, `rosbot_localization`, `rosbot_moveit`, `rosbot_utils`.

---

## 2. Spec before code (mandatory)

For new launches, public args, hardware interfaces, controllers, nodes, URDF/firmware changes — first state:

1. **Goal** (one sentence).
2. **Impact** (packages, public args, firmware/snap compat).
3. **Sensitive spots** — `rosbot_hardware_interfaces` (ABI ↔ firmware), `controllers.yaml` "Based on real measurements" lines, URDF/xacro (MoveIt SRDF regen), public topics in [ROS_API.md](ROS_API.md).
4. **Test plan** (pre-commit, `colcon test`, manual sim/HW run).

15 min alignment beats a re-do after PR review.

---

## 3. Workflow

### 3.1 First-time setup

```bash
cd ~/Husarion/Workspaces/rosbot_ws
vcs import src < src/rosbot_ros/rosbot/rosbot_hardware.repos
vcs import src < src/rosbot_ros/rosbot/rosbot_simulation.repos
export PIP_BREAK_SYSTEM_PACKAGES=1
sudo rosdep init   # only if not previously initialized
rosdep update --rosdistro $ROS_DISTRO
rosdep install -i --from-path src --rosdistro $ROS_DISTRO -y
# hardware only (no Gazebo): --from-paths $(colcon list --packages-up-to rosbot_bringup --paths-only)
pip install pre-commit && (cd src/rosbot_ros && pre-commit install)
```

### 3.2 Daily loop (at workspace root)

```bash
source /opt/ros/jazzy/setup.bash
[ -f install/setup.bash ] && source install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select <pkg>
# or --packages-up-to <pkg> after URDF/dep changes
colcon test --packages-select <pkg> && colcon test-result --verbose
source install/setup.bash
```

**Symlink-install** symlinks `launch/`, `config/`, `urdf/`, Python `scripts/` — edit in `src/` works without rebuild. C++ changes still need rebuild.

### 3.3 Pre-commit + commit

`pre-commit run -a` runs all hooks (also fires on `git commit`). Hooks: `black` (LL=99), `isort` (black profile), `flake8` (ignore E501,W503), `clang-format`, `cmake-format`, `codespell`, `doc8` (LL=100), `markdownlint-fix`, `prettier-package-xml`, `sort-package-xml`, `ament_copyright`, `yamlfmt`. **Don't add new formatters without agreement.**

### 3.4 Commits + PRs

- **No direct commits to `jazzy`.** Feature branch + PR.
- PR template has a `## Changelog description` section — fill it.
- Backports via `backport.yaml` after labeling.

### 3.5 Run after build

```bash
ros2 launch rosbot_bringup rosbot.yaml             # ROSbot 2/3
ros2 launch rosbot_bringup rosbot_xl.yaml          # ROSbot XL
ros2 launch rosbot_gazebo simulation.yaml robot_model:=rosbot_xl
# args: README.md "Launch Arguments" or `ros2 launch <pkg> <file> -s`
```

---

## 4. CI / Docker / Devcontainer

- **Devcontainer:** `.devcontainer/compose.yaml` mounts repo at `/home/husarion/ros2_ws/src/rosbot_ros`. `runtime: nvidia` (needs NVIDIA Container Toolkit).
- **Production images:** `docker/Dockerfile.{hardware,simulation}`, built by `build-docker.yaml` on push to `jazzy`. HW drops `rosbot_gazebo`, sim drops `rosbot_bringup`.
- **CI:** `ci.yaml` orchestrates `pre-commit` → `tests.yaml` (`colcon test` over `packages-select-regex: rosbot*`) → (on `jazzy`) `build-docker.yaml`. `rosbot_bringup` tests run with fake HW topics (`hardware_bridge:=False`); `rosbot_gazebo` keeps only offline launch/schema tests (real-Gazebo tests removed).
- **VS Code tasks:** inherited from `panther` repo, `build.sh` uses `--packages-up-to panther` — prefer manual `colcon build` from §3.2.

---

## 5. Conventions

- **License header** (Apache 2.0) in every new source file (`ament_copyright` enforced). Maintainer: `support@husarion.com`.
- **Python:** `black` LL=99, type hints encouraged. Scripts → `<pkg>/scripts/`, installed via `install(PROGRAMS …)` to `lib/${PROJECT_NAME}`. Modules → `ament_python_install_package`.
- **C++:** `clang-format` (default ROS), `-Wall -Wextra -Wpedantic` (+`-Wshadow -Wold-style-cast` in `rosbot_joy`). C++17 min. HW plugins via `pluginlib` in `rosbot_hardware_interfaces.xml`.
- **Launch:** prefer YAML frontend. Use Python only when logic is required (example: [mavlink.launch.py](rosbot_bringup/launch/mavlink.launch.py)). Keep arg shape — tests, snaps, sibling packages anchor to `namespace`, `robot_model`, `config_dir`, `mecanum`, `use_sim`.
- **Configs:** every package accepts `config_dir`. Default = `share/<pkg>/config/`; with `config_dir` set, reads `<config_dir>/<pkg>/config/…` (snap relies on this — **don't break it**). Generate external dir: `ros2 run rosbot_utils create_config_dir <dst>`.
- **Naming:** packages `rosbot_*`; launch verbs/functions (`controller.yaml`, `simulation.yaml`, `mavlink.launch.py`); public topics — see [ROS_API.md](ROS_API.md). **Renaming a public topic = breaking change.**
- `/tmp/rosbot_*_<namespace>.{yaml,urdf}` are runtime-resolved configs — don't commit.

---

## 6. Hard rules (firm NO's)

1. **Don't change `FIRMWARE_VERSION`** in [rosbot_utils/firmware_version.py](rosbot_utils/rosbot_utils/firmware_version.py) without swapping `rosbot_utils/firmware/rosbot[_xl]-${FIRMWARE_VERSION}.bin` in lockstep. Driver ↔ firmware are tightly coupled; `configure_robot` rejects mismatched strings.
2. **Don't commit `build/`, `install/`, `log/`, `*.pyc`** — gitignored. Same for vcstool submodules.
3. **Don't disable pre-commit hooks** without approval — CI enforces.
4. **Don't change `controllers.yaml` "Based on real measurements" lines** without fresh measurements.
5. **Don't enter `manipulation`/`manipulation_pro` without reading [MANIPULATOR.md](MANIPULATOR.md)** — HW pitfalls (power loss → arm falls).
6. **Don't ship new topics/launch args without updating [ROS_API.md](ROS_API.md) + table in [README.md](README.md).**
7. **Don't touch `tf_namespace_bridge`** outside designated cases — it's the only bridge from namespaced TF to global `/tf` (nav2 / multirobot).

---

## 7. Adding new functionality

> **Automation:** the checklist is wired into `/feature`. Lighter: `/quick-fix` (≤3 files, no API change), `/spec` (draft only), `/review` (optimizer+security+tester on current branch). See [.claude/README.md](.claude/README.md).

Knowledge-base updates required for any public change:

- [ ] [ARCHITECTURE.md](ARCHITECTURE.md) — new inter-package contract / node / topic / plugin.
- [ ] [ROS_API.md](ROS_API.md) — public topic / node / launch.
- [ ] [README.md](README.md) — launch arg added/changed.
- [ ] [MANIPULATOR.md](MANIPULATOR.md) — arm-related.
- [ ] Tests (`test_xacro.py`, `test_bringup.py`, `test_launch_offline.py`).
- [ ] `pre-commit run -a`, `colcon build`, `colcon test`.
- [ ] [§9](#9-decision-history) — one bullet, one sentence, PR link.

---

## 8. Sensitive spots

- **MCU link:** MAVLink only (`rosbot_mavlink_bridge`, shipped in `rosbot-firmware`). ROSbot 2/3 → serial (`/dev/ttySERIAL`, 921600). ROSbot XL → Ethernet. `configure_robot` checks firmware version + sets namespace over serial before the bridge starts. micro-ROS was removed together with firmware `v2.2.0-jazzy` — don't reintroduce a `backend` arg.
- **Namespace:** `ROBOT_NAMESPACE` env → `--ros-args`. Inside robot TF is namespaced (`/<ns>/tf`); `tf_namespace_bridge` re-publishes to global `/tf`.
- **XL `configuration` arg:** `basic|telepresence|autonomy|manipulation|manipulation_pro|custom`. Drives component list in `rosbot_description/config/rosbot_xl/<configuration>.yaml` + whether manipulator launches.
- **XL `controllers.yaml` placeholder:** `<manipulator_state>` is sed-replaced with `active`/`inactive` before `controller_manager` starts. See [controller.yaml](rosbot_controller/launch/controller.yaml).
- **Sim vs HW ros2_control:** same URDF, different `<plugin>` — `rosbot_hardware_interfaces/RosbotSystem` (HW) vs `gz_ros2_control/GazeboSimSystem` (sim). See [ros2_control.urdf.xacro](rosbot_description/urdf/common/ros2_control.urdf.xacro).
- **EKF** fuses `odometry/wheels` + `imu/data` → `odometry/filtered`. `enable_odom_tf: false` on drives — EKF publishes `odom→base_link` TF.
- **Laser filter** crops points inside robot body. Per-model: [rosbot_utils/config/{rosbot,rosbot_xl}/config.yaml](rosbot_utils/config/).
- **`rosbot_bringup`/`rosbot_gazebo` CI tests run offline** (fake HW topics / launch-schema only) — still do a real sim/HW run after non-trivial launch changes.
- **`flash_firmware` protection unprotect:** `McuManager{UART,FTDI}.flash_firmware` fixes `error: got nack from device on command 0x44`, which is the bootloader (AN3155) refusing the erase command because RDP (read-protection) is active. The two obvious levers, `stm32flash -u` (Write Unprotect, clears WRP) and `-k` (Readout Unprotect, clears RDP), existed since the very first commit as commented-out dead code — reactivating "both, always, before every flash" was the first fix tried here, but **AN3155 (read directly, section 3.10 vs 3.12) says `-u` has no erase side effect while `-k` "erases all the flash memory sectors" unconditionally, regardless of whether RDP was ever set** — so running `-k` on every flash would mass-erase a chip that was never protected, on every single flash, for no reason. Fixed design: `-u` runs unconditionally before every flash (cheap, no-op-safe per the doc); `-k` only runs *reactively*, triggered by catching the specific `0x44`/"Failed to erase" signature from the `-w` attempt, then retried once (`_disable_write_protection` / `_flash_with_read_protection_recovery` in both managers). `stm32flash` treats `-k`/`-u`/`-w` as mutually exclusive actions (confirmed in its own `main.c` — can't combine flags in one invocation) and each protection op makes the MCU self-reset with no reconnect logic on `stm32flash`'s side — the MCU only comes back up in the bootloader if BOOT0 is still physically driven high at that reset edge. UART/GPIO (`mcu_manager_uart.py`) holds `boot0_pin` via `gpiod` for the whole session, so nothing extra is needed. FTDI/USB (`mcu_manager_ftdi.py`) closes the FTDI handle right after asserting BOOT0 in `enter_bootloader_mode()`, so CBUS0's level once the handle is closed isn't something the code controls — both `_disable_write_protection` and the `-k` recovery path re-run the full `enter_bootloader_mode()` (with its `usbreset`) after their op instead of trusting BOOT0 stayed high. FTDI's `flash_firmware` additionally retries the whole entry+flash attempt up to 3x if it hits `Failed to init device, timeout` specifically (not other errors) — a separate, pre-existing USB-reenumeration race after `usbreset` (reproduced identically on unpatched code, unrelated to the protection fix) that resolved on a bare re-run every time it was hit in testing; UART/GPIO has no `usbreset` step and no evidence of this race, so it wasn't given the same retry. **HW-verified 2026-08-25 on a real ROSbot 2/3 via `--usb`/FTDI** (STM32F407, device ID `0x0413`): deliberately enabling read-protection (`stm32flash -j`) then a raw `-w` with no unprotect reproduced `Got NACK from device on command 0x44` exactly; the patched script then auto-recovered (`-u` itself got NACK'd on `0x73` while RDP was active — caught, warned, continued — then `-w`'s `0x44` NACK triggered the reactive `-k` + retry, which succeeded). Confirmed the normal/unprotected path no longer runs `-k` at all (3 consecutive clean runs, ~58s each, only `Write-Protection` + `Flashing`) — the mass-erase regression is gone. The `Failed to init device` connect-retry itself never fired live in this session (too rare to force on demand) but was verified by unit-testing `flash_firmware` with the real dependencies monkeypatched: confirmed it retries exactly once and succeeds on that exact error text, and does NOT retry on an unrelated exception (so a genuine hardware fault still fails fast instead of wasting ~3x the time). UART/GPIO path (default for `rosbot`, no `--usb`) not HW-tested — only the FTDI/USB path was exercised. **On the timeout itself:** `stm32flash`'s own init-handshake timeout is hardcoded (`strings /usr/bin/stm32flash` shows it already does an internal resend+retry -- "Failed to resend init to device" / "Failed to init device, timeout." / "...after retry." -- before giving up) and isn't exposed via any CLI flag, so tuning it would mean patching+vendoring a custom-built `stm32flash`, disproportionate for this. What we do control is our own settle delay between "USB re-enumerated" and "first byte sent to the bootloader," which is where this race actually lives (tty node can appear before the MCU's ROM bootloader is ready for a clean auto-baud sync byte) -- bumped in `mcu_manager_ftdi.py` only (no `usbreset` on the UART/GPIO path, no evidence of the race there): post-`usbreset` settle `0.3s→0.6s` + a new `0.3s` after `_wait_for_port` succeeds in `enter_bootloader_mode()`, and the pre-invoke pause in `flashing_operation()` `0.5s→1.0s`. Re-verified on HW after the bump: 2 more clean runs, ~60-61s total (was ~58s) -- negligible added latency, no regression. This is a prevention/noise-reduction measure on top of the connect-retry, not a proven fix -- the race is too rare to force on demand, so its actual hit-rate reduction wasn't measured, only that it doesn't cost anything.

---

## 9. Decision history

Format: `date — one-line summary (link)`. Detail lives in code + [.claude/specs/](.claude/specs/) + [.claude/plans/](.claude/plans/).

- *2026-04-30 — initial CLAUDE.md / ARCHITECTURE.md.*
- *2025-04-21 — `led_strip` arg in [rosbot_xl.yaml](rosbot_bringup/launch/rosbot_xl.yaml) (commit `bbd741b`).*
- *2025-04-XX — firmware → `v1.1.0-jazzy`, improved PID (commits `b87b1a4`, `e5509b2`).*
- *2026-05-04 — `frame_filters` parameter exposed for `tf_namespace_bridge` via per-package config (default `['*']` = pass-through).*
- *2026-05-15 — MoveIt topic namespacing for `joy2servo`/`servo_node` fixed via `MoveGroupInterface::Options` 3-arg ctor + relative `monitored_planning_scene_topic`. `/parameter_events` global by design.*
- *2026-05-15 — `rosbot_moveit` refactor: `joy2servo` moved from `rosbot_joy`; ~1000 LOC of dead code removed; `dock`/`home` deduplicated via `arm_pose_mover` shared lib; `ompl_planning.yaml` 192→41 lines; `servo.launch.py` typo + symmetry fix; `test_moveit_config.py` regression guards.*
- *2026-05-15 — manipulation HW noise classified — most accepted upstream (`planner_id` empty, `OccupancyMapMonitor`, `controller_manager` deprecated `-r`, RT scheduling, dynamixel matrix, `RosbotSystem` startup race). `validate_workspace_bounds` fixed via `MoveGroupInterface::setWorkspace(±0.5m)` in [arm_pose_mover.cpp](rosbot_moveit/src/arm_pose_mover.cpp) + [joy2servo.cpp](rosbot_moveit/src/joy2servo.cpp).*
- *2026-05-15 — Cartesian arm rerouted around `moveit_servo` POSE path; `joy2servo` runs IK locally (KDL + `position_only_ik`) and publishes JointJog (skips singularity guard). See [joy2servo.cpp](rosbot_moveit/src/joy2servo.cpp).*
- *2026-05-15 — sim-warning cleanup for `simulation.yaml configuration:=manipulation`: `manipulator_controller` `interpolate_from_desired_state` (replaces deprecated `open_loop_control`), `default_workspace_bounds: 1.0`, `default_planner_config: RRTConnectkConfigDefault`, [home.launch.py](rosbot_moveit/launch/home.launch.py) wrapper for kinematics injection. Sim residue (OccupancyMapMonitor always-on, `ParallelGripperCommand` unsupported in MoveIt simple manager) — accepted.*
- *2026-05-18 — `FIRMWARE_VERSION` deduplicated → single source in `rosbot_utils.firmware_version`.*
- *2026-05-19 — HW `gripper_right_joint`-missing-from-`/joint_states` fix attempted via xacro override → **reverted**: `dynamixel_hardware_interface` counts mimic joints against `number_of_joints=5`, separate `<ros2_control>` block also rejected. Cosmetic only; needs upstream Robotis + ros2_control changes.*
- *2026-05-19 — [dock.launch.py](rosbot_moveit/launch/dock.launch.py) added mirroring [home.launch.py](rosbot_moveit/launch/home.launch.py) — `MoveItConfigsBuilder` injects `semantic`/`kinematics`/`joint_limits` so `MGI` stops logging `No kinematics plugins defined`. `dock` exposes `namespace:=` arg (`home` doesn't — already auto-included from `manipulator.yaml`).*
- *2026-05-19 — duplicated `move()` calls in `joy2servo` `MoveToDockPose`/`MoveToHomePose` dropped → **reverted (band-aid restored)** on 2026-05-19→20: `MGI` from-Dock to-Home staleness reproduces; root cause likely in server-side PSM. See FOLLOWUP_PLAN.md C4.*
- *2026-05-19 — [rviz.launch.py](rosbot_moveit/launch/rviz.launch.py) namespace-aware: `namespace:=` arg + `/tf|/tf_static|/diagnostics` remaps + sed-resolved `moveit.rviz` to `/tmp/rosbot_moveit_<ns>.rviz` (panel reads ns from rviz config, not node `__ns:=`). HW-verified.*
- *2026-05-19 — `gripper_controller` switched to `JointTrajectoryController` (was `GripperActionController`); `joy2servo::ControlGripper` publishes single-point trajectories directly at 20 Hz (no MGI in hot path). **Breaking:** `gripper_cmd` action gone, use `follow_joint_trajectory`. `gripper_left_joint` limits → physical m/s, `max_velocity: 0.08`. Test `test_gripper_uses_follow_joint_trajectory` guards moveit_controllers.*
- *2026-05-20 — Cartesian self-collision regression fix in `joy2servo`: new `cartesian_max_joint_velocity` (rad/s, default 1.0) — scales whole velocity vector when any joint exceeds. `collision_check_rate: 10→30 Hz`, `self_collision_proximity_threshold` upstream default 0.02 m. [servo.launch.py](rosbot_moveit/launch/servo.launch.py) drops `joy2servo` default log_level to WARN, whitelists `joy2servo:=info` to silence `kdl_kinematics_plugin` "Using position only ik" spam. Per-logger filter for `moveit.kinematics.kdl_kinematics_plugin` doesn't work in jazzy (auto-named plugin nodes).*
- *2026-05-21 — namespace audit ([.claude/plans/namespace-audit.md](.claude/plans/namespace-audit.md)): sim CM services namespaced via 14 URDF `<remapping>` entries in [gazebo.urdf.xacro](rosbot_description/urdf/common/gazebo.urdf.xacro) (push_ros_namespace can't reach `gz_ros2_control`-hosted CM). `push_ros_namespace` IS active inside `OnProcessExit` callbacks, so a node spawned there (the MCU bridge in `mavlink.launch.py`) must not pass `namespace=` — it double-stacks to `/<ns>/<ns>`. EKF services land at `/<ns>/{set_pose,enable,toggle}` (relative, not `ekf_node/`-prefixed). Regression guards: [test_namespace_isolation.py](rosbot_bringup/test/test_namespace_isolation.py), [test_xacro::test_gazebo_urdf_namespace_remappings](rosbot_description/test/test_xacro.py). HW + sim retest: zero leaks (only `/tf`, `/tf_static`, `/parameter_events`, `/rosout` on root, plus sim-only `/gz_bridge/*` + `/launch_ros_*`). Snapshots in [.claude/scratch/](.claude/scratch/). **Caveat:** xacro comments going to gz_sim must have NO `:` (gz's URDF→SDF uses yaml.safe_load).*
- *2026-05-21 — log-noise audit Phase A/B/C ([spec](.claude/specs/log-noise-reduction.md), [classification](.claude/scratch/logs/classification.md), [proposals](.claude/scratch/logs/proposals.md)): 4 baseline captures, 86 unique groups, 21 proposals tiered. **Surprises:** (1) Dynamixel SDK raw `cout` ≈105 lines hw-manipulation, NOT silencable via `--log-level` (only `output='log'`, high UX cost — see [[feedback-log-level-misses-cout]]). (2) `led_strip_{ready,rainbow}` KeyboardInterrupt traceback (18 lines on Ctrl+C) fixed via `try/except + try_shutdown`. (3) `process has died exit code -2` is launch-core ERROR on benign Ctrl+C — needs launch hook. (4) `gz_ros_control` plugin INFO lives inside gazebo process — `--log-level` may not propagate. **60% target revised → ~26% hw-m / ~21% sim-m** with wariant A alone.*
- *2026-05-21 — log noise Phase D partial: pretty-header `log:` actions in [rosbot.yaml](rosbot_bringup/launch/rosbot.yaml)+[rosbot_xl.yaml](rosbot_bringup/launch/rosbot_xl.yaml) (jazzy YAML frontend action is `log` not `log_info`, attribute is `message` not `msg`). `tf_namespace_bridge` `signal_handler` INFO fixed **at source** (sibling repo `f6f32bc`): `SignalHandlerOptions::None` + `std::signal` quiet handler → exit code 0 (was -2), launch core no longer prints red `process has died`. `led_strip_{ready,rainbow}` Python `KeyboardInterrupt` traceback wrapped (try/except + `try_shutdown`).*
- *2026-05-22 — added [justfile](justfile) with `just <recipe>` helpers (build, test, hw, sim, precommit) — handles workspace auto-detect for both main checkout and `.claude/worktrees/<name>/` worktrees, with idempotent `vcs import` of sibling repos. Firmware quirk worth remembering: ROSbot 2/3 firmware leaves `sensor_msgs/BatteryState.power_supply_status` at `UNKNOWN` regardless of charger state; only ROSbot XL fills it in (`CHARGING` / `FULL` / `DISCHARGING`). Any future code touching `power_supply_status` must either restrict to `rosbot_xl` or include `UNKNOWN` in the allowlist.*
- *2026-05-29 — pinned `RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{time}] [{name}]: {message}"` via `set_env` in [rosbot.yaml](rosbot_bringup/launch/rosbot.yaml), [rosbot_xl.yaml](rosbot_bringup/launch/rosbot_xl.yaml), [simulation.yaml](rosbot_gazebo/launch/simulation.yaml) (next to existing `RCUTILS_COLORIZED_OUTPUT`). Value equals the ROS default — purpose is to override any shell-exported format so logs render consistently. **Dead end confirmed:** `RCUTILS_LOGGING_SEVERITY_THRESHOLD` does NOT exist in rcutils on any distro (incl. Rolling); no env var sets the default log *level* — only `--ros-args --log-level`. So no `log_level` arg was added.*
- *2026-07-23 — `husarion_asset_server` folded into `rosbot_bringup`'s own launch (`node:` under `push_ros_namespace` in [rosbot.yaml](rosbot_bringup/launch/rosbot.yaml)/[rosbot_xl.yaml](rosbot_bringup/launch/rosbot_xl.yaml), new `asset_server` arg, default `True`) instead of running as a separate snap daemon — gets the correct namespace at startup, no more restart-to-re-announce hack. Vendored as a new [husarion_asset_server](husarion_asset_server/) package that fetches + sha256-verifies the upstream prebuilt release binary (not built via `colcon-ros-cargo`/`cargo-ament-build` — avoids a Rust/clang toolchain in dev/CI/the `rosbot-snap` build). `husarion_asset_msgs` added to `rosbot_hardware.repos`. CI test_bringup passes `asset_server:=False` to stay offline.*
- *2026-06-22 — `led_strip/enable` `std_srvs/SetBool` service added to both `led_strip_{ready,rainbow}` nodes — `data:=false` cancels the 40ms timer (no image compute, no publish), `data:=true` resets it (resumes from current phase/position). Documented in [ROS_API.md](ROS_API.md) "Available Services"; regression guard `test_led_strip_enable_service` in [test_led_strip.py](rosbot_utils/test/test_led_strip.py).*
- *2026-08-11 — `led_strip/enable` `SetBool` restored on `animation_publisher`. The service was documented in [ROS_API.md](ROS_API.md) but had been lost when `led_strip_{ready,rainbow}` were retired in favour of the PNG-driven node, so the docs described an API nothing served. Publishing is now gated by `enabled_ && active_ != none` in a single `RestartTimer()`, which both the service and the `current_animation` callback go through — so switching animation while disabled stores the selection without resuming, and `enable=true` brings back whatever was picked. `std_srvs` was already a `package.xml` depend (leftover from the retired nodes), only the `ament_target_dependencies` line needed it. Guard: `test_led_strip_enable_service`.*
- *2026-08-11 — animations are now selectable at runtime from `config_dir`, not just from the startup scan. `current_animation` re-reads `<name>.png` + `<name>.yaml` from disk on every set (`TryLoadFromDisk`, user dir first) and only falls back to the cached copy, so dropping a PNG into `<config_dir>/rosbot_utils/animations` and selecting it needs no driver restart; the rejection message now names the directories that were searched. [rosbot_xl.yaml](rosbot_bringup/launch/rosbot_xl.yaml) gained an `animations_dir` let deriving that path from `config_dir` — the snap needs no change, `create_config_dir` already copied `rosbot_utils/animations` and `daemon_start.sh` already passes `config_dir:=`. **Gotcha found while testing:** `create_config_dir` used bare `shutil.copytree`, which aborts on a dangling symlink — routine in a `--symlink-install` tree whenever a source file is deleted without a rebuild, and it left a half-populated `config_dir`. Now `ignore_dangling_symlinks=True` + per-folder `shutil.Error` handling. Guard: `test_animation_loaded_from_user_dir_at_runtime`.*
- *2026-08-11 — `animation_publisher` follows `twist_mux_controller/source`, so the strip shows who is driving: `autonomous` → `navigation_animation` (default `navigation`), `manual`/`unknown`/`not_published` → `ready_animation` (default `ready`). The subscription must be **`transient_local` + `reliable`** to match the controller's latched publisher — it republishes only on handover, so a volatile subscriber would show nothing until the next change. The switch goes through `set_parameter("current_animation", …)` rather than `Activate()` directly, so `ros2 param get` keeps reporting what is actually on the strip and the disk re-read path (hence `config_dir` animations) is reused; `Node::set_parameter` returns a rejection in `SetParametersResult` instead of throwing, verified against `rclcpp/node.hpp`. All three parameters are read live in the callback, so `follow_cmd_vel_source:=False` hands the strip back at runtime with no subscription juggling. Follow mode owns `current_animation` while enabled — including over a hand-set `none`; use `led_strip/enable` to silence instead. Guard: `test_animation_follows_cmd_vel_source`. The three parameters plus `led_count` live in [rosbot_utils/config/rosbot_xl/config.yaml](rosbot_utils/config/rosbot_xl/config.yaml) next to `battery_alert`, loaded via an `animation_publisher_config` let that mirrors [battery_alert.yaml](rosbot_utils/launch/battery_alert.yaml)'s `config_dir`-or-share resolution. The `from:` entry is listed **before** the `name:`/`value:` params in the node block — later entries win in the launch frontend, so `led_animation` and the `config_dir`-derived `user_animations_dir` stay authoritative over the file.*
- *2026-05-25 — bumped firmware to `v2.0.0-jazzy`. Bundled `rosbot[_xl]_mavlink-v0.1.1.bin` and `rosbot[_xl]-v1.1.0-jazzy.bin` dropped; `--variant` flag and `--expected-firmware` arg removed (single binary, `FIRMWARE_VERSION` is the only source of truth).*
- *2026-08-10 — `twist_mux_controller` (chainable, from the already-pinned `husarion_controllers`) added to both models' `controllers.yaml` + spawner, mirroring `husarion_ugv_ros`. Priority inputs `manual/cmd_vel` (100) > `autonomous/cmd_vel` (10) > `cmd_vel` (1), 0.2 s fallthrough; `rosbot_joy`'s `joy_vel` default moved to `manual/cmd_vel` so the pad overrides nav2. **Gotcha:** base controllers disagree on reference-interface naming — `diff_drive_controller` exports `<name>/linear|angular/velocity` while `mecanum_drive_controller` / `omni_wheel_drive_controller` / `husarion_mecanum_drive_controller` keep the axis (`<name>/linear/{x,y}/velocity`, `<name>/angular/z/velocity`). Rather than encode that per robot, `twist_mux_controller` gained a `drive_controller` param (husarion_controllers `6181d6d`, **pin bumped in `rosbot_hardware.repos` — the two must land together**) that derives the names from the controller name + `holonomic`; empty keeps the legacy explicit `command_interface_*` path. `controllers.yaml` therefore only substitutes `<drive_controller>` + `<mecanum>`, both from the `mecanum` arg via a shared `drive_controller` let that also feeds the spawner. `holonomic` takes the raw `mecanum` arg — the ROS yaml parser accepts capitalised `True`/`False` as bool, verified via `rclpy.parameter.parameter_dict_from_yaml_file`. **Jazzy-only:** Humble's `diff_drive_controller` is not chainable, so the humble branch keeps the direct `cmd_vel` path. Sim-verified on both drive types (chained interfaces + manual-overrides-autonomous + fallthrough on release); `cmd_vel` stays functional at priority 1. Follow-up outside this repo: `rosbot-snap`'s `teleop_launcher.sh` still publishes to `cmd_vel`, so keyboard teleop now loses to nav2 — point it at `manual/cmd_vel`.*
- *2026-08-12 — Attempted composing `tf_namespace_bridge` + `robot_state_publisher` into one `rclcpp_components` `node_container` in `rosbot_description` (skip a serialize/DDS hop on the highest-frequency `/tf` publisher + its direct subscriber) — **reverted, do not retry without reading this first.** `LoadComposableNodes`/`ComposableNodeContainer` lazily creates a process-wide singleton `ROSAdapter` (`launch_ros/ros_adapters.py`, `get_ros_node()`) the first time anything needs a service client, and registers an `OnShutdown` handler that calls `ros_adapter.shutdown()`. `rosbot_controller/controller.yaml`'s `ros2_control_node` has `on_exit: shutdown` (deliberate fail-fast — see below on why that stays) — every exit of that node, including a completely normal shutdown, fires an *extra* `Shutdown` action that races the planned one. Two `Shutdown`s in flight → `OnShutdown` fires twice → the second `ros_adapter.shutdown()` raises `RuntimeError: Cannot shutdown a ROS adapter that is not running` → `[ERROR] [launch]: Caught exception in launch` → the SIGINT→SIGTERM escalation for the *remaining* processes gets interrupted, so unrelated ones (`husarion_asset_server`, the controller `spawner`) die via raw signal instead of a clean exit. 100% reproducible (8/8 `test_bringup` parametrizations + `test_namespace_isolation` failed in CI, run [31591651133](https://github.com/husarion/rosbot_ros/actions/runs/31591651133)), not flaky — happens on *every* bringup shutdown once any `node_container` exists anywhere in the tree, not just on an actual controller crash. Same symptom (`Cannot shutdown a ROS adapter that is not running` + `component_container`) independently confirmed in [navigation2#4722](https://github.com/ros-navigation/navigation2/issues/4722) — a `launch_ros` framework interaction, not something fixable from our YAML. **Why `on_exit: shutdown` stays despite this:** without it, a controller_manager crash leaves the rest of the stack (RSP, EKF, joy, LED, asset_server, HW/MAVLink bridge) running in a silent degraded state — topics still flow, robot looks alive, nothing actually drives it. The snap's `daemon` service (`snapcraft_template.yaml.jinja2`) has `restart-condition: always` + `restart-delay: 5s` specifically so a full fail-fast shutdown is cheap to recover from — the two mechanisms are meant to work together. Kept from this attempt (harmless on their own, no `node_container` involved): `rosbot_description` is now the single owner of `tf_namespace_bridge.yaml` (was duplicated identically across `rosbot_bringup`/`rosbot_gazebo`/`rosbot_description`); its path is an internal `let` (matching `components_config`'s pattern), not a public arg. Don't retry composable nodes anywhere `on_exit: shutdown` (or any other `OnProcessExit`-triggered `Shutdown`) is in the same launch tree until upstream `launch_ros` fixes the double-shutdown race.*
- *2026-08-17 — CPU-cost analysis of the manipulator stack on the Jetson Orin Nano identified `moveit_servo`'s `collision_monitor` loop as the single hottest thread (~91% of one core, live-measured) and `dynamixel_hardware_interface`'s `read()` as a real-time-budget risk (2.7–4.9 ms of a 10 ms/100 Hz cycle, ~200–300x costlier than the base's HW interface, per `/controller_manager/statistics/full`) rather than a CPU-% cost (blocking serial I/O). Fixed [moveit_servo.yaml](rosbot_moveit/config/moveit_servo.yaml): `is_primary_planning_scene_monitor` `true→false` (move_group.launch.py already runs the canonical primary PSM — servo was duplicating its own world/scene monitor against the yaml's own documented guidance) and `collision_check_rate` `30→20 Hz` (still 1.33x margin under the 20 mm self-collision threshold at the 1 rad/s joy2servo clamp, ~33% cut on the always-on dual self+scene FCL check loop). Needs an HW re-verify (fast jog toward self-collision/an obstacle, confirm it still stops before contact) before trusting in the field — not yet HW-tested.*
- *2026-09-23 — micro-ROS removed together with the firmware bump to `v2.2.0-jazzy` (rosbot-firmware #14): `microros.launch.py`, `microros_localhost_only.xml`, the `backend` launch arg, `configure_robot --backend` and the `micro-ROS-Agent` pin are gone; `rosbot[_xl].yaml` include `mavlink.launch.py` directly. `configure_robot` no longer sends `BACKEND:` — v2.2.0 treats it as optional and ACKs only `mavlink`. **Snap compatibility:** `ros2 launch` silently ignores an undeclared arg (verified), so a snap still passing `backend:=mavlink` keeps working until `daemon_start.sh` drops it. HW-verified on ROSbot 3: new `flash_firmware` + `configure_robot` against v2.2.0, then `rosbot_mavlink_bridge` delivering `_imu/data`.*
- *2026-09-24 — `odometry/wheels` 20 → 50 Hz and EKF 25 → 50 Hz. HW-compared on ROSbot 3 (`rosbot-e4607f`, OAK camera running, nav2 stopped), 2×(+360°/−360°) at 0.75 rad/s per variant: CPU `ekf_node` 6.0 → 8.0% of one core, everything else unchanged; filtered yaw rate lags the gyro by 5–15 ms in every variant; no EKF overrun during the runs. Odom `twist_covariance_diagonal` ×2.5 (keeping the old odom-vs-gyro information rate) changed nothing measurable, so the measured values stay. Q needs no retune for a new frequency — robot_localization adds `delta_sec * process_noise_covariance`. **Finding, not fixed:** `odometry/filtered` turns ~2.7% short (342° for a 351° gyro integral, wheels 350°) in every variant, because the EKF fuses the BNO055 NDOF absolute yaw, which the magnetometer pulls. Static noise measured on the same unit: gyro z variance 1.4–2.3e-6 (config 2.0e-3), wheel yaw-rate error vs gyro in steady rotation ~3.5e-4 (config 2.8e-3), accel x/y ~1e-4 (not fused). Overruns ("Failed to meet update rate", 29–280 ms stalls) track CPU contention (nav2 + OAK on 4 cores, or an extra rclpy probe), not the EKF rate. Under nav2 + OAK load (5 min each, robot still): 0 overruns at 25 Hz and at 50 Hz, `ekf_node` 7.5 → 9.8%, system 62 → 64% of 4 cores. `odom0/imu0_queue_size` 5 → 10 in the same change, so a 100–280 ms stall does not overwrite IMU samples before the filter catches up. The four `twist_covariance_diagonal` copies (both models, diff + mecanum) are identical — measured once, never on the XL's mecanum drive.*
- *2026-10-23 — renamed every `launch_pytest.fixture` called `generate_test_description` (`test_bringup`, `test_namespace_isolation`, `test_led_strip`). `launch_testing` 3.4.12 collects any test module that exposes that name as its own legacy launch test, so the tests failed with "Fixture called directly" / "unexpected extra argument 'request'" and CI went red on every branch from 2026-10-20. Never name a `launch_pytest` fixture `generate_test_description`.*
- *2026-10-29 — `joy2servo` now retries `servo_node/switch_command_type=JOINT_JOG` from a 1 s wall timer until servo confirms (was: one `wait_for_service(5s)` + one fire-and-forget request at startup). Field report: RT+sticks dead on a ROSbot XL while Start/Home/gripper worked, log full of `servo_node: Command type has not been set` (231 in 6 s, i.e. joy → joy2servo → servo_node chain alive, only servo's command-type gate closed). Cause: moveit_servo jazzy never initialises `expected_command_type_` (`std::atomic<CommandType>` with no initializer, same on upstream `main`), so servo rejects JointJog until `switch_command_type` succeeds, and the one boot-time call lost a race. Confirmed from two consecutive boot logs of that robot: both print `switch_command_type not available after 5s` (the old code's give-up message). joy2servo's 5 s starts once its MoveGroupInterfaces are built (~when move_group is ready); servo_node needs 7–9 s from process start (robot model load 1.1–1.5 s, then waiting for the full arm joint state) before it creates the service. Both deadlines land within ±0.2 s: servo_node finished 10 ms after joy2servo gave up in one boot, 0.13 s before in the other (service not yet discovered), so which side wins is timing luck — hence "sometimes works". The X/Y mode buttons only flip joy2servo's own flag and can't fix it. Manual workaround on a stuck robot: `ros2 service call /<ns>/servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 0}"`. Not HW-verified.*
- *2026-11-18 — `RosbotSystem`/`RosbotImuSensor` `on_activate` drains its subscription with `take()` instead of waiting for the CM executor, and `connection_check_period_ms` 1000 → 20. The old spin-wait deadlocked any single-threaded CM executor (activation failed after 25 s on ROSbot 3) and broke ros2_control's rule that components must not block the CM executor. Measured on ROSbot 3 with a test `ros2_control_node`: stock MultiThreaded 31% of a core, SingleThreaded 25%, EventsExecutor 17%; upstream `ros2_control_node` hard-codes MultiThreaded. Spec: [.claude/specs/hw-activation-take.md](.claude/specs/hw-activation-take.md).*
- *2026-11-18 — [controller.yaml](rosbot_controller/launch/controller.yaml) resolves `controllers.yaml` through `$(command ...)` while the launch file is parsed, and `ros2_control_node` + spawner start without the old 3 s timer that only waited for that `sed`. Measured on ROSbot 3 (launch start → controllers active, 5 restarts each): 7.2 s or 9.3 s with the timer, 6.8–7.1 s without. **Why the 9.3 s outliers:** in the robot world a new Fast DDS participant often learns about an existing one only from its periodic announcement (default every 3 s), so a fresh client waits 0–3 s for a service; more initial announcements on the new side do not help, a 0.5 s announcement period on the existing side caps it at ~0.55 s. Starting the spawner early lets it discover controller_manager while the MCU bridge is still coming up, off the critical path. Launch YAML `on_exit` accepts only `shutdown`, hence `$(command ...)` rather than starting nodes after the `sed` process exits.*
- *2026-12-03 — `husarion_components_description` split (its #38): Gazebo launch files + bridge configs moved to the sibling package `husarion_components_gazebo` in the same repo, which exec_depends on the full Gazebo stack. `spawn_robot.yaml` includes `gz_components.launch.py` from there. Because both packages come with one `vcs import`, a hardware build must scope rosdep (`--from-paths $(colcon list --packages-up-to rosbot_bringup --paths-only)`, as in `docker/Dockerfile.hardware`) or drop a `COLCON_IGNORE` in it (rosbot-snap); `rosdep install --from-path src` pulls Gazebo. `rosbot_controller` now declares `joint_trajectory_controller`, which it loads for the XL arm and previously got only transitively.*

---

## 10. Quick command reference

| what | command |
|---|---|
| Build single package | `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select <pkg>` |
| Build with dependents | `--packages-up-to <pkg>` |
| Test single package | `colcon test --packages-select <pkg> && colcon test-result --verbose` |
| Pre-commit | `pre-commit run -a` |
| List launch args | `ros2 launch <pkg> <file> -s` |
| Flash firmware | `ros2 run rosbot_utils flash_firmware --robot-model rosbot[\|_xl]` |
| Activate manipulator | `ros2 run rosbot_controller arm_control active` |
| External config dir | `ros2 run rosbot_utils create_config_dir <dst>` |
| Spawn another robot in sim | `ros2 launch rosbot_gazebo spawn_robot.yaml robot_model:=… namespace:=robotN x:=… y:=…` |
