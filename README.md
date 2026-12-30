# 6-PUS handheld bone drill · Force-assisted position control

**English** · [简体中文](README_CN.md)

Can changes in actuator load improve attitude stabilization while the drives stay in position mode? This ROS 2 controller adds a force-dependent offset to each inverse kinematics (IK) reference. All six actuators still receive **position commands**.

[24-minute hardware trace · Part 5, in Chinese](https://lyhhub.pages.dev/2026/11/13/6-pus-stewart-5-position-to-native-force-control/#二、受力反馈辅助位置控制) · [Compare drive interfaces](https://lyhhub.pages.dev/2026/11/13/6-pus-stewart-5-position-to-native-force-control/) · [Research series](https://lyhhub.pages.dev/start-here/active-stabilization/) · [Website](https://lyhhub.pages.dev/)

## Where the correction enters

The [position servo project](https://github.com/LiorenYuhang/6pus-bone-drill-position-control) sends length targets to the drives. Here, a feedback loop adjusts each target before transmission. The [native force project](https://github.com/LiorenYuhang/6pus-bone-drill-force-control) sends axial force targets directly. No motor-shaft torque command is involved here.

1. The [attitude and IK stage](bone_ws/scripts/research/force_torque_control/imu_chain.py) combines base IMU feedforward with platform IMU feedback. Changes in leg length are anchored to the first measured positions.
2. The [ROS node](bone_ws/scripts/research/force_position_control/ros_node.py) pairs position and force from the same six status frames. Each frame has its own host receipt time.
3. The [controller](bone_ws/scripts/research/force_position_control/controller.py) converts each position error into a relative force demand, subtracts the measured change in force and integrates the rate-limited response into a position offset.
4. The [UART driver](bone_ws/scripts/research/force_position_control/uart_driver.py) checks all six targets, applies a time-based speed limit and converts metres to steps. Register `0x29` receives the corrected target in position servo mode.

## Reading the hardware trace

Figure 1 in Part 5 plots the largest absolute position error and correction across the six axes at each update. Both rose during that run. The maximum correction reached **1.118 mm**. The cause of the drift and any improvement in attitude stabilization remain open questions.

**The published settings differ from the experiment.** The current [calibrated_config.json](bone_ws/scripts/research/force_position_control/calibrated_config.json) caps each correction at **±0.05 mm**. This configuration cannot reproduce the reported peak. The article does not pin the experiment to a commit.

| Setting | Meaning in this checkout |
| --- | --- |
| `relative_raw` | Each axis subtracts its loaded reference and applies a signed scale. Zero can include static load. Absolute force in N has yet to be calibrated. |
| `kp / ki / kd` | Both attitude and length controllers expose PID gains. The saved integral and derivative gains are zero. |
| `correction_limit_m` | Accumulated offset per axis is capped at 0.00005 m, or 2 steps. |
| `max_start_delta_steps` | Final targets must stay within 20 steps (0.5 mm) of the initial reading. Drive limits also apply. |
| Timing and speed | Nominal period of 20 ms and a software speed cap of 17 mm/s. UART speed limiting remains active with the optional trajectory filter off. |

For each axis, `dt` is the time between consecutive frame arrivals and `A` maps force error to correction speed. The first sample initializes state.

```text
force_measured = relative_scale × (raw − raw_zero)
force_error    = force_demand − force_measured
velocity       = clip(A × force_error, −v_max, v_max)
offset         = clip(offset + velocity × dt, −offset_max, offset_max)
q_command      = q_IK + offset
```

## Offline check and ROS 2 build

Start at the repository root. The first command tests the correction algorithm with Python and pytest. The workspace build also requires Ubuntu, ROS 2 Jazzy, colcon and the ROS package dependencies.

```bash
python3 -m pytest bone_ws/scripts/research/force_position_control/test_controller.py -v

cd bone_ws
source /opt/ros/jazzy/setup.bash
colcon --log-base log/force_position build --base-paths src \
  --build-base build/force_position --install-base install/force_position
source install/force_position/local_setup.bash
```

## Hardware entry and shutdown

> The [launcher](bone_ws/scripts/run_force_position_feedback_pid.sh) passes `--active --select-servo` and can write to the drives. It loads saved force references without taring them again. Check the [hardware and calibration guide](docs/research/6PUS_FORCE_POSITION_HARDWARE.md), exclusive bus access, six starting references and emergency stop before operating the prototype. Even `--read-only` connects to real sensors.

The [runtime](bone_ws/scripts/research/force_position_control/runtime.py) accepts Ctrl+C, a `/force_position/stop` request or a duration limit. After a drive write, shutdown attempts one pause (`0x1A`) per axis, records acknowledgements and errors, then closes communication. **This entry has no automatic HOME trajectory.** Inspect confirmation fields in `pause_complete` and `uart_stopped`.

## Inspect a run

Compare `config.json` and `telemetry.jsonl` in [results/force_position/](results/force_position/). Start with the base disturbance and platform response. Trace `error_m`, `force_error_relative`, `correction_m` and the transmitted `targets_steps` to distinguish the requested offset from the final drive command.

Live topics include `/force_position/attitude`, `/force_position/relative_force`, `/research_force_position/diagnostics` and `/force_position/uart_state`.
