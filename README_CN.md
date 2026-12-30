# 6-PUS 手持骨钻研究 · 受力反馈辅助位置控制

[English](README.md) · **简体中文**

能否利用支链的受力变化，在保留位置伺服的同时改善上盘的姿态稳定？这个 ROS 2 工程在逆运动学与电缸之间加入补偿环。上位机根据受力差修正每根电缸的位置目标，驱动器始终接收**位置指令**。

[第五篇 · 约 24 分钟的实机记录](https://lyhhub.pages.dev/2026/11/13/6-pus-stewart-5-position-to-native-force-control/#二、受力反馈辅助位置控制) · [三种驱动方案](https://lyhhub.pages.dev/2026/11/13/6-pus-stewart-5-position-to-native-force-control/) · [主动稳定专题](https://lyhhub.pages.dev/start-here/active-stabilization/) · [个人网站](https://lyhhub.pages.dev/)

## 这套方案加了什么

[位置伺服](https://github.com/LiorenYuhang/6pus-bone-drill-position-control/blob/main/README_CN.md)把逆运动学算出的长度目标交给位置伺服。本项目在这一步之前叠加一个随时间变化的位置修正量。另一套[原生轴向力控](https://github.com/LiorenYuhang/6pus-bone-drill-force-control/blob/main/README_CN.md)直接下发力目标。本文档中的“力”指电缸轴向受力，电机轴转矩不参与指令计算。

1. 基座 IMU 提供姿态前馈，上盘 IMU 提供姿态反馈。[姿态控制与逆运动学](bone_ws/scripts/research/force_torque_control/imu_chain.py)生成六轴长度变化量，程序以首次测得的位置为起点。
2. [ROS 节点](bone_ws/scripts/research/force_position_control/ros_node.py)将位置与受力按同一组状态帧配对。六轴依次接收，各自保留时间戳。
3. [控制器](bone_ws/scripts/research/force_position_control/controller.py)根据每轴位置误差计算相对受力需求，将它与相对受力测量值相减。受力差经增益换算、限速和积分得到位置修正量。
4. [串口驱动](bone_ws/scripts/research/force_position_control/uart_driver.py)检查六轴目标，按时间间隔限速，再把米换算成步数，通过 `0x29` 下发给处于位置伺服模式的驱动器。

## 怎样读长测曲线

网站图 1 画的是每个时刻六轴中最大的绝对位置误差和修正量。那次运行中，两者逐步上升，最大修正量为 **1.118 mm**。记录本身没有确定偏移原因，也不足以判断姿态稳定是否改善。

**公开配置和这次实验需要分开看。** 当前 [calibrated_config.json](bone_ws/scripts/research/force_position_control/calibrated_config.json) 将每轴修正量限制为 **±0.05 mm**。这份配置无法产生图中的最大修正量，仓库也未标明该次实验对应的提交。

| 参数 | 公开版本的含义 |
| --- | --- |
| `relative_raw` | 各轴减去带载静止参考，再乘以各自的有符号比例。相对读数为零时仍可能承受静载，尚未标定为 N。 |
| `kp / ki / kd` | 代码保留 PID 结构，当前姿态和长度误差控制器的积分、微分增益都为零。 |
| `correction_limit_m` | 单轴累计修正量的上限为 0.00005 m，即 2 步。 |
| `max_start_delta_steps` | 最终指令相对启动位置最多偏移 20 步，即 0.5 mm。驱动行程限制另行检查。 |
| 更新与限速 | 标称周期 20 ms，软件速度上限 17 mm/s。额外轨迹滤波关闭，串口限速仍生效。 |

对每一轴，`dt` 取相邻两帧的接收时间差，`A` 是受力差到修正速度的映射系数。首帧只初始化状态。

```text
force_measured = relative_scale × (raw − raw_zero)
force_error    = force_demand − force_measured
velocity       = clip(A × force_error, −v_max, v_max)
offset         = clip(offset + velocity × dt, −offset_max, offset_max)
q_command      = q_IK + offset
```

## 离线检查与 ROS 2 构建

在仓库根目录运行。第一条命令只测试补偿算法，需要 Python 和 pytest。构建工作空间还需要 Ubuntu、ROS 2 Jazzy、colcon 和工作空间依赖。

```bash
python3 -m pytest bone_ws/scripts/research/force_position_control/test_controller.py -v

cd bone_ws
source /opt/ros/jazzy/setup.bash
colcon --log-base log/force_position build --base-paths src \
  --build-base build/force_position --install-base install/force_position
source install/force_position/local_setup.bash
```

## 实机入口与停机

> [启动脚本](bone_ws/scripts/run_force_position_feedback_pid.sh)会传入 `--active --select-servo`，可直接写入电缸。它读取保存的受力参考，启动时不会重新清零。实机操作前先核对[硬件与标定说明](docs/research/6PUS_FORCE_POSITION_HARDWARE.md)、串口独占、六轴参考状态和急停条件。`--read-only` 仍会连接真实传感器。

[运行程序](bone_ws/scripts/research/force_position_control/runtime.py)接受 Ctrl+C、`/force_position/stop` 或指定时长结束请求。若已经写过驱动，退出时会逐轴尝试一次暂停（`0x1A`），记录应答和错误，再结束通信。**此入口没有自动返回 HOME 的轨迹。** 需要检查 `pause_complete` 与 `uart_stopped` 的确认字段。

## 查看结果

在 [results/force_position/](results/force_position/) 中对照每次运行的 `config.json` 和 `telemetry.jsonl`。先看基座扰动与上盘姿态，再核对 `error_m`、`force_error_relative`、`correction_m` 和实际下发的 `targets_steps`，可以区分控制器要求的修正与串口最终发出的指令。

运行时可查看 `/force_position/attitude`、`/force_position/relative_force`、`/research_force_position/diagnostics` 和 `/force_position/uart_state`。
