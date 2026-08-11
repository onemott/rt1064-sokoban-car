# QUAD_4096 换件后速度环重调基线记录 (2026-08-11)

> **用途**：换 4096 线正交编码器（`ENCODER_HARDWARE_VARIANT=QUAD_4096`）后，内环速度 PID
> 工作在脉冲/5ms 域，目标(`regular_to_pulse`)与反馈(`encoder_*_speed`)随 `ENCODER_LINES`
> 1024→16384 同乘 16，物理闭环增益等效 ×16，需重调。本文件记录**重调前基线**，供回滚对照。

## 基线（重调前，已由 git tag 锚定）

- **git tag**：`baseline/pre-quad4096-speed-pid-2026-08-11`（指向调参前 HEAD）
- **回滚**：`git checkout baseline/pre-quad4096-speed-pid-2026-08-11 -- Project/CODE/motion_parameter_defaults.h`

## 当前内环速度 PID 值（基线）

- **真源**：`Project/CODE/motion_parameter_defaults.h`
- `NORMAL_SPEED_PID_PARAMS_INITIALIZER`（:121）与 `DUCT_SPEED_PID_PARAMS_INITIALIZER`（:235）
  两套完全相同；当前活跃变体 = `DUCT`（`MOTION_PARAMETER_VARIANT`）。
- 结构 `{kp, ki, kd, max_out}`，4 方向档 × 4 轮全部同值：

| 参数 | 基线值 |
|---|---|
| kp | 68.30 |
| ki | 11.75 |
| kd | 0.0 |
| max_out | 8000.0 |

## 建议重调值（已按用户授权例外应用，2026-08-11）

理由：误差域 ×16，需把误差域增益 ÷16 以保持同一物理闭环响应；`max_out` 是输出限幅（PWM 域），不改。

| 参数 | 基线 | 建议(÷16) |
|---|---|---|
| kp | 68.30 | 4.27 |
| ki | 11.75 | 0.73 |
| kd | 0.0 | 0.0（不变） |
| max_out | 8000.0 | 8000.0（不变，输出限幅） |

## 附带脉冲域辅助参数（未启用则不涉及本轮改动）

| 参数 | 位置 | 基线 | 若启用需 |
|---|---|---|---|
| `WHEEL_PID_AUTOZERO_DEADBAND_PULSE` | speed_control.c:110 | 2.0（现 `WHEEL_PID_AUTOZERO_ENABLED=0`） | ×16 |
| `PID_TUNING_SPEED_STEP_PULSE` | speed_control.h:42 | 50 | ×16 或重标 |
| `PID_TUNING_POSITION_MAX_SPEED_PULSE` | speed_control.h:63 | 600 | ×16 或重标 |

## 说明

- 这是"保持与旧编码器相同物理闭环响应"的**起点**，非终点；4096 线低速反馈平滑 16 倍，
  可能还能进一步调（低速更激进）。板测用 KEY4 速度阶跃 + 屏 Page13 微调。
- 本次重调为**用户明确授权的例外**（AGENTS.md §4），commit message 标 `❗EXCEPTION❗`。
