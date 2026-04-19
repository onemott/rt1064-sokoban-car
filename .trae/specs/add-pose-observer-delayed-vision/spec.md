# 位姿观测器延迟视觉补偿 Spec

## Why
当前运动控制主链直接使用 `current_position/current_angle`，视觉校正则通过事件式重置位置参与系统，这会带来里程计漂移、视觉时延错位和校正硬跳变三个问题。需要以最小增量引入一个“编码器预测 + 视觉延迟校正”的位姿观测器，同时保持原有规划层与运动控制层的主体结构不被推翻。

## What Changes
- 新增一个轻量位姿观测器，统一发布 `observer_pose`，作为运动控制层的连续位姿来源。
- 在观测器内部增加短时历史缓冲，用于按固定或真实 `delay_ms` 对视觉测量进行回查、校正和回放。
- 修改 `move_to_position` 和 `move_pure_pursuit`，使其读取 `observer_pose` 计算误差、到点判定和卡死检测，而不是直接读取裸 `current_position`。
- 修改视觉接线：运动中收到视觉测量时，不再直接重置 `current_position`，而是构造视觉测量包交给观测器处理。
- 保留停车精校准能力；停车精校准允许通过强制 reset 将观测器与理论网格中心重新对齐。
- 规划层继续下发固定目标点，不在运动过程中动态补偿目标点；动作结束后可按观测器投影结果同步离散网格位置。

## Impact
- Affected specs: `position-calibration`
- Affected code: `Project/CODE/motion_model.h`, `Project/CODE/motion_model.c`, `Project/CODE/serial_uart.c`, `Project/CODE/semantic_solver_port.cpp`

## ADDED Requirements
### Requirement: 统一位姿输出
系统 SHALL 提供一个统一的 `observer_pose` 输出，作为位置环、Pure Pursuit、到点判定和卡死检测的连续位姿输入。

#### Scenario: 控制器读取统一位姿
- **WHEN** `move_to_position` 或 `move_pure_pursuit` 执行位置误差计算
- **THEN** 其位置输入来自 `observer_pose`
- **AND** 规划层给出的目标点保持不变

### Requirement: 高频编码器预测
系统 SHALL 基于现有编码器反解的车体速度和现有 IMU 角度，在固定控制周期内更新观测器状态，并写入短时历史缓冲。

#### Scenario: 仅编码器预测也能持续输出位姿
- **WHEN** 暂时未收到新的视觉测量
- **THEN** 观测器仍持续输出最新 `observer_pose`
- **AND** 历史缓冲至少保留最近一段可用于视觉回查的状态

### Requirement: 视觉延迟回查校正
系统 SHALL 在收到视觉测量时，先定位其对应的过去时刻状态，再在该历史节点执行位置校正，最后将中间运动回放到当前时刻。

#### Scenario: 视觉到达时不再硬改当前状态
- **WHEN** MCU 收到一帧带有网格坐标或偏差向量的视觉测量
- **THEN** 系统根据固定 `VISUAL_DELAY_MS` 或测量自带的 `delay_ms` 计算目标历史时刻
- **AND** 在该历史节点应用校正并回放到当前
- **AND** 不直接在运动中硬写 `current_position`

### Requirement: 停车强校正保留
系统 SHALL 保留停车精校准能力，但该强校正只允许在停止或低速稳定窗口内执行。

#### Scenario: 停车精校准后重置观测器
- **WHEN** `calibrate_position_with_openart` 判定小车已稳定对齐目标格中心
- **THEN** 系统允许调用观测器 reset，将位姿对齐到目标格中心
- **AND** 该能力不改变运动中普通视觉更新的延迟补偿路径

### Requirement: 规划层与观测器解耦
系统 SHALL 保持规划层继续输出固定目标点，不在运动过程中通过修改目标点来吸收视觉误差。

#### Scenario: 目标点固定而反馈状态更新
- **WHEN** 小车从发车区前往第一个箱子邻接点并持续收到视觉数据
- **THEN** 目标点仍保持为规划层给出的固定物理坐标
- **AND** 位置闭环通过更新 `observer_pose` 来反映真实位置变化
- **AND** 规划层在动作结束后可读取观测器投影结果同步自身离散位置

## MODIFIED Requirements
### Requirement: 视觉校正接口行为
现有视觉校正接口的行为 SHALL 从“运动中直接重置 `current_position`”修改为“构造视觉测量并交由位姿观测器处理”；仅停车精校准完成后允许执行一次强制对齐。

#### Scenario: 运动中普通视觉更新
- **WHEN** `verify_position_with_openmv` 或等价视觉入口获得新的位置测量
- **THEN** 该测量先转换为观测器可处理的视觉测量结构
- **AND** 由观测器完成延迟校正和回放
- **AND** 不直接把视觉值写成当前控制状态

### Requirement: 位置环反馈源
现有位置环与 Pure Pursuit 的反馈源 SHALL 从裸里程计状态修改为观测器状态，同时保持原控制律、原目标接口和原上层调用方式尽可能不变。

#### Scenario: 原有运动接口兼容
- **WHEN** 上层继续调用 `move_to_position(target_x, target_y)` 或 `move_pure_pursuit(path, num_points)`
- **THEN** 接口签名保持兼容
- **AND** 控制器内部改为读取观测器位姿
