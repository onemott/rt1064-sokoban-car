# 直线动作聚合与安全限速 Spec

## Why
当小车推箱子时，如果连续多个 PUSH 动作方向一致，原逻辑会一格一格地执行，导致推箱子过程不连贯。同时，当长距离推箱子时，PID 容易输出过大的驱动力导致速度过快，引起箱子侧滑或翻转。因此需要聚合共线的 PUSH 动作，并在长距离推箱子时进行安全限速。

## What Changes
- 修改 `semantic_solver_port.cpp` 中的 `optimizePathNodes` 函数，使其不仅能合并 `MOVE` 动作，还能合并共线的 `PUSH` 动作。
- 在 `semantic_solver_port.cpp` 的 `execute_plan_step_by_step` 函数中，调用物理移动前，如果判断为长距离 PUSH（距离 > 1），则设置限速标志位。
- 在 `motion_model.c` 中新增全局限速标志位 `g_is_long_push`。
- 修改 `motion_model.c` 中的 `move_to_position` 函数，如果检测到限速标志位，将 `max_speed` 从 1.0f 限制为 0.4f。

## Impact
- Affected specs: 动作优化逻辑、底盘 PID 限速逻辑
- Affected code: `Project/CODE/semantic_solver_port.cpp`, `Project/CODE/motion_model.c`

## ADDED Requirements
### Requirement: 连续 PUSH 动作聚合
系统应在解析一连串的 Action 时，检查是否存在连续的、方向相同的 PUSH 动作。如果是，则将其打包为一个超长的 PUSH 动作，使底层 move_to_position 一次性设定最终目标点，实现不减速的平推。

#### Scenario: 成功合并动作
- **WHEN** 规划出三个连续的向右 PUSH 动作
- **THEN** 它们被合并为一个跨越三格的向右 PUSH 动作，并传递给执行函数。

### Requirement: 长距离 PUSH 安全限速
系统在执行 PUSH 动作时，如果判断推送距离超过一格，则触发底盘限速。

#### Scenario: 成功限速
- **WHEN** 执行一个长度大于 1 的 PUSH 动作
- **THEN** 底盘最大速度被钳制为 0.4 m/s，推完后恢复正常速度 1.0 m/s。
