# sdbg 完整状态回放优化 Spec

## Why
当前 `sdbg` 回放主要依赖玩家轨迹做二次推演，无法稳定反映箱子、炸弹、墙体等元素的真实变化，且部分推演规则与项目要求不一致。需要把 `sdbg` 改为基于真实状态变化的完整地图回放，确保调试画面与求解器执行语义一致。

## What Changes
- 将 `sdbg` 回放数据从“仅记录玩家路径”升级为“记录完整地图状态序列”。
- 修正 `sdbg` 回放规则，使其符合项目要求：箱子只有到达目的地后才消失、目的地可通行、炸弹可被推动、炸弹爆炸只清除 3x3 范围内墙体且不炸毁箱子。
- 调整 `sdbg_step`、`sdbg_back`、`sdbg_auto`、`sdbg_reset` 的行为，使其基于完整状态帧进行前进、后退、自动播放和复位。
- 为 `sdbg_info` 补充与完整状态回放一致的会话信息，避免仅展示玩家位置导致误判。

## Impact
- Affected specs: 求解调试回放、炸弹/箱子规则展示、终端地图可视化
- Affected code: `Project/CODE/solver_debug.cpp`, `Project/CODE/solver_debug.h`, `Project/CODE/semantic_solver_port.cpp`, `Project/CODE/semantic_solver_port.h`

## ADDED Requirements
### Requirement: sdbg 必须回放完整地图状态
系统 SHALL 在 `sdbg_solve` 的 dry-run 求解过程中记录每一步的完整地图状态，至少包含玩家、箱子、炸弹、墙体与目标点的可视状态，并在回放时直接使用这些状态帧而非依赖玩家轨迹二次推演。

#### Scenario: 单步前进回放完整状态
- **WHEN** 用户执行 `sdbg_solve` 后再执行 `sdbg_step`
- **THEN** 终端显示的地图状态同时更新玩家和其他动态元素
- **AND** 箱子、炸弹、墙体变化与求解过程中的真实状态一致

#### Scenario: 单步后退恢复完整状态
- **WHEN** 用户在已前进若干步后执行 `sdbg_back`
- **THEN** 回放恢复到上一帧完整地图状态
- **AND** 不依赖重新推演玩家轨迹来猜测其他元素位置

#### Scenario: 自动播放完整状态
- **WHEN** 用户执行 `sdbg_auto [interval_ms]`
- **THEN** 自动播放按状态帧顺序显示完整地图状态
- **AND** 用户能够观察到玩家、箱子、炸弹和墙体的变化过程

### Requirement: sdbg 回放规则必须符合项目规则
系统 SHALL 在 `sdbg` 回放中遵循与项目一致的元素行为规则，不得使用与项目规则冲突的简化推演。

#### Scenario: 箱子到达目的地才消失
- **WHEN** 箱子被推动但尚未到达其目标点
- **THEN** 回放中箱子继续保留在地图上
- **AND** 不得因为碰到炸弹或其他中间事件而直接消失

#### Scenario: 目的地可通行
- **WHEN** 玩家或其他合法动作路径经过目标点
- **THEN** 回放不得把目标点当作阻塞物
- **AND** 目标点标记在显示上保持可识别

#### Scenario: 炸弹可被推动
- **WHEN** 求解动作推动炸弹移动
- **THEN** 回放中炸弹位置跟随动作更新
- **AND** 用户能够看到炸弹的完整移动过程

#### Scenario: 炸弹爆炸只清墙不炸箱子
- **WHEN** 炸弹在目标位置触发爆炸
- **THEN** 回放中仅清除 3x3 范围内应被清除的墙体
- **AND** 同范围内箱子不得被炸毁或置为消失

## MODIFIED Requirements
### Requirement: sdbg 调试指令的回放语义
`sdbg_step`、`sdbg_back`、`sdbg_auto`、`sdbg_reset` 和 `sdbg_info` SHALL 围绕“状态帧序列”工作，而不是围绕“玩家路径序列”工作。

#### Scenario: sdbg_info 与状态帧一致
- **WHEN** 用户在任意回放步执行 `sdbg_info`
- **THEN** 输出的玩家、箱子、炸弹和地图状态信息与当前回放帧一致
- **AND** 步数定义与状态帧索引保持一致
