# 推箱换向绕行补偿前移 Spec

## Why
当前 `PUSH_REPOSITION_COLLISION_MARGIN_GRID` 的补偿是在 `PUSH` 执行时才施加，无法保护“小车从箱子侧面绕到另一侧继续推”这段最容易发生擦边的过程。需要把补偿的判定依据改为“到 `push_pos` 的整段路径几何”，并把补偿前移到绕行 `MOVE` 阶段。

## What Changes
- 将“侧向绕行补偿”的判定对象从单个 `PUSH` 动作改为“玩家到下一个 `push_pos` 的整段 `MOVE` 路径”。
- 在推箱换向时，为选中的绕行 `MOVE` 目标提前施加与箱子的安全间距补偿，而不是等到后续 `PUSH` 时再补。
- 保持标准 20cm 中心距作为默认行为；仅在识别为“从箱子侧面绕到另一侧继续推”的路径几何时启用补偿。
- 明确补偿与 `PUSH_TO_TARGET_APPROACH_MARGIN_GRID` 的边界：前者保护绕行进站位，后者只保护最终压入目标点。
- 增加可观察的调试输出，便于区分“未触发补偿”“绕行补偿前移已触发”“目标压入补偿已触发”三种情况。

## Impact
- Affected specs: 推箱执行逻辑、视觉引导浮点目标生成、推箱安全补偿策略
- Affected code: `Project/CODE/semantic_solver_port.cpp`, `Project/CODE/semantic_solver_port.h`

## ADDED Requirements
### Requirement: 按整段路径几何识别侧向绕行
系统 SHALL 在每次准备继续推箱前，基于玩家到下一推动位 `push_pos` 的整段 `MOVE` 路径识别是否属于“从箱子侧面绕到另一侧继续推”的换向绕行，而不是仅依据最终 `PUSH` 时玩家与箱子的相对朝向做判断。

#### Scenario: 从左侧绕到下方继续推
- **WHEN** 箱子当前位于小车右侧，小车需要通过“先下移一格、再右移一格”到达箱子下方的 `push_pos`
- **THEN** 系统将该段路径识别为一次侧向绕行换向
- **AND** 后续补偿决策以这整段到 `push_pos` 的路径几何为依据

#### Scenario: 同轴直进不触发
- **WHEN** 小车已经位于当前推箱轴线上，只需直行到下一推动位
- **THEN** 系统不将该过程识别为侧向绕行
- **AND** 保持标准 20cm 中心距，不额外施加绕行补偿

### Requirement: 绕行补偿必须前移到 MOVE 阶段
系统 SHALL 在被判定为侧向绕行时，将安全间距补偿施加到绕行 `MOVE` 过程中的选定目标点，使小车在靠近箱子边角前就已经拉开安全距离，而不是等到后续 `PUSH` 时才补偿。

#### Scenario: 下移阶段提前留距
- **WHEN** 小车从箱子左侧绕到箱子下方，路径为“下移一格 -> 右移一格”
- **THEN** 系统将补偿施加在下移阶段对应的 `MOVE` 目标上
- **AND** 小车在完成下移后已经与箱子保持额外安全间距
- **AND** 随后的右移动作不会因仍保持标准 20cm 中心距而与箱子贴得过近

#### Scenario: 不再在 PUSH 时重复补偿绕行余量
- **WHEN** 绕行补偿已经在到 `push_pos` 的 `MOVE` 阶段生效
- **THEN** 后续普通 `PUSH` 不再重复叠加同一笔绕行补偿

## MODIFIED Requirements
### Requirement: 推箱补偿优先级与职责边界
系统 SHALL 将推箱安全补偿拆分为两个职责明确的机制：`PUSH_REPOSITION_COLLISION_MARGIN_GRID` 仅用于“换向绕行进站位”的路径安全补偿，`PUSH_TO_TARGET_APPROACH_MARGIN_GRID` 仅用于“最后一推压入目标点”的终点补偿；两者不得互相替代。

#### Scenario: 最后一推到目标点
- **WHEN** 小车已经位于正确推动位，且当前 `PUSH` 会把箱子送入目标点
- **THEN** 系统仅按目标压入补偿规则调整该次 `PUSH` 的视觉落点
- **AND** 不因没有绕行路径而触发侧向绕行补偿

#### Scenario: 绕行后再继续普通推箱
- **WHEN** 小车先完成一次侧向绕行到达新的 `push_pos`，随后执行非终点 `PUSH`
- **THEN** 系统保留已在 `MOVE` 阶段施加的绕行安全余量
- **AND** 后续该次 `PUSH` 继续按标准 20cm 中心距执行
