# Tasks
- [x] Task 1: 梳理推箱换向时的动作边界与补偿职责
  - [x] SubTask 1.1: 审阅 `semantic_solver_port.cpp` 中从路径搜索生成 `MOVE -> PUSH` 序列的逻辑，明确 `push_pos`、绕行 `MOVE`、最终 `PUSH` 的边界。
  - [x] SubTask 1.2: 记录当前 `PUSH_REPOSITION_COLLISION_MARGIN_GRID` 与 `PUSH_TO_TARGET_APPROACH_MARGIN_GRID` 的现有触发点，确认需要保留和迁移的职责。

- [x] Task 2: 设计并实现“按整段到 push_pos 的路径几何判定侧向绕行”
  - [x] SubTask 2.1: 在 `semantic_solver_port.cpp` 中新增一个最小化的辅助逻辑，用于基于到 `push_pos` 的整段 `MOVE` 路径判断是否属于“从箱子侧面绕到另一侧继续推”。
  - [x] SubTask 2.2: 让该逻辑能指出应当施加补偿的 `MOVE` 节点，而不是只返回一个布尔值。
  - [x] SubTask 2.3: 明确无补偿场景，包括同轴直进、无绕行路径、已经在 `push_pos` 上三类情况。

- [x] Task 3: 将绕行补偿从 PUSH 时刻前移到 MOVE 时刻
  - [x] SubTask 3.1: 修改 `execute_plan_step_by_step`，在被选中的绕行 `MOVE` 目标上施加 `PUSH_REPOSITION_COLLISION_MARGIN_GRID`，不再在普通 `PUSH` 分支中重复施加该补偿。
  - [x] SubTask 3.2: 修改 `execute_pure_pursuit_plan`，保证纯跟踪模式下对同一类绕行路径执行一致的补偿策略。
  - [x] SubTask 3.3: 保持默认标准 20cm 中心距不变，只有识别为侧向绕行时才前移补偿。

- [x] Task 4: 明确与目标压入补偿的边界
  - [x] SubTask 4.1: 保留 `PUSH_TO_TARGET_APPROACH_MARGIN_GRID` 只用于“最后一推到目标点”的职责。
  - [x] SubTask 4.2: 验证“绕行补偿已在 MOVE 阶段触发”与“最后一推压入目标点”不会对同一笔安全余量重复叠加。

- [ ] Task 5: 增加可验证的调试与回归检查
  - [ ] SubTask 5.1: 增加精简调试输出，至少能区分“无补偿”“MOVE 阶段绕行补偿”“PUSH 目标压入补偿”。
  - [ ] SubTask 5.2: 以“左侧 -> 下方：下移一格再右移一格”为代表案例，验证补偿落在下移阶段而不是 `PUSH` 阶段。
  - [ ] SubTask 5.3: 以“同轴连续推”“已经在 `push_pos` 上直接推入目标点”为反例，验证不会误触发绕行补偿。

# Task Dependencies
- [Task 2] depends on [Task 1]
- [Task 3] depends on [Task 2]
- [Task 4] depends on [Task 3]
- [Task 5] depends on [Task 3] and [Task 4]
