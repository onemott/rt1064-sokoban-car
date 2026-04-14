# Tasks
- [x] Task 1: 增加全局限速标志并在底层运动控制中应用
  - [x] SubTask 1.1: 在 `motion_model.c` 中定义全局变量 `int g_is_long_push = 0;`。
  - [x] SubTask 1.2: 修改 `move_to_position`，加入速度钳制逻辑，当 `g_is_long_push` 为 1 时 `max_speed = 0.4f`，否则 `max_speed = 1.0f`。
- [x] Task 2: 优化路径节点，支持 PUSH 动作聚合
  - [x] SubTask 2.1: 在 `semantic_solver_port.cpp` 中修改 `optimizePathNodes`，使其支持合并连续且共线的 `ActionType::PUSH` 动作（确保同一箱子、同方向）。
- [x] Task 3: 在执行步骤中触发限速
  - [x] SubTask 3.1: 在 `execute_plan_step_by_step` 循环中，判断当前 action 是否为 PUSH 且距离 `dist > 1`。如果是，在调用 `move_by_string` 前设置 `g_is_long_push = 1`，调用结束后恢复为 `0`。

# Task Dependencies
- [Task 2] depends on none
- [Task 1] depends on none
- [Task 3] depends on [Task 1]
