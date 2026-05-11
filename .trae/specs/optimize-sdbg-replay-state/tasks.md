# Tasks
- [x] Task 1: 梳理 `sdbg` 当前回放链路并定义状态帧结构
  - [x] SubTask 1.1: 盘点 `solver_debug.cpp` 中现有玩家轨迹回放、快照缓存与渲染入口，明确需要替换或保留的状态变量。
  - [x] SubTask 1.2: 设计完整状态帧需保存的字段，覆盖玩家、箱子、炸弹、墙体和目标点显示信息。
  - [x] SubTask 1.3: 明确状态帧与 `dbg_step_idx`、`dbg_path_len`、`sdbg_info` 的对应关系，避免首步空走和步数歧义。

- [x] Task 2: 在求解 dry-run 过程中记录完整地图状态序列
  - [x] SubTask 2.1: 在求解器或调试桥接层增加状态回放采集接口，确保每次真实状态变化后都能记录一帧。
  - [x] SubTask 2.2: 让回放采集覆盖普通移动、推箱、推炸弹、炸弹爆炸清墙等场景。
  - [x] SubTask 2.3: 确保采集规则符合项目要求，不再把“箱子撞炸弹消失”作为回放规则。

- [x] Task 3: 将 `sdbg` 回放入口切换为完整状态帧回放
  - [x] SubTask 3.1: 重构 `sdbg_step`、`sdbg_back`、`sdbg_auto`、`sdbg_reset` 使用状态帧索引驱动显示。
  - [x] SubTask 3.2: 更新 `dbg_render_grid` 与 `sdbg_info`，使其展示当前帧的完整地图状态。
  - [x] SubTask 3.3: 处理初始帧、末帧、自动播放结束和回退边界行为，保证用户观察到的步数语义清晰一致。

- [ ] Task 4: 验证回放规则和显示结果
  - [ ] SubTask 4.1: 使用至少一张包含推箱、一张包含推炸弹/炸墙的地图验证回放效果。
  - [x] SubTask 4.2: 确认箱子只有在到达目的地后才消失，且炸弹爆炸不会炸毁箱子。
  - [x] SubTask 4.3: 确认目标点仍可通过，且回放中玩家、箱子、炸弹、墙体变化都能被观察到。

- [ ] Task 5: 修复炸弹爆炸阶段误删箱子的状态更新逻辑并补齐回归验证
  - [x] SubTask 5.1: 移除 `execute_plan_step_by_step` 中爆炸 3x3 范围对活跃箱子的 `active=false` 处理，只清除墙体并按规则移除炸弹。
  - [x] SubTask 5.2: 重新验证“箱子仅到达目标后消失”和“炸弹爆炸不炸箱子”两条回放规则。
  - [ ] SubTask 5.3: 在可运行环境下使用至少一张推箱图和一张推炸弹/炸墙图做回放命令级验证，并回填 Task 4.1/4.2 与 checklist 未完成项。

# Task Dependencies
- [Task 2] depends on [Task 1]
- [Task 3] depends on [Task 2]
- [Task 4] depends on [Task 3]
- [Task 5] depends on [Task 4]
