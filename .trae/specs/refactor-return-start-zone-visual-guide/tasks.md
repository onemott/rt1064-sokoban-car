# Tasks

- [x] Task 1: 将返航目标建模从“两阶段补偿”重构为“整数锚点 + 浮点视觉终点”。
  - [x] SubTask 1.1: 保留现有四个整数返航标准格点作为候选锚点，不把 BFS 与最近点选择改成浮点规划。
  - [x] SubTask 1.2: 为右侧与左侧发车区分别新增独立的行偏移和列偏移配置，统一使用网格单位表达。
  - [x] SubTask 1.3: 由选中的整数锚点加左右独立偏移，派生最终 `dock_row_g0 / dock_col_g0` 浮点视觉终点。

- [x] Task 2: 为视觉引导执行层补充“浮点网格终点闭环”能力。
  - [x] SubTask 2.1: 在不破坏现有整数网格视觉引导入口的前提下，新增支持浮点网格目标的返航执行入口。
  - [x] SubTask 2.2: 让视觉闭环从一开始就以浮点终点为收敛目标，而不是先到整数锚点再另起一段连续补偿。
  - [x] SubTask 2.3: 继续复用现有多段执行、稳检、`STALE_ABS`、`DENIED`、`LIMIT` 等返航语义。

- [x] Task 3: 保持整数锚点规划，同时让直达与绕障模式共享同一浮点终点执行逻辑。
  - [x] SubTask 3.1: `ENABLE_RETURN_OBSTACLE_AVOID=0` 时，直达模式直接对浮点视觉终点闭环。
  - [x] SubTask 3.2: `ENABLE_RETURN_OBSTACLE_AVOID=1` 时，绕障仍只规划到整数锚点，但最终执行目标切换为同一浮点视觉终点。
  - [x] SubTask 3.3: 消除当前“先到锚点再补偿”的停顿式返航实现。

- [x] Task 4: 将返航交接门控升级为“浮点终点到位”单一完成条件。
  - [x] SubTask 4.1: 只有偏移后的浮点视觉终点确认到位后，才允许回正车头。
  - [x] SubTask 4.2: 只有偏移后的浮点视觉终点确认到位后，才允许发送 `REMAP`、请求地图并进入 NOMAP 接管。
  - [x] SubTask 4.3: 浮点终点未到位或被拒绝时，必须阻断“已回发车区”的后处理。

- [x] Task 5: 重构返航日志与显示语义。
  - [x] SubTask 5.1: 明确区分“整数规划锚点”和“浮点执行终点”两类日志。
  - [x] SubTask 5.2: 日志中输出左右独立的行偏移/列偏移及最终浮点终点坐标。
  - [x] SubTask 5.3: 避免再出现“锚点到位后又另起一段补偿”的误导性提示。

- [x] Task 6: 验证返航浮点视觉终点方案。
  - [x] SubTask 6.1: 验证最近返航点选择与 BFS 仍基于四个整数标准点。
  - [x] SubTask 6.2: 验证右侧与左侧发车区分别支持独立行偏移与列偏移。
  - [x] SubTask 6.3: 验证直达与绕障两种模式最终都对同一浮点视觉终点闭环。
  - [x] SubTask 6.4: 验证交接仅在浮点终点到位后触发，不再依赖“两阶段补偿完成”。
  - [x] SubTask 6.5: 验证本轮改造未破坏现有普通点位视觉引导移动行为。

# Validation Notes
- 本轮已完成静态实施与 diagnostics 验证。
- 尚未做实机验证；联调时应重点验证：返航停顿感是否消失、左右独立行偏移是否按预期生效、绕障模式是否仍保持整数锚点规划且最终闭环到同一浮点终点。

# Task Dependencies
- Task 2 depends on Task 1
- Task 3 depends on Task 2
- Task 4 depends on Task 2
- Task 4 depends on Task 3
- Task 5 depends on Task 2
- Task 6 depends on Task 3
- Task 6 depends on Task 4
- Task 6 depends on Task 5
