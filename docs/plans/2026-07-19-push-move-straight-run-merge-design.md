# PUSH 到 MOVE 同向直线段合并设计

## 目标

把执行器已有的同向跨类型直线段能力完整扩展到 `PUSH -> MOVE`。典型场景是
`map_0` 第 3 步推箱后，第 4 步沿同一方向继续空驶：高层仍保留两个离散动作，物理层只发
一次连续直线运动。

## 设计

改动只位于 `SemanticSolver::execute_plan_step_by_step()`，不改规划器、地图、运动参数、
碰撞距离或动作入口。执行计划完成低转折重排后，现有 straight-run 扫描继续负责判断
连续动作是否共线。`MOVE -> PUSH` 保留 `final_move_push_merge` 的原子 unit；
`PUSH -> MOVE` 不折叠成一个伪 PUSH，而是保留两个状态提交 unit，并在 Semantic 全局识别
闭包完成后允许它们跨过已经消费或推断完成的观察点。闭包未完成、方向变化、遇到
`EXPLODE`、中间点仍需真实观察或动作几何非法时，仍按原逻辑拆段。

一个 PUSH 后接 MOVE 的 straight run 在第一个 unit 执行到整段最终玩家目标。PUSH unit
随后提交箱体终点，但不捕获中间 replay；MOVE unit 不再调用运动函数，只提交最终玩家格，
并在整段末尾捕获一次 replay。为避免物理段因末尾动作是 MOVE 而误用 MOVE 分类，新增
function-local `straight_run_contains_push` 元数据。只要整段包含 PUSH，视觉引导动作类别、
长段 bucket 和视觉执行的 push 标志都按 PUSH 处理；终点、final offset、碰撞 margin 和
逐动作状态仍使用原有权威变量，不复用或伪造 PUSH 的箱体终点。

## 失败与回退

- Semantic 识别闭包未完成时，`PUSH -> MOVE` 不跨类型合并。
- 非同向、非轴向或 pending 观察点不能安全绕过时，straight-run 扫描在边界停止。
- 运动失败仍由现有 `MoveResult` 路径返回，后续 MOVE 状态不会提交。
- 不增加全局状态；删除本次 function-local 元数据和准入分支即可恢复原行为。

## 验证

- 源码契约测试覆盖闭包准入、pending 观察点绕过条件及未闭包拆段。
- 源码契约测试覆盖 PUSH 分类贯穿 preview、bucket 和视觉执行。
- 既有 `MOVE -> PUSH`、replay、SolveResult 和完整 solver 测试继续通过。
- ARMCLANG V6.24 唯一 target `nor_sdram_zf_dtcm_v6` 构建为 0 error、0 warning。
- `map_0` 的物理接受仍由用户在 COM8 运行 SDBG 后确认，不用源码测试替代板测。
