# code_fiiiiinal Solver Decision and Planning Port Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 将固定哈希的 `code_fiiiiinal` 求解决策与规划增量完整迁入当前 `SemanticSolver`，同时保持当前执行、安全、参数和 Phase 3 路径不变。

**Architecture:** 以当前 `semantic_solver_port.cpp/.h` 为唯一宿主，按七个能力簇做函数级适配。当前仓已有的 decision graph、PreID、A* parent/action-pool、out-param 邻居接口、缓存优化和 `solve_impl()` 收口继续保留；快照仅提供新增或强化的规划语义，所有动作仍进入当前执行入口。

**Tech Stack:** C++11、RT-Thread、RT1064、ARMCLANG V6.24、Keil MDK、PowerShell、Git、现有 `sdbg` replay。

---

## 固定输入

- Worktree: `D:\Desktop\RTT1064V8\rt1064-sokoban-car-solver-port`
- Branch: `codex/solver-final-port`
- Design commit: `73ba5e5`
- Source snapshot: `D:\Desktop\RTT1064V8\code_fiiiiinal`
- Source cpp hash: `7dacec68b93db00a7ce698068334f7d49814abdc`
- Source h hash: `fb7dd338116eb641dfeb562be0df1804c234f4b9`

每项任务开始前复核来源哈希。若不一致，停止执行。

## 通用验证命令

```powershell
git diff --check
git status --short
git diff --stat
```

默认 Keil 构建：

```powershell
$log = Join-Path $env:TEMP 'solver-port-stage-N.log'
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' `
  -b 'D:\Desktop\RTT1064V8\rt1064-sokoban-car-solver-port\Project\MDK\RT106X.uvprojx' `
  -j0 -o $log
Select-String -Path $log -Pattern 'Program Size|Error\(s\)|Warning\(s\)'
```

期望：完整链接，`0 Error(s), 0 Warning(s)`，并记录 `Code/RO/RW/ZI`。

## 每个代码提交前的四项核对

- [ ] 决策块数值：方向、坐标、代价和中间变量与源算法及当前坐标系一致。
- [ ] Helper 选档：传给路径、方向、profile 和执行 helper 的输入语义正确。
- [ ] Global 残留：新增状态在下一子任务、下一关和异常退出时不会残留。
- [ ] 流程/结构对称：Classic/Semantic/Bomb 和 fallback 走统一计划、执行、日志、错误收口。

---

### Task 1: 建立活的迁移清单与保护基线

**Files:**
- Create: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md`
- Reference: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-design.md`
- Reference: `Project/CODE/semantic_solver_port.cpp`
- Reference: `Project/CODE/semantic_solver_port.h`

**Step 1: 复核固定来源**

Run:

```powershell
git hash-object 'D:\Desktop\RTT1064V8\code_fiiiiinal\Project\CODE\semantic_solver_port.cpp'
git hash-object 'D:\Desktop\RTT1064V8\code_fiiiiinal\Project\CODE\semantic_solver_port.h'
```

Expected: 分别为 `7dacec...` 和 `fb7dd3...`。

**Step 2: 写迁移清单**

清单至少分为四组：

1. 快照新增函数：方向 BFS、观察、交织、序列、Semantic TNT、Classic delta/收益。
2. 已有等价基础：`decision_*`、原 PreID、A* parent/action-pool、BFS 早停、replay。
3. 当前替代实现：out-param `get_neighbors`、当前 `execute_plan_step_by_step`、`solve_impl()`、bool `classic_solve_phase2()`。
4. 明确排除：旧 motion/vision/return/margin、`set_path_capture`、快照 maps、旧调试链。

为每项保留 `pending / ported / current-replacement / excluded` 状态和证据行。

**Step 3: 固化保护符号**

记录以下当前函数，后续不得被快照体覆盖：

- `collision_margin_*`
- `*_pending_collision_margin_recenter*`
- `handle_pose_sync_after_motion`
- `execute_plan_step_by_step`
- `execute_pure_pursuit_plan`
- `solve` 外层与 `solve_impl` 收口
- `classic_exec_diag_*`
- Phase 3 dock 和 `g_auto_run_count` 门禁

**Step 4: 校验并提交**

Run: `git diff --check`

Commit: `docs: 建立求解器迁移审计清单`

---

### Task 2: 能力簇 1 - 规划基础与方向感知代价

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md`

**Step 1: 加入纯规划常量**

从快照移入并保持来源关系：

- `PLAN_COST_OBJECT_TURN_SEARCH_BIAS`
- `SUBTASK_DIR_H_WEIGHT`
- `SUBTASK_DIR_CONTINUITY_BONUS`
- `SUBTASK_DIR_H_AFTER_WEIGHT`
- `BOMB_ROUTE_*`
- `BOX_ROUTE_*`

将 `PLAN_COST_PUSH_DIR_CHANGE` 对齐到快照的 `CLASSIC_TURN_PENALTY`。不得修改 `BOMB_BLAST_RADIUS` 或任何物理参数。

**Step 2: 扩展当前 BFS API**

把当前签名改为：

```cpp
SimpleVector<point> bfs_path(point start,
                             point end,
                             const SimpleVector<point>& obstacles,
                             int initial_dir = -1);
```

保留当前 `get_neighbors(point, point*, int&)`，不能退回快照的返回 `SimpleVector` 版本。

**Step 3: 移植方向感知 BFS**

适配快照的最短步数、同步最少转向和 `initial_dir` cache key。保留当前越界检查、固定缓冲和 out-param 邻居遍历。

验证：不传 `initial_dir` 时按快照的 `步数 * MOVE_COST + 转向数 * TURN_COST` 选择路径；传入方向时首段也计入同一转向代价。该代价允许用少量额外步数换取更少转向，与快照行为一致。

**Step 4: 移植子任务方向策略**

在当前优化版 `solve_subtask()` / `solve_subtask_by_pos()` 内适配：

- 推向排序的方向连续性。
- `h_after` 和 mobility 联合排序。
- 箱子远离目标、换向和反向惩罚。
- 快照的单调两段/三段候选，但保留当前 parent/action-pool、best-g、早停和性能插桩。

不得复制快照整段 A* 实现。

**Step 5: 移植路线评分 helper**

新增并接入：

```cpp
score_box_subtask_result(...)
score_bomb_subtask_result(...)
build_direct_bomb_push_plan(...)
```

所有 helper 只生成或评分 `Action`，不调用运动层。

**Step 6: 静态检查**

Run:

```powershell
rg -n 'SimpleVector<point> get_neighbors' Project/CODE/semantic_solver_port.*
rg -n 'BOMB_BLAST_RADIUS|COLLISION_MARGIN' Project/CODE/semantic_solver_port.h
git diff --check
```

Expected: 无返回容器版 `get_neighbors`；领域参数保持当前值。

**Step 7: Keil 构建、四项核对、更新清单并提交**

Commit: `feat(solver): 移植方向感知规划基础`

---

### Task 3: 能力簇 2 - 语义观察与识别闭包

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md`

**Step 1: 加入观察规划常量**

移入：

- `SEMANTIC_OBSERVE_GEOMETRIC_RANK_SCALE`
- `SEMANTIC_PREID_GRAPH_PERFECT_VERIFY_LIMIT`
- 快照的观察候选上限语义

`SEMANTIC_OBSERVE_BOMB_CAND_LIMIT` 作为纯规划候选上限对齐快照。不要移入 `OBSERVE_RECALIBRATE_ON_RESIDUAL_ENABLED` 或快照 margin。

**Step 2: 移植观察 helper**

新增并适配：

```cpp
find_best_observation_plan_for_target(...)
semantic_has_unverified_objects() const
semantic_find_current_observation(...)
semantic_box_verified_at(...) const
semantic_target_verified_at(...) const
semantic_find_enroute_box_observation(...)
semantic_find_enroute_observation(...)
semantic_try_phase1_enroute_observation_prefix(...)
```

路径执行必须调用当前 `execute_plan_step_by_step()`。

**Step 3: 合并闭包算法**

移植 `infer_closure_unique_semantic_slots(...)`，并把快照闭包能力合并进当前 `apply_semantic_closure_inference()`。保留当前已经验证的提前闭包入口，不恢复互斥的旧双路径。

**Step 4: 更新观察排序与重试**

适配 `find_best_observation_path()`、`plan_next_semantic_observation()` 和 `mark_semantic_observation_*()`。闭包、当前点观察、途中观察、失败重试必须共享同一 verified/failed 状态源。

**Step 5: 失败路径核对**

确认识别失败不会伪造 verified；候选耗尽会进入当前错误收口；pending recenter 仍由当前观察执行路径负责。

**Step 6: Keil 构建、四项核对、更新清单并提交**

Commit: `feat(solver): 移植语义观察与闭包规划`

---

### Task 4: 能力簇 3 - 语义滚动交织与安全公共前缀

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md`

**Step 1: 加入有界前缀常量和状态**

移入 `SEMANTIC_PREFIX_*`、`SEMANTIC_ROLL_PREID_*` 和实例状态 `phase1_recent_box_idx`。不增加永久 V1/V2 开关。

**Step 2: 移植前缀函数**

新增：

```cpp
truncate_to_first_push_segment(...)
truncate_to_common_push_prefix(...)
semantic_try_uncertain_box_prefix(...)
semantic_try_enroute_observation_prefix(...)
semantic_box_prefix_preserves_known_reachability(...)
semantic_try_interleaved_progress(...)
```

**Step 3: 扩展 PreID 调用契约**

将 `semantic_preid_run_loop()` 适配为可返回“是否执行了物理动作”和有界动作数的接口。保留当前 decision graph、SDRAM 分配、cache hash 和失败返回语义。

**Step 4: 接入当前 Phase 1 循环**

每次只执行安全公共前缀或单个不可逆 TNT 动作；执行成功后提交状态、失效缓存并回到规划入口。禁止继续消费旧计划尾部。

**Step 5: 审计动作入口**

Run:

```powershell
rg -n 'move_to_|move_by_string|turn_to_|execute_plan_step_by_step|execute_bomb_task' Project/CODE/semantic_solver_port.cpp
```

Expected: 新前缀函数没有新增底层运动旁路。

**Step 6: Keil 构建、四项核对、更新清单并提交**

Commit: `feat(solver): 接入语义滚动交织规划`

---

### Task 5: 能力簇 4 - Phase 2 两层序列前瞻

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md`

**Step 1: 加入前瞻常量**

移入 `PHASE2_SEQUENCE_LOOKAHEAD_DEPTH`，复用当前 `PHASE2_BEAM_TOPK` 和 `PHASE2_LOOKAHEAD_REMAIN_WEIGHT`。

**Step 2: 移植序列估价**

新增：

```cpp
estimate_phase2_sequence_cost(...)
estimate_phase2_after_task_cost(...)
semantic_estimate_pending_total_cost(...)
```

memo key 必须覆盖 player、active boxes、targets、walls/TNT 和 pending tasks；状态变化后不得命中旧值。

**Step 3: 强化任务选择器**

把快照的 sequence feasible、beam、`phase1_recent_box_idx` 和任务 tie-break 适配进当前 `select_phase2_box_task()`。保留当前 `decision_rank_phase2_tasks()` 和 profiling 包装。

**Step 4: 保持滚动粒度**

`execute_plan_step_by_step()` 完成一个子任务后才回到 Phase 2 外层重算。不得在每个 `MOVE` 后调用搜索。

**Step 5: Keil 构建、四项核对、更新清单并提交**

Commit: `feat(solver): 移植 Phase 2 序列前瞻`

---

### Task 6: 能力簇 5 - Semantic TNT 残余收益与观察协调

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md`

**Step 1: 加入 Semantic TNT 规划常量**

移入 `SEMANTIC_RESIDUAL_*`、`SEMANTIC_PREID_NEAR_BOMB_*` 和观察/TNT 协调阈值。保持 `BOMB_BLAST_RADIUS=0` 及当前执行语义。

**Step 2: 移植残余收益函数**

新增：

```cpp
semantic_should_defer_bomb_for_observation(...)
semantic_estimate_pending_total_cost(...)
semantic_try_residual_bomb_gain(...)
semantic_try_phase1_residual_bomb_gain(...)
```

复用 Task 2 的 TNT 路线评分和直推计划。

**Step 3: 适配 `execute_bomb_task()` 规划接口**

允许规划层在炸墙路径中发现更优观察 checkpoint，但物理部分必须保留当前：当前执行器、爆炸提交、cache invalidation、replay、错误返回和 pending 收口。

**Step 4: 接入 Phase 1/2**

观察更近或信息价值更高时优先观察；残余炸墙只有在快照收益门槛成立且当前执行可行时执行。单次执行后立即重规划。

**Step 5: 爆炸一致性检查**

Run:

```powershell
rg -n '#define BOMB_BLAST_RADIUS|collect_blast_tiles|apply_blast_to_grid|simulate_blast' Project/CODE/semantic_solver_port.*
```

Expected: 规划和执行都读取当前爆炸半径，无快照写死 3x3 循环绕过统一 helper。

**Step 6: Keil 构建、四项核对、更新清单并提交**

Commit: `feat(solver): 移植 Semantic TNT 收益规划`

---

### Task 7: 能力簇 6 - Classic 配对、delta 与炸墙前瞻

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md`

**Step 1: 加入 Classic 纯规划常量**

移入：

- `CLASSIC_BOMB_DEADLOCK_GAIN_EVAL_LIMIT`
- `CLASSIC_BOMB_UNBLOCK_EVAL_LIMIT`
- `CLASSIC_POST_PUSH_BOMB_*`
- `CLASSIC_INITIAL_ROUTE_BOMB_GAIN_*`
- `CLASSIC_BOMB_GAIN_MIN_BASE_TOTAL`

按快照最终行为处理当前 `CLASSIC_USE_FULL_LOOKAHEAD`，但不触碰执行、诊断和物理参数。

**Step 2: 移植配对可行性**

新增：

```cpp
classic_decision_pair_allowed(...)
classic_decision_pair_allowed_with_delta(...)
classic_assignment_has_finite_solution_with_delta(...)
```

让 `classic_compute_real_cost()` / `classic_compute_raw_cost()` 在昂贵 A* 前使用 decision graph 可行性过滤。

**Step 3: 强化炸墙收益评估**

适配 `classic_try_bomb_gain_unblock()`、`classic_try_path_bomb_unblock()` 和 assignment 检查，使炸墙后 delta 匹配、deadlock gain 和候选上限与快照一致。

**Step 4: 移植推箱后炸墙前瞻**

在当前 `classic_solve_greedy()` 内适配：

- initial-route optional bomb gain
- post-push bomb gain
- plain gain cooldown
- 完成目标后的 pending gain
- 首次爆炸后截断旧计划并重算箱/TNT 状态

保留当前 bool 返回、`g_classic_error_code`、`classic_exec_diag_latch*()` 和所有 `execute_plan_step_by_step()` 失败点。

**Step 5: Keil 构建、四项核对、更新清单并提交**

Commit: `feat(solver): 移植 Classic 配对与炸墙决策`

---

### Task 8: 能力簇 7 - 总流程接入与反向完整性审计

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md`

**Step 1: 对照快照 Phase 0/1/2 调用图**

逐个核对快照新增调用点是否已接入当前 `solve_impl()`：观察闭包、当前点观察、公共前缀、PreID 动作、残余 TNT、Phase 2 sequence 和 Classic 新决策。

**Step 2: 保留当前收口和 Phase 3**

当前 `solve()` 外层、`solve_impl()`、pending 异常清算、Phase 3 dock、返回结果门禁和 `g_auto_run_count` 递增条件保持当前控制结构。只把 Phase 0/1/2 决策块接入相应位置。

**Step 3: 反向清单审计**

对快照头文件、cpp 函数定义、宏和调用点做反向扫描。清单中不得剩余 `pending`；每项必须为 `ported/current-replacement/excluded` 并带证据。

**Step 4: 保护边界 diff 审计**

检查：

```powershell
git diff 6e399ae -- Project/CODE/semantic_solver_port.cpp Project/CODE/semantic_solver_port.h
rg -n 'ABS|pending_margin|handle_pose_sync|Phase 3|g_auto_run_count|classic_exec_diag' Project/CODE/semantic_solver_port.cpp
```

确认所有相关差异属于必要适配，没有快照体覆盖。

**Step 5: Keil 构建、四项核对、更新清单并提交**

Commit: `refactor(solver): 完成规划总流程接入审计`

---

### Task 9: 双 PP 编译边界、文档和板测交付

**Files:**
- Modify: `CHANGELOG.md`
- Create: `docs/plans/2026-07-11-code-fiiiiinal-solver-board-test.md`
- Modify: `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md`
- Temporarily modify and restore: `Project/CODE/motion_model.h`

**Step 1: 默认 PP=0 完整构建**

Run default Keil command and record `Program Size` plus `0 Error(s), 0 Warning(s)`。

**Step 2: 临时 PP=1 构建并恢复**

用 `apply_patch` 临时把 `PP_ENABLED` 改为 `1`，完整构建；随后用 `apply_patch` 恢复原值 `0`，再执行：

```powershell
git diff -- Project/CODE/motion_model.h
```

Expected: 无差异。

**Step 3: 写六组合板测清单**

覆盖：

- Classic x step-by-step / Pure Pursuit
- Semantic x step-by-step / Pure Pursuit
- Bomb x step-by-step / Pure Pursuit
- map 1/2/8 与快照轨迹关键决策点
- 基线 map 2/3/4
- 新问题 map 6/7/8
- 执行失败、pending flush 失败和返航失败门禁

从当前 `solver_debug.cpp` 核实准确 shell 命令，不凭记忆编写。

**Step 4: 更新 CHANGELOG 和最终清单**

顶插迁移里程碑，写明：算法范围、保护边界、构建结果、内存变化和仍需用户板测的项目。

**Step 5: 最终静态检查**

Run:

```powershell
git diff --check
git status --short
rg -n 'BOMB_BLAST_RADIUS|OBSERVE_COLLISION_MARGIN_GRID|PUSH_NORMAL_COLLISION_MARGIN_GRID|REPOSITION_LEAVE_COLLISION_MARGIN_GRID|PUSH_DELIVER_COLLISION_MARGIN_GRID' Project/CODE/semantic_solver_port.h
```

Expected: 参数为当前值，只有计划内文档和算法差异。

**Step 6: 提交**

Commit: `docs: 记录求解器迁移验证与板测矩阵`

**Step 7: 确认工作树干净**

Run: `git status --short --branch`

Expected: 仅分支信息，无未提交文件。
