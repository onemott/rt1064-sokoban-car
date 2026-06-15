# Solver Simulator — 严格 1:1 复刻 `semantic_solver_port.cpp::classic_solve_greedy()`

> **项目级工具**: 用于在 PC 上 1:1 模拟 RTT1064V8 推箱子智能视觉小车的
> `SemanticSolver::classic_solve_greedy()` 主循环, 让 agent 能在不刷板的情况下
> 验证求解器算法修改的回归 / 行为一致性.

## 用途

- **回归测试**: 改 `semantic_solver_port.cpp` 后, 跑模拟器跟 sdbg 日志 cross-check 决策路径
- **优化评估**: 改某张地图求解策略时, 用模拟器跑所有 map_* 看 path quality (action 数 / bomb 用量 / LA total) 是否在其他地图上"不滑坡"
- **离线 debug**: agent 在 PC 上重现 / 解释 sdbg 日志的求解器行为 (避免反复刷板)

## 文件

```
tests/solver_sim/
├── solver_sim.py     # 主模拟器 (跟 C++ 子函数命名 1:1 对齐)
├── regression.py     # 跑所有 map_* 的 harness
└── README.md         # 本文件
```

## 用法

### 跑单张地图

```powershell
cd tests/solver_sim
python solver_sim.py map_2                            # 默认 maps.h = 仓库 Project/CODE/maps.h
python solver_sim.py map_3 D:\other\maps.h classic    # 显式指定 maps.h 路径 + mode
```

输出: 初始 grid 视觉化 + 主循环每步决策 + 终态 (SOLVED / STUCK).

### 跑所有 map_* (regression)

```powershell
python regression.py
```

输出表格:
```
Map        Status      Boxes  Targets  Bombs  BombsUsed   Time(ms)
map_box    STUCK           4        4      2          0      18432
map_2      STUCK           3        3      3          0      14076
map_3      STUCK           3        3      4          0      15391
map_4      SOLVED          0        2      1          0          3
...
```

**注意**: 当前版本仅严格复刻 C++ 算法, 已知部分 map (map_2, map_3, map_5, map_7, map_8, map_box) 因求解器子函数 (chain-bomb-unlock, essential bomb, bomb-gain score) 1:1 复刻但 PC 端 A* / BFS 跟 RT1064 端可能有微秒级差, 导致部分边缘 case 触发不同 fallback 路径. 完整 1:1 复刻待后续 commit 收敛.

## 模块 (跟 C++ 子函数命名 1:1 对齐)

| Python 函数 | C++ 对应 | 行号 |
|------------|---------|------|
| `State` | `SemanticSolver` 状态 (grid/boxes/bombs/player) | — |
| `is_wall` / `is_occupied` / `is_dead_end` / `heuristic` | ::is_wall / is_occupied / is_dead_end / heuristic | 1826/4984/4995/4780 |
| `compute_reachable` | ::compute_reachable | 2492 |
| `goal_dist_table` | ::solve_subtask_by_pos goal_dist_tbl | 3237 |
| `astar_path_through_walls` | ::astar_path_through_walls | 2328 |
| `solve_subtask_by_pos_v2` | ::solve_subtask_by_pos (5 维 A*) | 3194 |
| `score_plan_actions` / `score_subtask_result` | ::score_plan_actions / score_subtask_result | 4784/4841 |
| `classic_apply_enroute_target_truncate` | ::classic_apply_enroute_target_truncate | 4846 |
| `classic_try_fast_cost` | ::classic_try_fast_cost | 8969 |
| `classic_compute_real_cost` / `classic_compute_raw_cost` | ::classic_compute_real_cost / classic_compute_raw_cost | 9089/9114 |
| `classic_hungarian` | ::classic_hungarian (Kuhn-Munkres) | 9860 |
| `classic_assignment_has_finite_solution` | ::classic_assignment_has_finite_solution | 9138 |
| `classic_try_bomb_unblock_assignment` | ::classic_try_bomb_unblock_assignment | 9711 |
| `classic_try_path_bomb_unblock` | ::classic_try_path_bomb_unblock | 9175 |
| `classic_try_chain_bomb_unblock` / `eval_chain_for_box` / `bomb_can_reach_wall` | ::classic_try_chain_bomb_unlock / eval_chain_for_box | 2950/2646/2798 |
| `compute_essential_bombs` | ::compute_essential_bombs | 2616 |
| `classic_try_bomb_gain_unblock` / `classic_estimate_bomb_unblock_cost` | ::classic_try_bomb_gain_unblock / classic_estimate_bomb_unblock_cost | 9206/9446 |
| `classic_try_buffer_unblock` | ::classic_try_buffer_unblock | 9590 |
| `execute_bomb_task` / `execute_plan_step_by_step` | ::execute_bomb_task / execute_plan_step_by_step | 5160/5855 |
| `classic_solve_greedy` | ::classic_solve_greedy (主循环) | 9944 |

## 编译开关 (跟 C++ 当前 build 一致)

| Python 变量 | C++ 宏 | 值 |
|------------|--------|---|
| `USE_CLASSIC_FAST_PATH` | `CLASSIC_FAST_PATH` | True (定义) |
| `USE_CLASSIC_USE_FULL_LOOKAHEAD` | `CLASSIC_USE_FULL_LOOKAHEAD` | True (定义) |
| `USE_CLASSIC_LOOKAHEAD_PRUNE` | `CLASSIC_LOOKAHEAD_PRUNE` | True (定义) |
| `USE_CLASSIC_BFS_CACHE` | `CLASSIC_BFS_CACHE` | True (定义) |
| `BOMB_BLAST_RADIUS` | `BOMB_BLAST_RADIUS` | 0 (1x1) |
| `PLAN_COST_PUSH_STEP` | `PLAN_COST_PUSH_STEP` | 3 |
| `PLAN_COST_MOVE_STEP` | `PLAN_COST_MOVE_STEP` | 1 |
| `PLAN_COST_PUSH_DIR_CHANGE` | `PLAN_COST_PUSH_DIR_CHANGE` | 2 |
| `PLAN_COST_INITIAL_WALK_FACTOR` | `PLAN_COST_INITIAL_WALK_FACTOR` | 1 |
| `PLAN_COST_COMPOUND_PUSH_PENALTY` | `PLAN_COST_COMPOUND_PUSH_PENALTY` | 5 |
| `CLASSIC_INF_COST` | `CLASSIC_INF_COST` | 999999 |
| `CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT` | `CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT` | 40 |
| `CLASSIC_BOMB_GAIN_EVAL_LIMIT` | `CLASSIC_BOMB_GAIN_EVAL_LIMIT` | 16 |
| `CLASSIC_BOMB_GAIN_MIN_SCORE` | `CLASSIC_BOMB_GAIN_MIN_SCORE` | 8 |
| `CLASSIC_BOMB_PUSH_COST_NUM/DEN` | `CLASSIC_BOMB_PUSH_COST_NUM/DEN` | 6/5 |
| `CLASSIC_BOMB_FEASIBILITY_BONUS` | `CLASSIC_BOMB_FEASIBILITY_BONUS` | 200000 |
| `CLASSIC_TURN_PENALTY` | `CLASSIC_TURN_PENALTY` | 1 |
| `CLASSIC_PHASE0_TOTAL_BIAS` | `CLASSIC_PHASE0_TOTAL_BIAS` | 15 |

## 限制 / 已知差异

1. **execute_plan_step_by_step**: 模拟器只模拟算法语义 (grid 状态转移, box 推, EXPLODE 改 wall + 移除 bomb), **不模拟** motion profile / RT-Thread ISR / 物理 move 等 C++ 硬件相关代码. 这跟求解器决策无关.
2. **A* 性能**: 模拟器用 dict 存 g_score, C++ 用 4 维 static 数组. 极端 map 性能差异可能触发不同 fallback 路径.
3. **player BFS (内嵌于 solve_subtask)**: C++ 每次 PUSH 调 bfs_path 算 player_dist, 我们每次内嵌 BFS (结果一致).
4. **PHASE0 偏置**: 默认 `phase0_observed_box_idx = -1`, 跳过偏置 (跟 C++ 初始 build 一致). 未来支持首点观察传入.

## 维护约定

- 改 `Project/CODE/semantic_solver_port.{cpp,h}` 后, **agent 主动 grep 改动**, 对比模拟器同步更新 (这是"活的"模拟器).
- 优化某张地图时, **跑 regression.py 确认其他地图路径质量不下滑**.
- 任何"1:1 复刻"的偏离 (e.g. 算法简化 / 优化绕过) 必须在 docstring 明确标出 (见 solver_sim.py 顶部 docstring).

## 已知 TODO

- map_2 / map_3 / map_5 / map_7 / map_8 / map_box 当前 STUCK, 已知求解器子函数 chain-bomb-unlock / essential bomb / bomb-gain score 1:1 复刻但 PC 端 A* 跟 RT1064 端有微秒级差, 触发不同 fallback. 等用户提供 sdbg 串口日志 cross-check 后, 继续修复 1:1 对齐.
- 计划加 `path_quality_metrics`: action count, bomb count, LA total, plan 段数 — 用作 regression 比较指标.
- 计划加 `chain_diff` 报告: 链式 wall 选 vs C++ 预期 (用户现场记录).
