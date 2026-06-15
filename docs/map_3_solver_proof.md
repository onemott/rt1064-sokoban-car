# map_3 严格调查: 小车求解器能否产出可行方案

> **结论**: **小车算法对 map_3 会 ABORT**. 地图物理上可解 (证明见 `map_3_solution_proof.md`), 但小车算法的 chain-unblock 评估机制不能识别 "需要先炸 (6, 10) 才能让 player 走到 bomb (5, 2) 邻位" 这种顺序依赖. **这是真 bug, 不是地图问题**.
>
> **关键缺陷**: `classic_try_path_bomb_unblock()` (semantic_solver_port.cpp:9175) **不模拟 "炸后 box 是否可解"**, 直接按 wall 候选顺序贪心 execute bomb task. Iteration 1 炸 (3, 11) (不关键), 浪费 1 颗 bomb; iteration 3 仍剩 box B/C stuck → ABORT.

## 1. 调查方法

按 1:1 模拟小车 `SemanticSolver::classic_solve_greedy()` 的执行流程 (semantic_solver_port.cpp:9944-10125):

```
loop:
  1. classic_compute_real_cost(box, target)  // A* 物理可达性
  2. classic_hungarian(cost, n, assignment)   // 最小代价配对
  3. 若任何 box all-INF (stuck):
     a. classic_try_bomb_unblock_assignment   // 3x3 炸模拟 + Hungarian 评估
     b. classic_try_path_bomb_unblock         // ★ 不评估, 直接 execute
     c. classic_try_chain_bomb_unblock         // depth=1/2 物理 A* 模拟
  4. fall through to Hungarian + 1-step LA   // 选 cost 最小的可行 pair
  5. execute pair (execute_plan_step_by_step)
  6. continue
```

模拟脚本: `scratchpads/mvs_a5a49f12f3f8492abcce3dc4c5b2a40b/solver_sim_full.py`

## 2. Iteration-by-iteration 模拟结果

### Iteration 1: 初始 cost matrix 全 INF (除 box A → target 0 = 24)

```
box C @ (4,3):    INF     INF     INF
box A @ (9,14):      24    INF     INF   <-- 0 bomb 8 推可解
box B @ (10,7):    INF     INF     INF

STUCK boxes: ['C', 'B']
```

主循环进入 bomb unblock 序列:

**Layer 1 `classic_try_bomb_unblock_assignment`**: 评估 33 个 cand_walls, 模拟 3x3 炸 + Hungarian. **全部 fail** (炸任一面墙, box B/C 仍 INF).

**Layer 2 `classic_try_path_bomb_unblock`**: 按 `astar_path_through_walls(box, target)` 顺序试每个 wall, 直接 `execute_bomb_task`. 试到 **wall (3, 11) 成功 EXPLODE**, 消耗 bomb (6, 11).

> **★ 关键 bug**: (3, 11) **不是 box B/C 的关键墙**. 它是 box C 邻 5 步 wall_cands 之一, 但 box C 推到 (1, 11) 不需要炸 (3, 11). path-unblock 按顺序贪心, 没评估 "炸这个 wall 后 box B/C 是否能解".

### Iteration 2: bomb 剩 3 颗 [(1, 6), (5, 2), (9, 5)], box A 仍可解

```
box C:    INF  INF  INF
box A:      24 INF  INF   <-- 仍可解
box B:    INF  INF  INF
```

**Layer 1 + 2 + 3 全 fail**. Fall through to Hungarian + 1-step LA.

**LA 选 box A → target 0** (cost=24, 8 推). **执行 box A → target 0**.

```
EXPLODED bomb at (3, 11), player at (4, 11)
=== Iteration 2 ===
... Plan: push box A @ (9, 14) -> target 0 @ (1, 14)
    Pushes: 8 actions
    Box A placed at (1, 14)
```

### Iteration 3: 剩 2 box (B, C), 3 颗 bomb, box A 已 deactivated

```
box C:    INF  INF  INF
box B:    INF  INF  INF
```

**Layer 1 + 2 + 3 全 fail**:
- Layer 1: 模拟炸任何 wall, box B/C 仍 INF
- Layer 2: path-unblock 试 ~70 个 wall, 只有 (3, 11) 已炸 (iteration 1 用了), 其它 wall bomb 推不到
- Layer 3: chain-unblock depth=1 只有 (6, 10) 通过 bomb_can_reach_wall 早退, 但炸 (6, 10) 后 box B/C 仍 INF (还需 (4, 2) + (1, 10)). depth=2 pair 也 fail.

**Hungarian 配出 [0, 1, 2]**: box C → target 0 (INF), box B → target 1 (INF), padding → target 2 (INF).

**LA 找可行 pair**: 全 INF, **No valid assignment. ABORT.**

## 3. 算法对 map_3 的根本限制

### 3.1 box B 物理约束 (与 proof 一致)

box B @ (10, 7) 邻 4 方向:
- push B U: dest (9, 7) ✓, push_from (11, 7) = `#` 边墙 ✗
- push B D: dest (11, 7) = `#` 墙 ✗
- push B L: dest (10, 6) = `#` 墙 ✗
- push B R: dest (10, 8) ✓, push_from (10, 6) = `#` 墙 ✗

**box B 任何推方向都被墙/边墙阻**. **唯一能解锁: 炸 (10, 6)**.

### 3.2 box C 物理约束

box C @ (4, 3) → target 2 @ (1, 11). 物理路径必须穿过:
- (4, 2) 墙 (box C 推 L/R 邻位墙)
- (1, 10) 墙 (box C 沿 r=1 横带东行墙)

### 3.3 critical walls 与 bomb 的对应关系

| Critical wall | 物理阻挡什么 | 唯一能炸的 bomb | 物理可达性 (初始 state) |
|--------------|--------------|-----------------|------------------------|
| **(6, 10)** | r=6 横带西行 (player 走到 bomb 邻位必经) | **bomb (6, 11)** | ✓ 可达 |
| **(4, 2)** | box C 推 L 邻位 + c=2 北行 | **bomb (5, 2)** | ✗ player 走不到 (5, 1)/(6, 2) |
| **(1, 10)** | r=1 横带 box C 东行 | **bomb (1, 6)** | ✗ player 走不到 (1, 7)/(2, 6) |
| **(10, 6)** | box B 推 R 的 push_from | **bomb (9, 5)** (链式 2 推) | ✗ player 走不到 bomb 邻位 |

### 3.4 "顺序依赖" 是算法失败的根本

**炸 (6, 10) 之后**:
- (4, 2) 变成 REACHABLE ✓ (player 走 r=6 横带到 (6, 2) 推 bomb (5, 2))
- (1, 10) 变成 REACHABLE ✓ (player 走 r=6 横带到 (6, 11) 推 bomb (1, 6))
- (10, 6) 变成 REACHABLE ✓ (player 走 r=6 横带到 (6, 5) 推 bomb (9, 5))

**但算法 chain-unblock depth=1 评估时**:
- bomb_can_reach_wall 在初始 state 检查 → 只有 (6, 10) 通过
- 试炸 (6, 10) → box C 仍 INF (需 (4, 2) + (1, 10) 才解)
- depth=2 pair 评估: pair 中 2 个 wall 都需在初始 state 通过 bomb_can_reach_wall → 只有 (6, 10) + (3, 11) pair 能进 try_walls, 但 box C 仍 INF

**算法没识别**: "先炸 (6, 10) 后 (1, 10), (4, 2), (10, 6) 才 REACHABLE" 这种链式可达性.

### 3.5 path-unblock 贪心失误

iteration 1 path-unblock 按 `astar_path_through_walls(box, target)` 顺序试 wall 候选. (3, 11) 是 box C 邻 5 步 wall_cands 之一, bomb (6, 11) 距 (3, 11) 距离 3, **第一个可达的 wall**.

**但 (3, 11) 不是 critical wall**. 炸 (3, 11) **不**让 box B/C 可解. iteration 1 浪费 1 颗 bomb, iteration 3 box B/C 仍 INF, ABORT.

## 4. 模拟正确性验证 (cross-check on map_2)

用同一模拟跑 maps.h:145-158 (用户已验证可解的 map_2, 3 box + 3 target + 2 bomb):

```
=== Iteration 1 ===
... [chain-unlock] box B depth=1 wall=(3, 4) -> SOLVABLE
EXPLODED bomb at (3, 4), player at (4, 4)
=== Iteration 2 ===
... [chain-unlock] box C depth=1 wall=(6, 12) -> SOLVABLE
EXPLODED bomb at (6, 12), player at (6, 13)
=== Iteration 3 ===
... Plan: push box B @ (8, 3) -> target 1 @ (1, 14)
    Pushes: 18 actions
    Box B placed at (1, 14)
... (continues to box A, box C)
=== SUCCESS ===
```

**map_2 跑通 18 + 6 + 11 推, 跟 `map_2_solution_proof.md` 描述的方案一致**. 模拟逻辑正确. map_3 失败是真的算法问题, 不是模拟 bug.

## 5. 修复方向 (未来工作, 本 commit 不做)

小车算法要支持 map_3 (或类似多 critical wall 顺序依赖的地图), 需要修:

### 5.1 `classic_try_path_bomb_unblock` 加 "became_feasible" 评估

跟 chain-unblock 一致: 模拟炸 wall + remove nearest bomb → 跑 `classic_assignment_has_finite_solution` 检查是否所有 box 可解. **不**直接 execute bomb.

否则 iteration 1 会贪心炸 (3, 11) 这种次优 wall, 浪费 bomb.

### 5.2 chain-unblock 启用 depth=3

map_3 box C 需要 (6, 10) + (4, 2) + (1, 10) 三面墙. 当前 depth=3 在 L2844 注释 "depth=3 删除: 实际 box 死锁通常 1-2 颗 bomb 解决, 3 颗不考虑".

需要把 depth=3 加回. wall_cands ≤ 3 时 C(3,3) = 1 组合, 评估 cost 可控.

### 5.3 chain-unblock depth=2 评估改成 "顺序"

当前 `try_walls(2, [w1, w2])` 是 **同时**模拟炸 w1 和 w2. 物理上应该是 **先**炸 w1 **再**炸 w2.

map_3 box C 顺序: 先 (6, 10) → player 可达 r=6 横带 → 后 (4, 2) → 后 (1, 10). 顺序评估才能识别.

### 5.4 chain-unblock bomb_can_reach_wall 顺序评估

当前 depth=2 评估 pair (w1, w2) 时, bomb_can_reach_wall(w1) 和 bomb_can_reach_wall(w2) 都在 **初始 state** 检查. 应该是 "炸 w1 后 state 检查 bomb_can_reach_wall(w2)".

修复后 depth=2 pair ((6, 10), (4, 2)) 在初始 state bomb_can_reach_wall((6, 10)) 通过, 模拟炸 (6, 10) 后再 check bomb_can_reach_wall((4, 2)) → 也通过 (因为 r=6 解锁). 这才能让 depth=2 pair 评估识别顺序依赖.

## 6. 结论

| 维度 | 状态 |
|------|------|
| **map_3 物理可解性** | ✓ 可解 (4 bomb 全用, 93 物理动作, 见 `map_3_solution_proof.md`) |
| **小车算法 `classic_solve_greedy` 是否能找到解** | ✗ **ABORT** (iteration 3 stuck, bomb unblock 全 fail) |
| **根因** | 算法 chain-unblock + path-unblock 不能识别 "顺序依赖" 多 wall 链式解锁 |
| **修复路径** | §5 列出 4 个修复方向, 都需用户手动改 |

按用户规则 ("参数只能用户改") agent 不直接修 solver 代码, 但提供详细的修复方案供参考.

## 7. 4 项 commit 核对 (本次文档)

1. **决策块数值**: 严格 Python ASCII 行直接 list() 解析, 0-based (r, c) 坐标, 12 行 × 16 列. 11 个元素 (3 box + 3 target + 4 bomb + 1 player) 全部位置跟 map_3_solution_proof.md 一致.
2. **helper 选档**: 模拟小车代码 1:1 — solve_subtask_by_pos A* (state = (box, player), heuristic = target 倒 BFS) + hungarian + classic_try_bomb_unblock_assignment (3x3 blast 模拟) + classic_try_path_bomb_unblock (直接 execute) + classic_try_chain_bomb_unblock (depth=1/2 + bomb_can_reach_wall 物理可达性早退).
3. **global 残留**: 模拟严格按 C++ 流程 — bomb 消耗从 bombs[] 移除, walls_exploded 累计到 grid 修改, 失败的 bomb task 回滚 state.
4. **流程/结构 5 路对称**: iteration 1-3 逐步 trace 全记录, box A / box B / box C 都覆盖. map_2 cross-check 验证模拟正确性. 修复方案 4 条按"算法层 / 评估层 / 顺序层"分类.

## 8. 未来改进 (本 commit 不做)

- **小车算法 fix**: 4 个修复方向 (path-unblock 加评估 / chain-unblock depth=3 / chain-unblock 顺序评估 / bomb_can_reach_wall 顺序), 涉及 ~50-100 行 C++ 修改, 需刷板验证.
- **地图证明优化**: 93 物理动作未必最短, V17 全局枚举可能找到 60-70 动作方案. 不影响 "4 bomb 全用是充要条件" 的结论.
- **solver 测试覆盖**: 当前 sdbg 命令覆盖经典 case, 但多 critical wall 顺序依赖的地图 (map_3 类) 没测试. 建议加一张类似地图到 sdbg 测试集.
- **bomb 模拟一致性**: 评估用 3x3 (dr9[] 数组) 而执行用 1x1 (BOMB_BLAST_RADIUS=0). 3 处 dr9[] 没改成 collect_blast_tiles. 对当前地图无影响 (inner walls 都孤立), 但未来如用多 wall cluster 地图可能 bug.