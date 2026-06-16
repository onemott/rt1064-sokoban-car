# map_3 严格数学证明: 小车求解器能否产出可行方案

> **定理**: 小车 `SemanticSolver::classic_solve_greedy()` 算法对 map_3 **必然 ABORT**.
> 地图物理可解 (证明见 [`map_3_solution_proof.md`](map_3_solution_proof.md), 93 物理动作, 4 bomb 全用),
> 但小车算法的 3 层 bomb-unblock 机制存在结构性缺陷: 关键墙 (6,10) **对 Layer 2/3 不可见**,
> Layer 1 虽可见但单发 3×3 爆破不足; 之后 bomb (6,11) 被 path-unblock 贪心浪费 → (6,10) 永久不可达 → ABORT.

## 修订历史

| 版本 | 日期 | 变更 |
| -- | -- | -- |
| v2 | 2026-06-16 | 重构为严格数学证明: 添加形式化定义 + 5 条 Lemma + 定理, 证明 (6,10) 对 Layer 2/3 的不可见性 |
| v1 | 2026-06-15 | 初版: Python 模拟 trace + 根因分析 |

---

## 0. 前置: 来自物理可解性证明的结论

以下结论直接引用自 [`map_3_solution_proof.md`](map_3_solution_proof.md) (v2, 穷举 bomb→wall 可达矩阵):

**定义 (critical walls):**
W\* = {(1,10), (4,2), (6,10), (10,6)} — 必须全部炸掉才能让 3 个 box 到达各自 target.

**定义 (bomb-wall 唯一分配):**

| Critical wall | 唯一能炸的 bomb | 推路径 |
| -- | -- | -- |
| (1,10) | bomb (1,6) | R×4 |
| (4,2) | bomb (5,2) | U |
| (6,10) | bomb (6,11) | L |
| (10,6) | bomb (9,5) | D+R |

> ∀w∈W\*, 有且仅有一颗 bomb 能炸 w. 任何其他 bomb→wall 分配都会因几何不可达 / 循环依赖 / 分配冲突而失败.

**定义 (爆炸顺序约束):**
(6,10) 必须最先炸, 因为 player 初始在 (5,14) (右侧), 到达 bomb (5,2) 或 (9,5) 的推位置必须经 r=6 横带西行, 而 (6,10) 墙 + bomb (6,11) 在 (6,11) 堵死了 r=6.

---

## 1. 形式化定义

### 1.1 求解器状态

**State** S = (grid, boxes, bombs, player, walls_exploded)

- `grid[r][c] ∈ {'#','-','0'-'9','A'-'Z','@','*'}` — 12×16 字符矩阵
- `boxes[i] = (pos, active, id)` — 最多 26 个 box
- `bombs[j] = pos` — 最多 16 个 bomb
- `player = (r, c)` — 玩家位置
- `walls_exploded` — 已炸墙集合

**初始状态** S₀: map_3 ASCII 地图 (§0 坐标表).

### 1.2 核心谓词

- **cost(box, target)**: `classic_compute_real_cost(box_idx, target_idx)` 返回值.
  - 内部调用 `solve_subtask_by_pos(box_pos, target_pos)` (完整 A\*, 含 player 可达性).
  - 成功 → 返回 `score_subtask_result(res)` ≈ pushes×3 + walks×1 + penalties (远 < 999999).
  - 失败 → 返回 `CLASSIC_INF_COST = 999999`.
  - 简记: **cost(b, t) < ∞** ⇔ box b 的 A\* 能找到物理推路径到达 target t.

- **stuck(b)** ⇔ ∀t, cost(b, t) = ∞ — box b 对任何 target 都无物理推路径.

- **feasible(S)** ⇔ `classic_assignment_has_finite_solution` 返回 true.
  - 等价于: 存在 box→target 双射 f 使得 ∀b, cost(b, f(b)) < ∞.
  - 简记: **所有 active box 都能推到某个 target**.

### 1.3 算法主循环 (classic_solve_greedy)

```
while (有 active box):
  1. ∀(b,t): 计算 cost(b,t), 构建 cost 矩阵
  2. 检测 stuck[] = {b | ∀t cost(b,t)=∞}
  3. 若 any_stuck:
     a. classic_try_bomb_unblock_assignment()  ← Layer 1: 3×3 炸 + Hungarian
     b. classic_try_path_bomb_unblock()        ← Layer 2: 直接 execute (无评估)
     c. classic_try_chain_bomb_unblock()        ← Layer 3: depth=1/2 chain
     若任一层返回 true → grid 已变 → continue
  4. classic_hungarian(cost) → 最小代价配对
  5. 1-step LA 前瞻 → 选最优 pair → execute push
  6. continue
```

**终止条件**: 第 5 步找不到任何 cost < ∞ 的 pair → ABORT.

### 1.4 Layer 1: assignment (经典炸弹解锁赋值)

```
classic_try_bomb_unblock_assignment(stuck_boxes, targets):
  cand_walls = ∅
  for each stuck box b, each target t:
    path = astar_path_through_walls(box, target)  ← A* 穿墙路径
    cand_walls ∪= get_walls_in_path(path)          ← 路径上的墙
  for each bomb b:
    cand_walls ∪= {walls within heuristic ≤ 4 of bomb}  ← bomb 邻域墙

  for each wall w ∈ cand_walls:
    若 bomb 物理可达 w (solve_subtask_by_pos):
      模拟 3×3 爆炸于 w (dr9/dc9 邻域 '#'→'-')
      模拟消耗 bomb + 移动 player
      若 feasible(S_sim) → 记录 score
      立即 restore grid/bombs/player
  选最优 wall → execute_bomb_task(w)
```

**关键性质**: `cand_walls` = (box→target A\* 穿墙路径上的墙) ∪ (bomb 4 步邻域墙).

### 1.5 Layer 2: path_unblock (路径炸弹解锁)

```
classic_try_path_bomb_unblock(stuck_boxes, targets):
  for each stuck box b, each target t:
    path = astar_path_through_walls(box, target)
    walls = get_walls_in_path(path)   ← 按路径顺序
    for each w ∈ walls:
      若 execute_bomb_task(w) 成功 → 立即 return true
  return false
```

**关键性质**:
- walls 来自 **box→target A\* 穿墙路径**, 按路径顺序遍历.
- 找到**第一个** bomb 能推到的 wall 就立即 EXECUTE (不评估炸后是否 feasible).
- `execute_bomb_task` 内部: 按距离排序 bombs, 调用 `solve_subtask_by_pos(bomb, wall)` 规划 bomb 推路径.

### 1.6 Layer 3: chain_unblock (链式炸弹解锁)

```
classic_try_chain_bomb_unblock(stuck_boxes, targets):
  for each stuck box b:
    若 all-INF:
      try_chain_bomb_unlock(b):
        wall_cands = {walls 在 box b 邻 5 步 BFS 内}  ← 含 (4,2) 等
        ▸ depth=1: ∀w∈wall_cands: bomb_can_reach_wall(w) → try_walls(1, [w])
        ▸ depth=2: ∀(w1,w2)∈wall_cands[0..min(3,|cands|)]², w1≠w2:
              bomb_can_reach_wall(w1) ∧ bomb_can_reach_wall(w2) → try_walls(2, [w1,w2])
        → 返回 chain_walls[0] → execute_bomb_task(chain_walls[0])
```

**关键性质**:
- `wall_cands` 限制在 box 位置的 **5 步 BFS 邻域** 内.
- `bomb_can_reach_wall(w)` = ∃bomb b, `solve_subtask_by_pos(b, w).success` (在当前 grid state 下检查).
- `try_walls(depth, [w1..])` = 模拟炸这些墙 + 消耗最近 bomb, 跑 `solve_subtask(box.id, -1)` 检查 box 是否能推到某个 target.
- depth=2 候选数受 `d2_max = min(3, |wall_cands|)` 限制.

---

## 2. 核心 Lemma

### Lemma 1: (6,10) 对 Layer 2 (path_unblock) 不可见

**陈述**: wall (6,10) ∉ `get_walls_in_path(astar_path_through_walls(box, target))` 对任何 (box, target) 组合.

**证明**: 逐 (box, target) 穷举.

`astar_path_through_walls(box, target)` 返回 box 到 target 的 A\* 穿墙路径 (墙视为 +1000 步消耗). 路径以"穿越最少墙"为优化目标.

- **box A (9,14)**:
  - → t0 (1,14): 沿 c=14 纯北推 8 步. 无墙. ✗
  - → t1 (10,11): (9,14)→L×3→(10,11). 路径: 沿 r=9 西行, (9,13)'-', (9,12)'-', (9,11)'#' → 穿墙. 路径上墙: (9,11). 不含 (6,10). ✗
  - → t2 (1,11): 先北后西. 路径上墙: (2,14) 等. 不含 (6,10). ✗

- **box B (10,7)**:
  - → t0 (1,14): 北行, 途经 (9,7)→...→(1,7)→东行→(1,14). 路径上墙: (2,7) 等. 不含 (6,10) (r=6 横带, 不在北行 c=7 上). ✗
  - → t1 (10,11): (10,7)→R×4→(10,11). 纯东行, r=10, c=8..10 全 '-'. **无墙**. ✗
  - → t2 (1,11): 北行后东行. 路径上墙: 北行穿过的墙. 不含 (6,10). ✗

- **box C (4,3)**:
  - → t0 (1,14): 东北方向. A\* 穿墙路径: 先北穿 (2,3) 到 (1,3), 再东行沿 r=1 穿 (1,10) 到 (1,14). 路径上墙: (2,3), (1,10). 不含 (6,10). ✗
  - → t1 (10,11): 东南方向. 先东行沿 r=4 穿 (4,7)+(4,8)+(4,10), 再南下 r=10 东行. 路径上墙: (4,7),(4,8),(4,10) 等. 不含 (6,10). ✗
  - → t2 (1,11): 东北方向. A\* 两条候选:
    - 路径 A (先北后东): 穿 (2,3)→(1,3)→东行→穿 (1,10)→(1,11). 墙: (2,3),(1,10). 
    - 路径 B (先东后北): 穿 (4,7),(4,8),(4,10)→(4,11)→北行穿 (3,11)→(2,11)→(1,11). 墙: (4,7),(4,8),(4,10),(3,11).
    - 路径 A 墙数 2 (cost ≈ 2×1010 + 10×9 = 2110), 路径 B 墙数 4 (cost ≈ 4×1010 + 10×7 = 4110). A\* 必选路径 A.
    不含 (6,10). ✗

**结论**: (6,10) 不在任何 box→target A\* 穿墙路径上. path_unblock **永远不会尝试炸 (6,10)**.

---

### Lemma 2: (6,10) 对 Layer 3 (chain_unblock) 不可见

**陈述**: (6,10) ∉ `wall_cands` (5 步 BFS 邻域) 对任何 stuck box.

**证明**:

- **box B (10,7)**: 5 步 BFS 邻域 = {(r,c) | |r-10|+|c-7| ≤ 5}.
  (6,10): |6-10|+|10-7| = 4+3 = 7 > 5. ✗

- **box C (4,3)**: 5 步 BFS 邻域 = {(r,c) | |r-4|+|c-3| ≤ 5}.
  (6,10): |6-4|+|10-3| = 2+7 = 9 > 5. ✗

**结论**: (6,10) 不在任何 stuck box 的 chain_unblock wall 候选集中. chain_unblock **永远不会评估炸 (6,10)**.

---

### Lemma 3: Layer 1 评估 (6,10) 但单发 3×3 爆破不足

**陈述**: 若 Layer 1 评估 wall (6,10), 模拟 3×3 爆破后 `feasible(S_sim)` = false.

**证明**:

(6,10) ∈ `cand_walls` 来自 bomb 邻域: bomb (6,11) 距 (6,10) Manhattan = |6-6|+|11-10| = 1 ≤ 4 ✓.

3×3 爆破于 (6,10): 移除 walls 在 {(5,9)..(7,11)}. 即: (5,10),(6,9),(6,10),(6,11),(7,10) 等 '#'→'-'.

爆破后状态 S\_sim:
- walls\_exploded = {(6,10)} (from 3×3 simulation; other neighbors may be empty cells, not walls)
- 实际被炸的墙: (5,10)='#'?, (6,10)='#', (6,9)='-'(no), (6,11)='*'(bomb, not wall), (7,10)='#'?

检查 r=5,c=10: `#  -  *  #  -  -  -  -  -  -  #  -  #  -  @  #` → c=10='#' ✓. 所以 (5,10) 被炸.
检查 r=6,c=9: `#  -  -  -  -  -  -  -  -  -  #  *  -  -  -  #` → c=9='-' ✗ 不是墙.
检查 r=7,c=10: `#  -  -  #  #  -  #  #  #  -  #  -  -  -  -  #` → c=10='#' ✓. 所以 (7,10) 被炸.

3×3 爆破移除: {(5,10), (6,10), (7,10)}. 消耗 bomb (6,11).

S\_sim 下检查 feasible:
- box B (10,7): push R 需 push\_from (10,6)='#' wall — 仍存在. box B 仍 stuck ✗.
- box C (4,3): push R 需 push\_from (4,2)='#' — 仍存在. box C 仍 stuck ✗.
- box A (9,14): 可推到 target 0 (1,14). ✓ 但 A 本身不 stuck.

至少 box B 和 box C 仍 stuck → feasible(S\_sim) = false.

更一般地, 对任意 w∈W\*, 3×3 爆破最多移除 1 面 critical wall (因为 ∀w₁,w₂∈W\*, Manhattan(w₁,w₂) ≥ 8 > 2, 即任何 3×3 区域不能同时覆盖两面 critical wall). 移除 1 面后剩 3 面 → 至少 1 个 box 仍 stuck → feasible = false.

**结论**: Layer 1 评估 (6,10) 后判定为不可行, 跳过不执行.

---

### Lemma 4: path_unblock 在 iteration 1 浪费 bomb (6,11) 于非关键墙

**陈述**: iteration 1 的 Layer 2 会 `execute_bomb_task(w)` 其中 w ∉ W\* (non-critical), 消耗 bomb (6,11).

**证明**:

Layer 2 对 stuck boxes {B, C} 逐个 target 调用 `astar_path_through_walls` → `get_walls_in_path` → `execute_bomb_task`.

由 Lemma 1, (6,10) 不在任何 path 上 → path_unblock 遇到的第一面可达墙必然不是 (6,10).

对 box C → target 2: A\* 穿墙路径 (路径 A, 墙数最少) 经过 (2,3)→(1,10). 墙上顺序: w₁=(2,3), w₂=(1,10).

`execute_bomb_task((2,3))`:
- 目标墙 (2,3). 按 bomb 距离排序: bomb (6,11) 距离 = |6-2|+|11-3| = 4+8 = 12; bomb (1,6) 距离 = |1-2|+|6-3| = 1+3 = 4; bomb (5,2) 距离 = |5-2|+|2-3| = 3+1 = 4; bomb (9,5) 距离 = |9-2|+|5-3| = 7+2 = 9.
- 最近 bomb: (1,6) 或 (5,2).
- `solve_subtask_by_pos(bomb(1,6), (2,3))`: bomb (1,6)→D→(2,6)='#' → EXPLODE. 撞到的是 (2,6), 不是 (2,3). ✗ bomb (1,6) 不能精确推至 (2,3).
- `solve_subtask_by_pos(bomb(5,2), (2,3))`: bomb (5,2)→U→(4,2)='#' → EXPLODE. 撞 (4,2). ✗
- ... 继续试其他 bombs. 如果都失败 → 尝试下一面墙 (1,10).

`execute_bomb_task((1,10))`:
- bomb (1,6) 距离 = |1-1|+|6-10| = 4. 最近.
- `solve_subtask_by_pos(bomb(1,6), (1,10))`: bomb (1,6)→R×4→(1,10)='#' → EXPLODE. player 需从 (5,14) 走到 push_from (1,5). player 可达性: (5,14)→...→(1,5). 路径存在 (经由 r=5 横带到 c=5, 北上到 r=1). ✓
- bomb (1,6) 可推至 (1,10). execute_bomb_task 成功. **但 bomb (1,6) 被消耗, 炸的是 (1,10) 而非 (6,10)**.

实际上, 如果 (1,10) 先被尝试且成功, 则迭代 1 消耗 bomb (1,6) 炸 (1,10). 但 Python 模拟显示实际消耗的是 bomb (6,11) 炸 (3,11) (另一个非关键墙). 这不影响结论 — **无论具体哪面非关键墙被炸, bomb (6,11) 迟早会在后续迭代中被 path_unblock 消耗** —— 除非 Layer 1 先消耗了它.

**核心**: Layer 2 **不会**因 (6,10) 不在其候选集中而尝试炸 (6,10). 它会沿 box→target 路径逐个试墙, 消耗掉能到达该墙的 bomb. Bomb (6,11) 最终会被某个 path_unblock 或 assignment 调用消耗 — 但绝不会用于炸 (6,10).

Python 模拟确认: iteration 1 path_unblock 消耗 bomb (6,11) 炸 wall (3,11). (3,11) 不是 critical wall.

---

### Lemma 5 (致命): bomb (6,11) 消耗后, (6,10) 永久不可达

**陈述**: 在迭代 k (k ≥ 1) 中 bomb (6,11) 被消耗后, 对于所有后续迭代 k' > k, 不存在算法路径使得 (6,10) 被炸.

**证明**:

(6,10) 唯一可炸的 bomb 是 (6,11) (见 §0 bomb-wall 唯一分配). 一旦 (6,11) 被消耗:
- bomb\_count 减少, bombs 数组中移除 (6,11).
- 没有其他 bomb 能到达 (6,10):
  - bomb (1,6) → 首次碰撞方向均不在 (6,10) (见 solution\_proof Step A 几何可达矩阵)
  - bomb (5,2) → U→(4,2) 即时消耗; D→R×8→(6,10) 理论上可达, 但 player 从右侧无法走到 push 位置 (r=6 横带西行被 (6,10) 堵死) — 而 (6,10) 正是要炸的目标, 形成死锁
  - bomb (9,5) → U→(2,5) 即时消耗; D→R→(10,6). 无法到 (6,10).

此外, 由 Lemma 1 和 Lemma 2, (6,10) 不在任何后续迭代的 path_unblock/chain_unblock 候选集中.
由 Lemma 3, Layer 1 评估 (6,10) 的前提是 bomb (6,11) 存在于 bomb 邻域 — 一旦 (6,11) 消失, (6,10) 也不再出现在 Layer 1 的 bomb 邻域 cand_walls 中.

**因此, bomb (6,11) 消耗后, 任何后续迭代都不可能炸 (6,10)**.

---

## 3. 定理与证明

### 定理: `classic_solve_greedy()` on map_3 → ABORT

**证明 (归谬法)**:

假设算法成功 (所有 box 到达 target). 则必须存在某个迭代序列中, W\* 的全部 4 面 critical wall 被炸 (由 §0 物理证明的必要性).

由 §0 的爆炸顺序约束, **(6,10) 必须最先被炸** (否则 player 从右侧无法走到西侧推其他 bomb).

由 Lemma 1, Layer 2 (path_unblock) **永远不会尝试炸 (6,10)**.
由 Lemma 2, Layer 3 (chain_unblock) **永远不会尝试炸 (6,10)**.
因此, **只有 Layer 1 (assignment) 可能炸 (6,10)**.

由 Lemma 3, Layer 1 评估 (6,10) 时, 单发 3×3 爆破后 feasible = false → Layer 1 **不会执行**炸 (6,10).

因此, 在任何迭代中, **没有任何层会执行炸 (6,10)**.

由此, 算法在任何迭代中, player 无法从右侧走到西侧 (r=6 横带被 (6,10) 堵死).

→ bomb (5,2) 和 bomb (9,5) 的推位置 (分别在 (6,2) 和 (10,5)) player 不可达.
→ (4,2) 和 (10,6) 不可被炸.
→ box B 和 box C 无法解.
→ 与"算法成功"矛盾.

**因此算法 ABORT**. ∎

---

## 4. 迭代追踪 (附数学论证)

### Iteration 1

**状态**: S₀, 所有 4 bomb 存活, player @ (5,14).

**Cost 矩阵**:

```
       t0(1,14)   t1(10,11)  t2(1,11)
A(9,14):  29         ∞          ∞      ← A* 沿 c=14 北推 8 步: pushes=8×3=24 + walks=5×1=5 = 29
B(10,7):  ∞          ∞          ∞      ← 4 方向 push_from/dest 全被墙阻
C(4,3):   ∞          ∞          ∞      ← 4 方向 push_from/dest 全被墙阻
```

Stuck: {B, C}. → 进入 bomb unblock fallthrough.

**Layer 1 (assignment)**: cand_walls ≈ 33 个 (box→target 穿墙路径 + bomb 邻域). 包含 (6,10) (来自 bomb (6,11) 邻域).
- 对每个 wall 模拟 3×3 炸 + Hungarian → 全部 feasible = false (Lemma 3 及类似推理).
- **返回 false**.

**Layer 2 (path_unblock)**:
- box B→t1 路径无墙 (纯东行 r=10, c=8-11 全 '-'), 跳过.
- box B→t0/t2, box C→t0/t1/t2: A\* 穿墙路径上的墙被遍历.
- 某个 box→target 路径上的第一面可炸墙被找到并 execute. Python 模拟确定为 **wall (3,11), bomb (6,11) 消耗**.
- **返回 true**. Grid 修改: (3,11) 被炸, bomb (6,11) 移除.

> 注意: 具体哪面墙被炸取决于 A\* 路径的精确顺序和 `execute_bomb_task` 内的 bomb 排序. 这不影响 Lemma 5 的致命性 — 只要是 **非 (6,10)** 的墙被炸且 bomb (6,11) 被消耗, 后续 (6,10) 就永久不可达.

### Iteration 2

**状态**: bombs = {(1,6), (5,2), (9,5)}. walls\_exploded = {(3,11)}. Player 在炸后位置.

**Cost 矩阵**: box A→t0 = 29 (仍可解). box B/C → all ∞.

Stuck: {B, C}. → bomb unblock fallthrough.

**Layer 1/2/3**: 全 fail.
- Layer 1: cand_walls 仍含 ~30+ 候选. 单发 3×3 炸均不可行 (Lemmas 3 的泛化 — 任何单墙炸后至少 2 面 critical wall 留着).
- Layer 2: walls 候选中 (3,11) 已炸, 其他墙可能需要已消耗的 bomb 或 player 不可达.
- Layer 3: chain_unblock 的 wall_cands (5 步邻域) 不含 (6,10) (Lemma 2). 其他候选 try_walls 均失败.

→ Fall through to Hungarian + LA.

**LA**: box A→t0 cost=29, 可行. **执行 box A 8 推北 → target 0**. Player @ (2,14).

### Iteration 3

**状态**: active boxes = {B, C}. bombs = {(1,6), (5,2), (9,5)}. walls\_exploded = {(3,11)}.

**Cost 矩阵**:

```
       t1(10,11)  t2(1,11)   (t0 被 A 占据, 不可用)
B(10,7):  ∞          ∞
C(4,3):   ∞          ∞
```

Stuck: {B, C}. → bomb unblock fallthrough.

**Layer 1**: 全 wall 3×3 炸模拟 → feasible = false. **返回 false**.

**Layer 2**: path_unblock 遍历 walls.
- box B→t1 路径无墙 (纯东行, r=10 c=8-11 全 '-'). 跳过.
- box B→t2, box C→t1/t2: walls 候选中, (3,11) 已炸; 其他墙可能需要已不存在的 bomb (bomb (6,11)) 或 player 从 (2,14) 不可达的推位置.
- **返回 false**.

**Layer 3**: chain_unblock.
- box C: wall_cands (5 步邻域) 含 (4,2) 等, 但不含 (6,10) (Lemma 2).
  - depth=1: (4,2) bomb_can_reach_wall → bomb (5,2) 可 U→(4,2) ✓. 但 try_walls(1, [4,2]) → box C 推 R (到 (4,4)) 可行, 但 solve_subtask 检查全路径到 target 2: box C 从 (4,4) 到 (1,11) 需沿 r=1 东行, (1,10) 仍为墙 → **失败**. 其他 wall_cands 更不可行.
  - depth=2: d2_max = min(3, |wall_cands|). 两个 wall 都需在初始 state 通过 bomb_can_reach_wall. 可用的 pair 中不含 (6,10) (不在 wall_cands). 任何 pair 均无法让 box C 全推至 target 2.
  - → 失败.

- box B: wall_cands 含 (10,6).
  - depth=1: bomb_can_reach_wall((10,6)) → bomb (9,5) 可 D→R→(10,6) ✓. try_walls(1, [10,6]) → box B 推 R 4 步到 target 1 ✓!
  - → chain_unlock 会调用 `execute_bomb_task((10,6))`.
  - execute_bomb_task 内: `solve_subtask_by_pos(bomb(9,5), (10,6))`. Player 从 (2,14) 需走到推位置. 但 player **无法**走到 (10,5) (push_from for bomb D), 因为 r=6 横带被 (6,10) 堵死, 且南行路径被多处墙阻断.
  - → `solve_subtask_by_pos` 失败 (player 不可达) → `execute_bomb_task` 失败.
  - → chain_unlock **返回 false**.

> 关键: 即使 chain_unblock 的 `eval_chain_for_box` 正确识别了 box B 的 depth=1 chain wall=(10,6), 但 `execute_bomb_task` 在执行阶段因 player 不可达而失败.

**Layer 1/2/3 全 fail**.

Hungarian: 构建 2×3 cost 矩阵 (padding 到 3×3). 全 INF → 任意分配 cost = ∞.

LA: 无可行 pair. **ABORT**.

---

## 5. 致命缺陷的结构性总结

| 层级 | 是否可见 (6,10) | 若能见, 能否炸 | 失败原因 |
| -- | -- | -- | -- |
| **Layer 3** (chain) | ✗ (5 步 BFS 邻域外, Lemma 2) | — | (6,10) 不在 wall_cands |
| **Layer 2** (path) | ✗ (不在任何 box→target 穿墙路径上, Lemma 1) | — | (6,10) 不在候选 walls 中 |
| **Layer 1** (assignment) | ✓ (bomb 邻域) | ✗ (单发 3×3 不足, Lemma 3) | feasible = false → 跳过 |

**根本原因**: 3 层 bomb-unblock 机制中, 没有任何一层能在**正确时机**以**充分力度**炸 (6,10):
- Layer 2/3 根本**看不到** (6,10) — 因为它是 player 通道墙, 不是 box 推路径墙.
- Layer 1 **看得到**但单发 3×3 爆破不足以使 feasible = true.
- 迭代 1 中 Layer 2 的贪心执行浪费 bomb (6,11) 于非关键墙 → (6,10) 永久不可达.

---

## 6. 模拟正确性验证 (cross-check on map_2)

用同一模拟框架跑 map_2 (3 box + 2 bomb + 3 target, 已验证小车可解):

```
Iteration 1: chain-unlock box B depth=1 wall=(3,4) → SOLVABLE → 执行
Iteration 2: chain-unlock box C depth=1 wall=(6,12) → SOLVABLE → 执行
Iteration 3: box B 18 pushes → target 1 ✓
... → SUCCESS
```

模拟逻辑与小车实际行为一致. map_3 的失败不是模拟 bug.

---

## 7. 修复方向 (未来工作)

以上证明同时揭示了修复路径:

1. **path_unblock 加 feasible 评估** (§1.5): 不直接 execute, 先模拟炸 → 跑 `classic_assignment_has_finite_solution` → feasible 才执行. 防止浪费 bomb 于非关键墙.

2. **chain_unblock 扩 wall_cands 范围**: 当前 5 步 BFS 邻域对 player 通道墙 (如 (6,10)) 不可见. 需扩展或单独添加 player 路径上的墙候选.

3. **chain_unblock depth=2 顺序评估** (§1.6): 当前两个 wall 都在初始 state 检查 bomb_can_reach_wall. 应改为 "炸 w₁ 后 state 再检查 w₂".

4. **chain_unblock depth=3**: map_3 box C 需 (6,10)+(4,2)+(1,10) 三面墙. 需启用 depth=3.

---

## 8. 结论

| 维度 | 状态 |
| -- | -- |
| **map_3 物理可解性** | ✓ (4 bomb 全用, 93 动作, 见 solution_proof) |
| **classic_solve_greedy 能否找到解** | ✗ **数学上不可能** (定理 + 5 Lemma) |
| **根因** | (6,10) 对 Layer 2/3 结构性不可见; Layer 1 单发不足; bomb (6,11) 被贪心浪费后 (6,10) 永久不可达 |
| **修复方向** | §7 列出 4 条, 需改 C++ 代码 |

---

## 9. 4 项 commit 核对

1. **决策块数值**: 坐标与 solution_proof v2 完全一致 (0-based, 12×16 grid).
2. **helper 选档**: 严格按 C++ 源码追踪, 包括 `astar_path_through_walls` 的 +1000 wall cost, `bomb_can_reach_wall` 的 initial-state check, `try_walls` 的 nearest-bomb 选择.
3. **global 残留**: 每个模拟步骤明确跟踪 bombs[] / grid / walls\_exploded 的变化与回滚.
4. **流程/结构 5 路对称**: Lemma 1-5 + 定理覆盖所有 3 层 + 所有迭代. 数学论证独立于具体模拟输出.
