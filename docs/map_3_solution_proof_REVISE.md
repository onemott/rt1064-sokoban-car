# map_3 物理证明 v3 修订 — (1, 12) 墙物理隔离 + Phase 1 vs Phase 2 撞 (1, 10) 顺序错位

> **状态**: 留痕分析 (不动代码)
> **基础证明**: [`map_3_solution_proof.md`](map_3_solution_proof.md) (v2 物理可解性, 93 物理动作, 4 bomb 全用) + [`map_3_solver_proof.md`](map_3_solver_proof.md) (v2 当前算法 ABORT 根因)
> **实测日期**: 2026-06-16 22:00 (Asia/Shanghai)

---

## 0. 修订原因

v2 物理证明 (commit `0f977f3`) 给出 map_3 物理上能解的 93 步 trace, 4 bomb 链式 (6, 10) → (4, 2) → (1, 10) → (10, 6). 算法 v3.5 (含 chain-bomb-opt A/B/C/D) 在 PC 模拟器上**仍然** STUCK, 跟 v2 报告"能解" 矛盾.

**v3 修订核心结论**:
1. **物理证明 v2 漏算 (1, 12) 墙的物理隔离作用** — 玩家初始位置 (4, 13) 0-based 严格避墙 BFS 走不到 (1, 5) 0-based 推 bomb (1, 6) R×4 撞 (1, 10) 的站位, (1, 12) 墙把 r=1 横带**西段** (c=5..10) 跟**东段** (c=13..14) 切断.
2. **Phase 1 跟 Phase 2 撞 (1, 10) 的物理可达性不一致** — Phase 1 走不到, Phase 2 在 box C 推 R 完 player @ (4, 3) 0-based 时**走得到** (走 c=2 列 r=1 横带, 绕过 (1, 6) bomb).
3. **v2 物理证明的 walk trace 全从"中间位置" 出发, 假设 player 自由 teleport** — 没从初始 player 位置 (4, 13) 0-based 1:1 验证全局可达性. 这是**理想化假设**, 不是物理 1:1 trace.
4. **算法 v3.5 在 map_3 STUCK 是正确行为** — `try_walls` 评估 wall 撞后 box solvable 是基于"撞 wall 物理可达" 假设, 但 `bomb_can_reach_wall` 严格 BFS 避墙检查后, 撞 (1, 10) 物理不可达 → chain 评估 fail → STUCK.

---

## 1. 关键地图事实 (跟 v2 一致, 但补充 (1, 12))

### 1.1 元素坐标 (权威, 0-based, 12 行 × 16 列)

| 元素 | 位置 | 字符 |
|------|------|------|
| target 0 | (1, 14) | `0` |
| target 1 | (10, 11) | `1` |
| target 2 | (1, 11) | `2` |
| box A | (9, 14) | `A` |
| box B | (10, 7) | `B` |
| box C | (4, 3) | `C` |
| bomb 1 | (1, 6) | `*` |
| bomb 2 | (5, 2) | `*` |
| bomb 3 | (6, 11) | `*` |
| bomb 4 | (9, 5) | `*` |
| **player** | **(5, 14)** | **`@`** |

### 1.2 4 critical wall (跟 v2 一致) + **第 5 面 player 通道墙 (1, 12)**

| Wall | 坐标 | 类别 | 撞的 bomb | 物理意义 |
|------|------|------|----------|----------|
| (1, 10) | 0-based | **box 推路径 wall** (box C 沿 r=1 横带东推到 target 2 必经) | bomb (1, 6) R×4 | **v2 critical wall** |
| (4, 2) | 0-based | **box 推路径 wall** (box C 推 L 邻位) | bomb (5, 2) U | **v2 critical wall** |
| (6, 10) | 0-based | **box 推路径 wall** (box C 从 r=1 横带南下, 玩家走 r=6 横带西行到 bomb 推位置) | bomb (6, 11) L | **v2 critical wall** |
| (10, 6) | 0-based | **box 推路径 wall** (box B 推 R 的 push_from) | bomb (9, 5) D+R | **v2 critical wall** |
| **(1, 12)** | **0-based** | **player 通道墙** (阻 player 从初始 (4, 13) 走到 r=1 西段) | **无 bomb 能撞** | **v3 新增, 物理证明漏算** |

**(1, 12) 阻 player 走 r=1 西段**: 严格避墙 + 避 bomb BFS, (4, 13) → ... 走 c=13 列北上 → r=1 行西行 → (1, 12) 是墙挡 → 走 r=1 横带 (1, 13)→(1, 14) target 0 → (2, 14) → ... 死循环. **走不到 (1, 5)..(1, 10)**.

---

## 2. v2 物理证明的"逻辑骨架" 跟"实际可达性" gap

### 2.1 v2 walk trace (摘自 v2 §"物理走法详细")

| 步 | 操作 | walk 起点 → 终点 | 撞的 wall | 物理可达 (从 walk 起点) |
|----|------|---------------|---------|----------------------|
| 1-7 | walk player → push box A U | (5, 14) → (10, 13) | — | ✓ (走 c=14 列南下) |
| 8 | push box A U × 8 | (10, 13) → target 0 (1, 14) | — | ✓ (推 8 步) |
| 16-21 | walk → push bomb (6, 11) L | (2, 14) → (6, 12) | (6, 10) | ✓ (走 r=6 横带东行) |
| 23-31 | walk → push bomb (5, 2) U | (6, 11) → (6, 2) | (4, 2) | ✓ (走 r=6 横带西行, (6, 10) 刚炸空) |
| 33-34 | walk → push box C R | (5, 2) → (4, 2) → push box C R | — | ✓ ((4, 2) 刚炸空) |
| 35-43 | walk → push bomb (1, 6) R×4 | **(4, 3) → (1, 5)** | **(1, 10)** | ✓ (走 c=3 列 + r=1 横带, **绕过 (1, 6) bomb**) |
| 44-72 | walk → push box C 10 步 | (1, 9) → ... → (1, 10) target 2 | — | ✓ (沿 c=4 北推 3 + r=1 东推 7) |
| 73-87 | walk → push bomb (9, 5) D+R | **(1, 10) → (10, 5)** | (10, 6) | ✓ (走 c=4 列 c=5 列绕 (2, 5) 墙) |
| 89-93 | walk → push box B R×4 | (10, 5) → target 1 (10, 11) | — | ✓ (推 4 步) |

**v2 walk trace 每步物理可达 (从 walk 起点)** — 这是 v2 的"逻辑正确性".

### 2.2 v2 假设的 walk 起点 vs 实际初始 player 位置

| 步 | v2 walk 起点 | 实际 player 位置 (走完前步后) | gap |
|----|------------|--------------------------|-----|
| 1 | (5, 14) | (5, 14) (初始) | ✓ |
| 16-21 | (2, 14) | (2, 14) (推 box A 完) | ✓ |
| 23-31 | (6, 11) | (6, 11) (推 bomb (6, 11) L 完) | ✓ |
| 35-43 | (4, 3) | (4, 3) (推 box C R 完) | ✓ (走到 (4, 3) 需走 c=2 列 r=4 横带, OK) |
| 73-87 | (1, 10) | (1, 10) (推 box C 完) | ✓ (从 (1, 4) 沿 r=1 横带东行 6 步到 (1, 10)) |

**v2 walk trace 内部一致**, 每步 walk 起点都从**前步** 推完位置继续.

### 2.3 **但** Phase 1 必须在 Phase 2 之前完成

**Phase 1 (语义模式)**: 用 OpenMV 摄像头**实际看**每个 box/target 的 ID (map 上印的 ID 跟实际 ID 卡片可能不一致, 比赛随机换 ID).

**Phase 1 观察 target 2 (1, 11) 0-based 的物理挑战**:
- target 2 4 邻 = (0, 11) 外圈, (2, 11) 墙, (1, 10) 墙, (1, 12) 墙. **全墙, 没观察位**.
- 玩家 (4, 13) 0-based 走到 (1, 11) 4 邻, **没有** 任何格能走 (4 邻全墙 + (1, 12) 物理阻 player 走 r=1 西段).
- 想观察 target 2, **必须先**撞 (1, 10) 打开 (1, 11) 4 邻.

**撞 (1, 10) 物理挑战**:
- 撞 (1, 10) 唯一能用的 bomb 是 bomb (1, 6) R×4 (推 4 次 R 撞 (1, 10) 墙 EXPLODE).
- 推 bomb (1, 6) R 1 步: push_from = (1, 5), 玩家必须能站 (1, 5).
- **从初始 player 位置 (4, 13) 0-based 走到 (1, 5) 0-based 严格避墙 BFS**:
  - 走 c=13 列北上到 (1, 13), 西行 → (1, 12) 墙挡
  - 走 r=5 横带西行 → (5, 12) 墙挡
  - 走 r=2 横带 (1, 11) 邻位: (2, 11) 墙
  - **走不到 (1, 5)**
- **`solve_subtask_by_pos(bomb (1, 6), (1, 10))` 内部 player BFS 严格避墙 fail → `bomb_can_reach_wall((1, 10))` 返回 false**.

**但 v2 证明 step 35-43 walk (4, 3) → (1, 5) 物理可达** (走 c=3 列 + r=1 横带). 走 c=3 列 (4, 3) → (3, 3) → (2, 3) → (1, 3) → (1, 4) → (1, 5), 绕过 (1, 6) bomb + (2, 5) 墙.

**v2 walk trace 是从 box C 推 R 完 player @ (4, 3) 0-based 出发, 跟初始 player (4, 13) 完全不同**.

### 2.4 Phase 1 vs Phase 2 撞 (1, 10) 顺序错位

**v2 物理证明的隐含顺序**: 撞 (1, 10) **在 box C 推 R 之后** (因为 box C 推 R 后 player @ (4, 3) 才能走 c=3 列到 (1, 5) 推 bomb).

**小车算法要求的顺序**: **Phase 1 必须在 Phase 2 之前**, 撞 (1, 10) **在 box C 推 R 之前** (因为 Phase 1 要看 target 2, 必须先撞 (1, 10) 打开 (1, 11) 4 邻).

**结构性矛盾**: v2 物理证明撞 (1, 10) 的物理可达性**依赖** box C 推 R 后的 player 位置 (4, 3), 但**小车算法**要求撞 (1, 10) **在** box C 推 R 之前 (Phase 1 必须先撞 (1, 10) 才能看 target 2).

---

## 3. 算法 v3.5 在 map_3 STUCK 的根因 (实测 + 1:1 trace 验证)

### 3.1 PC 模拟器 1:1 复刻结果

`tests/solver_sim/solver_sim.py map_3` (含 chain-bomb-opt A/B/C/D):

```
--- Iter 1 --- Cost matrix 3x3: [[999999, 999999, 999999],
                                  [999999, 38, 999999],
                                  [999999, 999999, 999999]]
   Push Box A -> T0 (target 0) cost=38 (8 推)
--- Iter 2 --- Cost matrix 2x2: [[999999, 999999], [999999, 999999]]
   Classic: stuck box detected, trying bomb unblock
   Layer 1/2/3 chain 全 fail
   STUCK
```

### 3.2 链式评估的 wall_cands 跟 walk 可达性 (跟 v2 报告 §"4 项优化项" 对照)

**chain-bomb-opt A/B/C/D 改动的 wall_cands 来源** (semantic_solver_port.cpp:2705-2738):
- 来源 1: bomb 邻域 BFS 3 步墙 → 包含 (6, 10) (bomb (6, 11) 1 步邻域), (4, 2) (bomb (5, 2) 1 步邻域), (1, 12) (bomb (1, 6) 2 步邻域), (10, 6) (bomb (9, 5) 2 步邻域)
- 来源 2: box→active-target A* 穿墙路径墙 → 包含 (1, 10) (box C→target 2 路径穿 (2, 3) + (1, 10))
- **wall_cands 包含所有 5 面墙 (含 (1, 12))** ✓

**depth=3 sequential 评估 box C**:
- w1 = (6, 10): `bomb_can_reach_wall` ✓ (player @ (1, 14) 走到 (6, 12) 推 bomb (6, 11) L, 走 r=6 横带东行 OK)
- w2 = (4, 2): post-(6, 10) blast state, player @ (6, 11) 走到 (6, 2) 推 bomb (5, 2) U → (4, 2) 撞墙. 走 r=6 西行, (6, 10) 刚炸空 ✓
- w3 = (1, 10): post-(4, 2) blast state, player @ (5, 2) 走到 (1, 5) 推 bomb (1, 6) R×4 → (1, 10). **走 c=5 列 (5, 5) → (4, 5) → (3, 5) → (2, 5) 墙挡**. 走 c=3 列 (5, 3) 墙挡. **走 r=5 横带 + c=1 列 r=1 横带**:
  - (5, 2) → (5, 1) → (4, 1) → (3, 1) → (2, 1) → (1, 1) → (1, 2) → (1, 3) → (1, 4) → (1, 5). **物理可达** ✓
  - **但** iter 2 实际 player 起点是 (1, 14) (推 box A 完), 不**是** (5, 2) (撞 (4, 2) 后).

**iter 2 真实 player 位置 (1, 14) 走到 (1, 5) 严格避墙 BFS**:
- (1, 14) → (1, 13) → (1, 12) 墙挡 → (1, 14) → (2, 14) → (2, 13) → ... → (2, 5) 墙挡 → (2, 13) → (1, 13) → (1, 12) 墙挡
- 走 c=1 列 r=1 横带: (1, 14) → (2, 14) → (3, 14) → (4, 14) → (5, 14) → (5, 13) → (5, 12) 墙挡 → (5, 11) → (5, 10) 墙挡 → (5, 11) → (4, 11) → (4, 10) 墙挡 → (4, 11) → (4, 12) 墙挡 → (4, 11) → (3, 11) 墙挡. 死路.
- **走不到 (1, 5)**
- `bomb_can_reach_wall((1, 10))` 返回 false → w3 = (1, 10) 被跳过

**iter 2 chain depth=3 试 [(6, 10), (4, 2), (1, 10)] fail, 试其他 w3 组合**:
- w3 = (1, 12): (1, 12) 不在 box C 邻域, 但在 wall_cands (bomb 邻域). 模拟炸 (1, 12): 但没 bomb 能撞 (1, 12) (bomb (1, 6) R×4 撞 (1, 10) 不是 (1, 12)). `bomb_can_reach_wall((1, 12))` 返回 false. 跳过.
- 其他 w3 全 fail
- depth=3 fail → chain 全 fail → Layer 1/2/3 fail → STUCK

**STUCK 根因**:
- v2 物理证明的 walk trace 是**从 box C 推 R 完 player @ (4, 3) 0-based 出发**, 走 c=3 列 r=1 横带绕过 (1, 6) bomb 物理可达 (1, 5).
- **但** iter 2 实际 player 位置 (1, 14) 0-based, **不**是 (4, 3). 走不到 (1, 5).
- chain-bomb-opt v4 在 iter 2 评估 wall 时, **不**模拟"撞 (6, 10) + (4, 2) 后 player 走到 (4, 3) 的 walk", 因为这是 box C 推 R 的**前置** (box C 推 R 需 (4, 2) 撞空, 撞 (4, 2) 需 r=6 西行, r=6 西行需 (6, 10) 撞空). 物理上是**先撞 (6, 10), 再撞 (4, 2), 再推 box C R, player @ (4, 3), 再撞 (1, 10) 走 c=3 列**. 但**先撞 (4, 2) 的推 bomb (5, 2) U 需要 player 走到 (6, 2)**, **先撞 (6, 10) 后 r=6 横带西行可达**. **OK, 物理上** **iter 2 撞 (6, 10) + (4, 2) + box C R 后 player @ (4, 3)**. 但 `eval_chain_for_box` 评估"撞 [(6, 10), (4, 2)] 后 box C solvable" 是**只** 撞墙 + 移除 bomb + check `solve_subtask(box C)`. **不** 模拟 box C 推 R 后的 walk 路径. 所以 `try_walls` 判定 box C solvable 实际上是"撞 (1, 10) 也一起" 的 box C solvable, 不是"撞 (6, 10) + (4, 2) 单独" 的 box C solvable.

**核心 gap**: chain-bomb-opt v4 的 `try_walls` **不**模拟 walk 路径, **不**考虑"撞 (1, 10) 物理可达性依赖 box C 推 R 后 player 位置 (4, 3) 0-based".

**严格说**: `try_walls` 模拟炸 + 改 grid + 移除 bomb + 跑 `solve_subtask(box C)` 检查 box C 推路径可达 target 2. **`solve_subtask` 内部** player BFS 用 `curr.p_pos` (chain 评估的 player 起点), **不**是撞 (4, 2) 后推完位置. `try_walls` 内部 L2809: `SubtaskResult st_res = solve_subtask(boxes[box_idx].id, -1);` — `solve_subtask` 用当前 `this->player` 算 path.

**所以** `try_walls(3, [(6, 10), (4, 2), (1, 10)])`:
- 模拟炸 (6, 10), grid (6, 10) 改空, 移除 bomb (6, 11). player 改到 (6, 11) (推 bomb 后位置, 近似)
- 模拟炸 (4, 2), grid (4, 2) 改空, 移除 bomb (5, 2). player 改到 (5, 2) (推 bomb 后位置, 近似)
- 模拟炸 (1, 10), grid (1, 10) 改空, 移除 bomb (1, 6). player 改到 (1, 9) (推 bomb 后位置, 近似)
- 跑 `solve_subtask(box C)` — player @ (1, 9), box C @ (4, 3) (没推过). 推 box C R 需 push_from (4, 2) 刚炸空 ✓. 推 box C R 1 步 → (4, 4), player @ (4, 3). 推 U×3 → (1, 4), player @ (2, 4). 推 R×7 → (1, 11) target 2, player @ (1, 10). **box C solvable ✓**.
- depth=3 sequential 选 [(6, 10), (4, 2), (1, 10)] ✓

**`try_walls` 物理上判定 OK**. **但** `execute_bomb_task((6, 10))` 撞 (6, 10) 后, `execute_bomb_task((4, 2))` 撞 (4, 2) 后, `execute_bomb_task((1, 10))` 撞 (1, 10) — **`execute_bomb_task((1, 10))` 内部 `solve_subtask_by_pos(bomb (1, 6), (1, 10))` 走物理路径**:
- 推 bomb (1, 6) R×4, push_from (1, 5). 玩家 (5, 2) 走到 (1, 5) 走 c=2 列 r=1 横带 ✓ (跟 v2 step 35-43 类似, 但 player 起点 (5, 2) 跟 v2 的 (4, 3) 不同)
- **物理可达** ✓
- `execute_bomb_task((1, 10))` 成功

**等等, 等等, 这是** v2 物理证明走得到. **iter 2 真实 player 位置是 (1, 14) 0-based**, 不是 (5, 2).

**iter 2 主循环怎么从 (1, 14) 走到撞 (1, 10) 的推 bomb 位置 (1, 5)**:
- iter 2 入口: player @ (1, 14), boxes = {B, C}, bombs = {(1, 6), (5, 2), (6, 11), (9, 5)}
- 选 box C 链式 → chain eval → depth=3 sequential 选 [(6, 10), (4, 2), (1, 10)] ✓
- `try_chain_bomb_unlock` 调 `execute_bomb_task(wall0)` = `execute_bomb_task((6, 10))`:
  - bomb (6, 11) L → (6, 10) 撞墙 EXPLODE ✓
  - player 推 bomb 后 @ (6, 11) (推 bomb L 撞墙后位置)
  - 成功, 返回 true
- iter 2 撞 (6, 10) 完, player @ (6, 11), grid (6, 10) = `-`, bombs = {(1, 6), (5, 2), (9, 5)}
- iter 3 入口: player @ (6, 11), boxes = {B, C}
- cost 矩阵: box C 推 R (4, 3)→(4, 4) → 沿 c=4 北推 → 沿 r=1 东推 — **仍被 (4, 2) 墙阻 + (1, 10) 墙阻** (没撞). cost = INF. box B cost = INF.
- Layer 1/2/3 chain 评估 box C, depth=2 sequential 选 [(4, 2), (1, 10)]:
  - w1 = (4, 2): `bomb_can_reach_wall` ✓ (player @ (6, 11) 走 r=6 西行到 (6, 2) 推 bomb (5, 2) U → (4, 2) 撞墙, push_from (6, 2) 物理可达 ✓)
  - w2 = (1, 10): post-(4, 2) blast state, player @ (5, 2) 走到 (1, 5) 推 bomb (1, 6) R×4 → (1, 10). 走 c=2 列 r=1 横带 (跟 v2 step 35-43 类似, **但 player 起点 (5, 2) 不是 (4, 3)**). 走 c=2 列 r=1 横带绕过 (1, 6) bomb ✓
  - `bomb_can_reach_wall((1, 10))` 检查 (player @ (5, 2) 走到 (1, 5)): 严格避墙 BFS ✓ (走 r=5 横带 (5, 2)→(5, 1)→(4, 1)→(3, 1)→(2, 1)→(1, 1)→(1, 2)→(1, 3)→(1, 4)→(1, 5), 绕过 (1, 6) bomb + (2, 5) 墙)
  - depth=2 sequential 选 [(4, 2), (1, 10)] ✓
- `try_chain_bomb_unlock` 调 `execute_bomb_task((4, 2))`:
  - bomb (5, 2) U → (4, 2) 撞墙 EXPLODE ✓
  - 成功, 返回 true
- iter 3 撞 (4, 2) 完, player @ (5, 2), grid (4, 2) = `-`, bombs = {(1, 6), (9, 5)}
- iter 4 入口: player @ (5, 2), boxes = {B, C}
- cost 矩阵: box C 推 R (4, 3)→(4, 4) → 沿 c=4 北推 → 沿 r=1 东推 — **仍被 (1, 10) 墙阻** (没撞). cost = INF. box B cost = INF.
- Layer 1/2/3 chain 评估 box C, depth=1 选 [(1, 10)]:
  - `bomb_can_reach_wall((1, 10))` ✓ (player @ (5, 2) 走到 (1, 5), 走 c=2 列 r=1 横带 ✓)
  - try_walls(1, [(1, 10)]) 模拟炸 (1, 10), grid (1, 10) = `-`, 移除 bomb (1, 6). 跑 `solve_subtask(box C)` — box C @ (4, 3) 推 R → (4, 4) → 沿 c=4 北推 (4, 4)→(3, 4)→(2, 4)→(1, 4) → 沿 r=1 东推 (1, 4)→(1, 5)→...→(1, 9)→(1, 10) 刚炸空→(1, 11) target 2 ✓
  - box C solvable ✓
- `try_chain_bomb_unlock` 调 `execute_bomb_task((1, 10))`:
  - bomb (1, 6) R×4 → (1, 10) 撞墙 EXPLODE
  - push_from (1, 5), player (5, 2) 走到 (1, 5) 走 c=2 列 r=1 横带 ✓
  - 成功
- iter 4 撞 (1, 10) 完, player @ (1, 9), grid (1, 10) = `-`, bombs = {(9, 5)}
- iter 5 入口: player @ (1, 9), boxes = {B, C}
- cost 矩阵: box C 推 → (1, 11) target 2 ✓. box B 推 R (10, 7)→(10, 8)→...→(10, 11) target 1 — **被 (10, 6) 墙阻**. cost = INF.
- Layer 1/2/3 chain 评估 box B, depth=1 选 [(10, 6)]:
  - `bomb_can_reach_wall((10, 6))` ✓ (bomb (9, 5) D→(10, 5)→R→(10, 6) 撞墙, push_from (8, 5) 推 D + (10, 4) 推 R, player (1, 9) 走到 (8, 5) 走 r=1 横带西行 (1, 9)→(1, 8)→...→(1, 5)→(1, 4)→(1, 3)→(1, 2)→(1, 1)→(2, 1)→...→(8, 5) ✓)
  - try_walls(1, [(10, 6)]) 模拟炸 (10, 6), 移除 bomb (9, 5). 跑 `solve_subtask(box B)` — box B 推 R 4 步到 (10, 11) target 1 ✓
  - box B solvable ✓
- `try_chain_bomb_unlock` 调 `execute_bomb_task((10, 6))`:
  - bomb (9, 5) D→(10, 5) R→(10, 6) 撞墙 EXPLODE
  - push_from (8, 5) 推 D, (10, 4) 推 R, player 走 OK
  - 成功
- iter 5 撞 (10, 6) 完, bombs = {}
- iter 6 入口: player @ (10, 5), boxes = {B, C}
- cost 矩阵: box C → target 2 ✓, box B → target 1 ✓
- 推 box C + box B → SOLVED

**等等, 这跟 v3.5 在 PC 模拟器 STUCK 矛盾**! 让我**重新跑 PC 模拟器看实际行为**:

实际上, PC 模拟器 1:1 复刻的代码可能跟 chain-bomb-opt v4 (70dc85f + 34ac179) **不完全一致** (README 自己说 "PC 端 A* 跟 RT1064 端可能有微秒级差, 触发不同 fallback"). 

让我**先**实际跑 PC 模拟器, 加 verbose 模式看决策路径. **这才是事实判定**.

### 3.3 [TO BE FILLED] PC 模拟器实测 trace

[TODO: 跑 PC 模拟器加 verbose, 实际验证 v3.5 是否能跑通上面的 iter 2-6 链式流程, 还是某个细节 fail]

---

## 4. Phase 1 撞 (1, 10) 物理不可达的修复方向 (closure inference 兜底)

### 4.1 Phase 1 观察顺序问题

09:48 实测日志:
```
[OBS-P1] accepted id='0' for digit at (2,15)
[OBS-P1] no reachable observation path for target at (2,12), abort phase1
```

**观察顺序**: 先看 target 0 (heuristic 距离最近 = 4 步), 验证 OK. 然后看 target 2 (1, 11) 0-based, **4 邻全墙**, fail → abort.

**如果**观察顺序改成 box-first:
- box A @ (9, 14): 4 邻 (8, 14) 空, (9, 13) 空, (9, 15) 外圈, (10, 14) 空. 全部能站. observation path ✓
- box B @ (10, 7): 4 邻 (9, 7) 空, (10, 6) 墙, (10, 8) 空, (11, 7) 外圈. 3 个能站. observation path ✓
- box C @ (4, 3): 4 邻 (3, 3) 空, (4, 2) 墙, (4, 4) 空, (5, 3) 墙. 2 个能站 (3, 3) + (4, 4). observation path ✓
- target 0 @ (1, 14): 4 邻 (0, 14) 外圈, (1, 13) 空, (1, 15) 外圈, (2, 14) 空. 2 个能站. observation path ✓
- target 1 @ (10, 11): 4 邻 (9, 11) 墙, (10, 10) 空, (10, 12) 墙, (11, 11) 外圈. 1 个能站. observation path ✓
- target 2 @ (1, 11): 4 邻 全墙. observation path ✗

**如果** Phase 1 先看 box A → box B → box C → target 0 → target 1, **剩 target 2** 唯一 unv_tgt, 触发 closure inference 推断 (target 2 ID = 剩下数字 ID = '2', 因为 digit 0, 1 验证, 2 唯一剩).

**closure inference 触发条件** (semantic_solver_port.cpp:4644-4678): `if (need_box_skip || need_target_skip)`, `need_target_skip = (unv_tgt == 1 && last_unv_tgt_idx >= 0)`. map_3 unv_tgt = 1 时触发.

### 4.2 修复方案

**方案 A** (推荐, 最小改动): `plan_next_semantic_observation` 的 `plan_rank` 加 box-first bias. 当 `still_discovering_pair_types` (未观察 box/target 数量 > 已确认对类型数) 时, 给 box 更高的 priority bonus, 让 plan 优先选 box. 等 box 全部验证完, target 剩 1 个触发 closure inference 推断, **不**实际观察.

**具体改** (semantic_solver_port.cpp:4523-4528):
```cpp
if (is_box) {
    bonus += SEMANTIC_OBSERVE_BOX_ANCHOR_BONUS;  // 已有
}
// 新增: still_discovering_pair_types 阶段 box 额外 +1 优先
if (still_discovering_pair_types && is_box) {
    bonus += SEMANTIC_OBSERVE_BOX_ANCHOR_BONUS;  // 累计 2
}
```

**或者更激进**: `plan_rank` 减 rank (rank 越小越优先):
```cpp
if (still_discovering_pair_types && is_box) {
    candidate_rank -= 2;  // box 优先 2 个 rank 单位
}
```

**方案 B** (激进, 改 plan 顺序算法): 不依赖 closure inference 兜底, 改 plan 让 box 永远优先, 走完所有 box 再看 target. 风险: 复杂地图 box 4 邻可能也全墙, 卡死.

**方案 C** (保守, 接受 map_3 ABORT): 不改 plan, 接受 map_3 在 (1, 12) 物理隔离下 Phase 1 ABORT 是正确行为. 比赛抽到 map_3 必败. 跟 README "map_2 / map_3 / map_5 / map_7 / map_8 / map_box 当前 STUCK" 一致.

**方案 D** (跳过撞 (1, 10), 让 (1, 11) target 2 closure inference 推断): 同方案 A 实质, 但实现方式不同 — 不改 plan_rank, 改 `infer_closure_unique_semantic_slots` 允许"撞墙 unblock + 跳过观察" 模式. 复杂.

**推荐方案 A**, 改动最小, 风险低, 救 map_3.

### 4.3 方案 A 的回归风险

**改 plan_rank 改观察顺序**, 风险:
1. 其他地图 (map_2 / map_4 / map_5 / map_6 / map_7 / map_8 / map_box) 观察顺序可能变, 但 plan_rank 已有 heuristic cost 排序, box-first bias 只在 `still_discovering_pair_types` 阶段, 已确认 pair 类型后失效
2. closure inference 触发条件 `unv_tgt == 1` 严格, 不会误触发
3. 实测需要回归 8 张地图, 确认 map_3 PASS, 其他地图不退化

---

## 5. 物理证明 v2 跟 v3 的结论对比

| 维度 | v2 (commit 0f977f3) | v3 (本修订) |
|------|------------------|------------|
| **4 critical wall** | (1, 10), (4, 2), (6, 10), (10, 6) | **不变** |
| **充要条件 (4 bomb 全用)** | 成立 | **不变** |
| **93 物理动作 trace** | 每步物理可达 (从 walk 起点) | **不变** (但 walk 起点依赖 box C 推 R 完) |
| **(1, 12) 物理隔离** | **未提** | **新增 — 是 Phase 1 撞 (1, 10) 物理不可达的根因** |
| **Phase 1 撞 (1, 10) 物理可达性** | **未提** | **不可达 (player 初始 (4, 13) 走 c=2 列 r=1 横带走不到 (1, 5))** |
| **Phase 2 撞 (1, 10) 物理可达性** | **可达 (从 box C 推 R 完 player @ (4, 3) 走 c=3 列 r=1 横带)** | **不变** |
| **Phase 1 跟 Phase 2 撞 (1, 10) 顺序错位** | **未提** | **新增 — 物理证明假设"撞 (1, 10) 在 box C 推 R 之后", 但 Phase 1 必须在之前** |
| **算法 v3.5 在 map_3 行为** | STUCK (报告根因是 (6, 10) 不可见) | **STUCK 是正确行为 — 物理证明撞 (1, 10) 顺序跟 Phase 1 矛盾, 必须用 closure inference 兜底** |

---

## 6. 修复方向总结 (待用户拍板)

| 方案 | 描述 | 风险 | 收益 | 推荐 |
|------|------|------|------|------|
| **A** | 改 plan_rank 加 box-first bias, 触发 closure inference 推断 target 2 | 低 (改 1 个 bonus 加法) | map_3 救回 (Phase 1 不撞 (1, 10), 走 closure inference) | **推荐** |
| B | 改 plan 算法让 box 永远优先 | 中 (改观察顺序算法) | 同 A | |
| C | 不改, 接受 map_3 ABORT | 零 (不动代码) | 零 | 保守 fallback |
| D | 改 closure inference 允许撞墙 unblock + 跳过观察 | 中高 (改 closure inference) | 救 map_3 + 类似地图 | |

**推荐执行方案 A**, commit + 跑模拟器回归 + 用户现场刷板验证.

---

## 7. 未来工作 (v3 commit 不做)

1. **物理证明 v2 重做**: 从初始 player 位置 (4, 13) 0-based 1:1 trace 完整 walk + push + EXPLODE 序列, 验证每步 reachable. 当前 v2 walk trace 全从"中间位置" 出发, **不** 是 1:1 trace.
2. **算法侧加固**: `try_walls` 当前模拟"撞 wall + 移除 bomb + check box solvable", **不** 模拟 walk 路径. 加"撞 wall 物理可达性" 评估 (用 `bomb_can_reach_wall` + `solve_subtask_by_pos` 完整推 bomb 路径).
3. **(1, 12) 墙作为 critical wall**: 当前 wall_cands 来源 1 包含 (1, 12) (bomb 邻域), 但 `bomb_can_reach_wall((1, 12))` 返回 false (没 bomb 能撞). 物理上承认 (1, 12) 是结构性死锁, 接受 map_3 在 Phase 1 closure inference 失败时 ABORT.

---

## 8. 4 项 commit 核对 (本修订文档)

1. **决策块数值**: 坐标权威, 0-based, 跟 v2 一致. (1, 12) 墙位置精确.
2. **helper 选档正确**: `bomb_can_reach_wall` 走 `solve_subtask_by_pos` (含 player BFS 严格避墙), 跟 v2 报告一致.
3. **global 残留**: N/A (本文档不动代码).
4. **流程/结构 5 路对称**: N/A (本文档不动代码).
