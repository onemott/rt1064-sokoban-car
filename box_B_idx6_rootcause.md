# Box B idx 6 来回振荡 — 根因分析与优化方案

## 1. 现象

box B log(9,4) raw(7,3) 推箱路径里,idx 6 push L + idx 10 push RR 来回振荡:
```
idx 6  push L    B (7,3) → (7,2)            [1 push]
idx 7  walk DD   player → (9,3)
idx 8  walk LL   player → (9,1)
idx 9  walk UU   player → (7,1)             [4 walk]
idx 10 push RR   B (7,2) → (7,4)            [2 push,净位移 1 步]
```
总 7 步操作,box B 净位移 1 步。

## 2. 根因(逐层)

### 2.1 物理约束

box B 起点 raw(7,3) 4 个方向都可推(都是空地),但 idx 6 时 player 在 raw(7,4) (box 东侧,从 idx 5 D 推过来):

| 方向 | nb (box推到) | pp (player站) | player_walk_dist |
|------|-------------|---------------|------------------|
| U (北) | (6,3) | (8,3) | 2 步 |
| D (南) | (8,3) | (6,3) | 2 步 |
| **L (西)** | **(7,2)** | **(7,4)** | **0 步 (已在站位!)** |
| R (东) | (7,4) | (7,2) | 4 步 |

**L 是唯一 player walk=0 的方向**(player 已经在 pp 位置)。

### 2.2 step_cost 评估

`semantic_solver_port.cpp` L3607-3613:
```c
int walk_steps = (p_path.size > 1) ? (p_path.size - 1) : 0;
int step_cost = walk_steps * PLAN_COST_MOVE_STEP + PLAN_COST_PUSH_STEP;
if (curr.last_push_dir < 0) {
    step_cost += walk_steps * PLAN_COST_INITIAL_WALK_FACTOR;
}
```

L3609-3611: 首次 push (`last_push_dir < 0`) 时,每步 walk 加 `PLAN_COST_INITIAL_WALK_FACTOR = 1`。

| 方向 | walk | step_cost |
|------|------|-----------|
| **L** | **0** | **3** (= 0*1 + 3 + 0*1) ← 最低 |
| U | 2 | 7 |
| D | 2 | 7 |
| R | 4 | 11 |

**A* 选择 step_cost 最低的 L → 选 push L**。

### 2.3 mobility 评估 — 关键 bug

`semantic_solver_port.cpp` L3474-3487 `mob_at` 函数:
```c
auto mob_at = [&](point pos, int rev) -> int {
    int cnt = 0;
    for (int d2 = 0; d2 < 4; ++d2) {
        if (d2 == rev) continue;
        point nb2(pos.x + dr[d2], pos.y + dc[d2]);
        point pp2(pos.x - dr[d2], pos.y - dc[d2]);
        if (nb2.x < 0 || ...) continue;
        if (is_wall(nb2.x, nb2.y)) continue;  // <-- 只查墙!
        if (pp2.x < 0 || ...) continue;
        if (is_wall(pp2.x, pp2.y)) continue;  // <-- 只查墙!
        ++cnt;
    }
    return cnt;
};
```

**`mob_at` 只查墙,不查 box/bomb**。

idx 6 选 L 时,nb=(7,2):
- (7,2) 周围:
  - 北 (6,2) = `*` (bomb) — mob_at 视为"无墙,OK"
  - 南 (8,2) = `A` (box A) — mob_at 视为"无墙,OK"
  - 西 (7,1) = `-` (空地) — OK
  - 东 (7,3) = `-` (box B 已推走) — OK
- m1 = 3 (U/D/L 都 OK,因 mob_at 不查 box/bomb)

**但实际 push L 后,box B 在 (7,2) 时,player 想继续推必须绕到 (7,1) 西侧**。从 (7,1) 推 L 让 box 从 (7,1) 走到 (7,0) — 但 (7,0) 是墙!所以推 L 不可能。推 U/D 都因为 box A / bomb 阻塞不可行。

**唯一可行:推 R 把 box 拉回 (7,4)** — 这就是 idx 10 的来回振荡!

### 2.4 评分对比

| 方向 | GOAL_H (BFS no_avoid) | h_after | mobility (只查墙) | score (-h*4 + m) |
|------|----------------------|---------|-------------------|------------------|
| U | 17 | 35 | 2 | -138 |
| R | 17 | 35 | 2 | -138 |
| D | 19 | 39 | 2 | -154 |
| **L** | 19 | 39 | 2 | -154 |

按 score 排序: R=U > D=L。**但 R 和 U 因为 player_walk 太大 (4 步 / 2 步),step_cost 太高,A* 选 L**。

## 3. 优化方案

### 3.1 方案 A: 改 `mob_at` 加入 box/bomb 检查

**文件**: `Project/CODE/semantic_solver_port.cpp` L3474-3487

**当前**:
```c
if (is_wall(nb2.x, nb2.y)) continue;
...
if (is_wall(pp2.x, pp2.y)) continue;
```

**改为** (新增 box/bomb 障碍检查):
```c
if (is_wall(nb2.x, nb2.y)) continue;
if (is_occupied(nb2)) continue;  // box 或 bomb
...
if (is_wall(pp2.x, pp2.y)) continue;
if (is_occupied(pp2)) continue;  // box 或 bomb
```

`is_occupied` 已在 L4970-4979 定义 (检查 wall + box + bomb)。

**效果**:
- L 的 m1 从 3 变成 1 (只有西 (7,1) 可继续推)
- mobility=min(1, m2)=1
- L score=-154 不变,但 L 的 mobility 反映"推过去后只 1 个可推方向"

但**这不够** — L 仍然 step_cost=3 (最低),A* 仍会选 L。

### 3.2 方案 B: 在 score 公式加"push 后玩家摆位代价"

**文件**: `Project/CODE/semantic_solver_port.cpp` L3503-3515

**当前 score**:
```c
int sa = ca - h_after[da] * 4 + mobility[da];
```

**改为**: 加一个 `post_push_walk[da]` 项,估算 box 推到 nb 后,玩家绕到下次推位的曼哈顿距离:
```c
int post_push_walk[4] = {0, 0, 0, 0};
for (int d = 0; d < 4; ++d) {
    point nb(curr.b_pos.x + dr[d], curr.b_pos.y + dc[d]);
    if (is_wall(nb.x, nb.y)) continue;
    // 简化: 算 nb 周围 4 邻 (除推方向) 中,player 需走几步才能到 pp
    // 如果 nb 是边缘死区 (4 邻有 box/bomb 阻塞),post_push_walk 加大
    int reachable_pp = 0;
    for (int d2 = 0; d2 < 4; ++d2) {
        if (d2 == (d ^ 1)) continue;
        point pp2(nb.x - dr[d2], nb.y - dc[d2]);
        if (is_wall(pp2.x, pp2.y)) continue;
        if (is_occupied(pp2)) continue;
        reachable_pp++;
    }
    post_push_walk[d] = (reachable_pp >= 1) ? 0 : 4;  // 至少 1 个可站位 = 0,否则罚 4 步
}
// ...
int sa = ca - h_after[da] * 4 + mobility[da] - post_push_walk[da] * 2;
```

**对 idx 6 的影响**:
- L 推到 nb=(7,2),周围:北 * (bomb 占),南 A (box A 占),西 (7,1) 空,东 (7,3) 空
- reachable_pp (除 R 方向外):U/D 的 pp 是 box/bomb,跳过;L 的 pp (7,3) 是 box B 推走后的空地,OK
- 等下,**mob_at 的 rev 参数是 d^1 (反方向)**。L 推方向 d=2 (L), rev=3 (R)。所以 mob_at((7,2), R) 检查 d2!=3:
  - d2=0 (U): nb2=(6,2)=bomb, pp2=(8,2)=box A — 都不可用(改进版查 is_occupied)
  - d2=1 (D): nb2=(8,2)=box A, pp2=(6,2)=bomb — 都不可用
  - d2=2 (L): nb2=(7,1)=空, pp2=(7,3)=空(已推走) — OK
- 改进后 L 的 m1=1 (只有 L 可继续推)

但这**依然没解决 step_cost=3 vs R=11 的差距**。需要更激进改动。

### 3.3 方案 C: 改 `is_box_deadlocked_for_target` 加入 box/bomb 识别(推荐)

**文件**: `Project/CODE/semantic_solver_port.cpp` L5011-5057

**当前**: `is_dead_end` (L4981) 和 `is_box_deadlocked_for_target` (L5011) 只看墙,不看 box/bomb。

**改 `is_dead_end`** 让它把 box/bomb 当作"硬障碍"(不可推不动):
```c
bool SemanticSolver::is_dead_end(point p) {
    int block_count = 0;
    int wall_count = 0;
    // ... 现有墙检查 ...
    // 新增:把 box/bomb 也算 hard block
    for (int d = 0; d < 4; ++d) {
        point nb(p.x + dr[d], p.y + dc[d]);
        if (is_wall(nb.x, nb.y) || is_occupied(nb)) {
            block_count++;
        }
    }
    if (block_count >= 2) {
        // 任意 2 个相邻方向被墙/box/bomb 阻塞 = 死区
        if ((block_at_up && block_at_left) || ...) {
            return true;
        }
    }
    // ...
}
```

**对 idx 6 的影响**:
- L 推 box 到 (7,2),`is_box_deadlocked_for_target((7,2), T1)` 调用 `is_dead_end((7,2))`
- (7,2) 周围:北 * (bomb), 南 A (box), 西 -, 东 -
- block_count = 2 (北 bomb + 南 box)
- 检查"是否相邻方向都被 block":北+南 是对角不是相邻;北+西 不相邻;实际不是 corner
- 但 block_count=2 ≥ 2 + 有 box/bomb,应该触发某种惩罚

**最简改法**:`is_dead_end` 里如果 `block_count >= 3` (3 个 wall/box/bomb),返回 true。

对 idx 6:
- L 的 nb=(7,2) 周围:北 bomb + 南 box + 东 box B 已推走(空) = 2 block
- U 的 nb=(6,3) 周围:北 # 墙 + 南 box B 推走 + 西 bomb + 东 player 走了 = 2 block
- R 的 nb=(7,4) 周围:北 @ player + 南 # 墙 + 西 box B 推走 + 东 # 墙 = 2 block (#墙 + #墙,这个已经 dead)
- D 的 nb=(8,3) 周围:北 box B 推走 + 南 # 墙 + 西 box A + 东 - = 2 block

**结论**:4 个方向 `is_dead_end` 都可能返回 true,需要更精细的逻辑。

### 3.4 方案 D(最推荐):在 A* expand 加"无进展剪枝"

**文件**: `Project/CODE/semantic_solver_port.cpp` L3552-3564

**思路**: 如果 box 推到 next_box 后,player 必须 walk 至少 N 步才能再次接近 box(GOAL_H 几乎不变),这种 push 应该降权或剪枝。

**当前** (L3552): 只剪 `is_box_deadlocked_for_target` 的 box。

**新增**: 算 `next_box` 推过去后,玩家到 next_box 周围任意可达 pp 的最短 walk。如果 walk > THRESHOLD(比如 3),且 GOAL_H 没减少,跳过。

```c
// 计算 next_box 周围可达 pp 数量 (含 box/bomb 障碍)
int reachable_pp_after = 0;
int min_pp_walk = 999;
for (int d2 = 0; d2 < 4; ++d2) {
    point pp2(next_box.x - dr[d2], next_box.y - dc[d2]);
    if (is_wall(pp2.x, pp2.y)) continue;
    if (is_occupied(pp2)) continue;
    // 跑 mini-BFS 从当前 player 到 pp2 (绕开 box B 在 next_box)
    // ...
    reachable_pp_after++;
    if (walk < min_pp_walk) min_pp_walk = walk;
}

// 如果 push 后玩家绕路 > 4 步,或者 reachable_pp_after < 1,降权
if (min_pp_walk > 4 && GOAL_H(next_box) >= GOAL_H(curr.b_pos)) {
    continue;  // 跳过这个方向
}
```

**对 idx 6 的影响**:
- L: next_box=(7,2),reachable_pp_after 计算:周围可站位 (除 R 外) 只有 L 的 pp (7,3) OK (box B 已推走)。U/D 的 pp 都是 box/bomb。reachable_pp_after=1。min_pp_walk 算 player 当前位置 raw(7,4) 到 (7,3):1 步 (走 L)。但 (7,3) 是 box B 推走后的位置,player 走到那后下一步又要绕 (7,1) 才能继续推 L。这个 walk chain 比 4 步长。
- R: next_box=(7,4),reachable_pp_after:周围可站位只有 L 的 pp (7,3),但 (7,3) 是 box B 推走前位置,player 需绕路 4 步。reachable_pp_after=1,min_pp_walk=4。不跳过(等于阈值)。

**改阈值**: 把 `min_pp_walk > 2 && GOAL_H 几乎不变` 触发降权:
- L: min_pp_walk 实际 = 玩家到 (7,3) 1 步 + (7,3) 到 (7,1) 摆位 = 3 步 > 2,GOAL_H 不变 → 跳过 L
- R: min_pp_walk = 玩家到 (7,2) 4 步 > 2,GOAL_H 不变 → 也跳过 R
- U: min_pp_walk = 玩家到 (8,3) 2 步,OK
- D: min_pp_walk = 玩家到 (6,3) 2 步,OK

**结果**: L 被剪枝,U/D 选一个。但实际 box B 推到 (6,3) 或 (8,3) 后,后续路径也要验证 — 但至少不会来回振荡。

## 4. 推荐实施步骤

### Step 1: 加 `is_occupied` 检查到 `mob_at` (方案 A,低风险)

**改动**: L3481-3483 加 `is_occupied` 检查。

**效果**: mobility 反映 box/bomb 真实障碍,但 step_cost 不变。

**风险**: 低。改动小,只影响 sort 顺序。

### Step 2: 加 `is_dead_end` 扩展 box/bomb (方案 C,中风险)

**改动**: `is_dead_end` L4981 函数加 box/bomb 检查。

**效果**: 死区识别更准确,能剪掉明显死路。

**风险**: 中。需要谨慎定义"block_count"的 corner 判定。

### Step 3: 在 A* expand 加 push 后 walk 估算 (方案 D,高收益高风险)

**改动**: L3552 附近加 min_pp_walk + GOAL_H 不变惩罚。

**效果**: 直接消除"推过去后又得绕回来"的来回振荡。

**风险**: 高。需要在每次 expand 跑 mini-BFS,影响性能。阈值需要调。

## 5. 量化收益

按当前 box B 链路 idx 6+10 来回振荡 5 步,节省 5 步:
- 物理时间: 5 步 × 5ms/ISR = **25 ms**
- 占总 9155 ms: **0.27%**
- 占 box B 链路 52 步: **9.6%**

**优先级**:低。建议先做 Step 1 + Step 2 验证逻辑,再考虑 Step 3。

## 6. 排查经验

**为什么这次排查比之前更扎实**:
1. 之前分析只看 path,没看 source code。这次直接定位 L3504-3515 score 公式
2. 之前没意识到 `mob_at` 只查墙不查 box/bomb — 这是关键隐藏 bug
3. 之前没意识到 idx 6 时 player 已在 box 东侧,step_cost=3 让 solver 必然选 L
4. `CLASSIC_BFS_CACHE=1` 让 GOAL_H 反映"无 box 规避"距离,导致 h_after 估算偏低

**教训**(可写进 agent memory):
- 评估推箱方向选择,要看 (1) player 当前站位 (2) 推到 nb 后玩家站位 (3) 后续 1-2 步推箱所需摆位,不能只看 h_after + mobility
- `mob_at` 这种 helper 函数**只查墙不查 box/bomb** 是隐藏假设,改动时要意识到
- `PLAN_COST_INITIAL_WALK_FACTOR` 让首次 push 偏好"零 walk"方向,但没考虑后续摆位
