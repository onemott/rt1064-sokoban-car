# P2 (B1) 可行性专项分析 —— 按箱向量缓存 + walk 分离

> 状态：**第 1 轮自研分析**（将交由独立 agent 审判，见本文档末尾"待审判问题"）。
> 目标：证明"箱可达性(能否推到 target)与 player 起点解耦"这一核心假设是否成立，
> 进而判定"把 `s_subtask_cache` 键从含 player 改为按箱向量、分离 walk 段重算"是否不降质、可落地。

---

## 1. 待验证的核心假设（B1 的前提）

> **假设 H**：`solve_subtask_by_pos(box_pos, target)` 的"结果箱位置 / 可达性(是否 success)"，
> 与传入的 `player` 起点**无关**；只有走位(walk)动作序列随 player 变化。

若能证明 H，则 cache 可按 `(box_pos, target, other_boxes)` 命中"箱可达性 + 推箱轨迹"，
仅对 walk 段按 player 重算，从而大幅提升跨轮命中率。

---

## 2. 代码事实（决定 H 是否成立）

### 2.1 A* 状态空间是 4D `(box, player)`，初始态含 player

`StateNode`(3783-3792) 存 `b_pos` 和 `p_pos` 两个坐标；初始节点是
`{box_pos, player}`（4966-4969 `node_pool[n] = {..., box_pos, player, ...}`）。
`VIS_SET_BEST(box_pos.x, box_pos.y, player.x, player.y, ...)`（5038）把初始态写入 visited。
**→ 搜索结果显式依赖初始 player。**

### 2.2 推箱动作要求 player 先走到 push 位

`build_segment_push_candidate`（5079-5148）：
- 若 `!(sim_player == push_pos)`（5113），必须 `bfs_path(sim_player, push_pos, obstacles)`（5119-5120）走一段 walk。
- **walk 的障碍集 = `other_boxes + sim_box`（5115-5118）**，其中 `other_boxes` 是**除 start_pos 外所有 active box**（4282-4284；缓存键 4148-4155 也按此收集）。

**→ player 不在 push 位时，必须能"绕过其他箱走到 push 位"，否则该推箱动作不可行。**

### 2.3 可达性定义：`success` = 存在一条 (box,player) 状态链到 `(target, *)`

- 最终判定依赖 `sim_box == target_pos`（5144）或 A* 主循环的 goal 判定。
- 中间每一步都要求 walk 可行（5119-5121 `if (walk.empty()) return false`）。

---

## 3. 对 H 的判定：**H 不成立（player 会影响箱可达性）**

### 3.1 反例：player 被其他箱"封锁"在 push 位之外

场景：某 box B 要往左推，push 位在 B 左侧。但 B 左侧的 walk 通道被**另一个 active box C** 挡住，
而 player 起点在 C 的另一侧（无法绕过 C 到达 push 位）。
- 若 player 起点恰好在 push 位附近 → walk 段短，可达。
- 若 player 起点在 C 阻挡侧 → 该推箱不可行，`success=false`。

**同一 (B, target, other_boxes)，仅 player 起点不同 → 可达性不同。H 直接不成立。**

### 3.2 更本质：障碍集含"其他 active box"，而 player 是绕过它们的关键

`player_obs_grid`（5040-5052）把 `other_boxes` 当 player 无法穿越的障碍。player 的起点决定了
它能否在"不撞箱"的前提下到达任意 push 位。**箱可达性 = f(箱布局, 墙, player 可达区)**，
player 可达区随起点变化。所以"可达性独立于 player"在含有多个 active box 时**在数学上不成立**。

---

## 4. 修正后的可行方案（B1'：不依赖 H）

既然"箱可达性"不能与 player 解耦，那么唯一能安全缓存的是**不涉及 player 走位的部分**。
但 A* 的每次 push 都内嵌 walk（player 一定要动），所以**无法把 walk 从结果里剥离**。

### 方案 B1'（弱化版）：只缓存"单箱子任务在相同 player 下的结果"，靠扩大容量 + 提高命中

- 保持 cache 键含 `player`（现状 4218 已含），**不企图解耦**。
- 只通过 **B2 扩容**（16384→32768）减少环形 evict，让"同 player、同 (box,target)"在更长时间内命中。
- **收益有限**：跨轮 player 必变（每推一箱 player 更新），所以跨轮命中率天然低；B1' 主要改善**轮内**命中（cost 矩阵内多次同 (box,target) 复用，以及 joint 递归里同态复用）。

### 结论：B1 （解耦）**不可行**；B1'（仅扩容）**可行但收益有限**

---

## 5. 收益重新评估

- **B1 原始设想**（跨轮复用可达性）：**不可行**，因为 player 影响可达性。
- **B1'（扩容）**：与 B2 重叠，主要收益在**轮内**，不是跨轮。边际价值低。
- **真正值得做**的仍是 P0-A（BFS 目标表复用，纯墙，与 player 无关）**不受本次结论影响**——BFS 目标表本来就与 player 无关，才是真正的"墙不变收益"。

---

## 6. 待审判问题（交给独立 agent）

1. 我的反例（3.1）是否成立？是否存在"player 起点不影响箱可达性"的更弱、但有用的分离？
2. 缓存键里的 `player_pos` 是否真的会让"同 (box,target) 仅 player 变"的跨轮调用 miss？（4218 已确认含 player）
3. 是否有**不改变 A* 结果**的、能跨轮复用箱可达性的等价变形（非暴力解耦）？
4. B1'（仅扩容）的边际收益是否低到不值得立项？还是说"轮内命中"在 joint 递归里其实很可观？
5. 我的"walk 障碍含 other_boxes，故可达性依赖 player"推理是否漏了"other_boxes 在 A* 内部可能被移动"这个点？（即 A* 内部 player 会动作，other_boxes 是否恒定）