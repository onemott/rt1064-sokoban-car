> ⚠️ **v30_port 已彻底废弃 (2026-06-23)**
>
> 本调查报告中关于 v30_port scaffold 的部分已成历史. v30_port 移植的是 `route_plan_solver_ahead.cpp` (PC DFS 版), 跟用户口中"实战难图能解"的 baseline `frommao_Project/Project/CODE/semantic_solver_port.cpp` (decision_* 贪心版) 不是同一套算法.
>
> commit `chore(solver): 彻底废弃 v30_port 模块 + 归档 v30 旧计划` 已物理删除 `semantic_solver_v30_port.{h,cpp}` + 所有 sdbg_v30_* 命令 + 工程文件引用 + 旧 v30-iter-dfs-* 计划归档到 `_archived/`.
>
> 本报告保留作历史记录, **第 7.4-7.14 节关于 frommao decision_* + semantic_preid_* 移植的调查结论仍然有效**, 是 Phase 0-7 移植的依据.

---

# v30 / frommao 强算法移植 —— 阶段性调查报告 (2026-06-22)

> 目的: 在 API 额度紧张暂停动手前, 把当前调查结论凝练成一份"下次会话直接接着推进"的资料.
> 本次只做侦查, **未改动任何源代码**.
> 调查对象:
> - 我们: `Project/CODE/semantic_solver_port.{cpp,h}` (10948 + 1075 行)
> - 我们: `Project/CODE/semantic_solver_v30_port.{cpp,h}` (1766 + 330 行) —— 移植 scaffold
> - 参考: `D:\Desktop\RTT1064V8\frommao_Project\Project\CODE\semantic_solver_port.{cpp,h}` (12922 + 1087 行) —— mao 同学比赛版
> - 原始: `D:\Desktop\RTT1064V8\frommao_Project\route_plan_solver_ahead.cpp` (1857 行) —— mao 同学的离线 PC 参考算法

---

## 一、最重要的发现 (TL;DR)

1. **当前 `semantic_solver_v30_port` 是个"死代码"**:
   - 整 1766 行算法主体 (含 `searchStatePlan` DFS + `chooseBombForBox` 三段启发式) **已完整移植** 自 `route_plan_solver_ahead.cpp`, 跟参考算法 1:1 对齐.
   - **但生产 `solve()` 路径完全不调用 v30**. v30 只能从 sdbg 调试命令 (`sdbg_v30_test/graph/bomtable/solve`) 进入, 比赛跑路时走的还是 v23 老算法.
   - 头注释里宣称的"4 档细分宏可 stub 化"是骗人的 —— `.cpp` 里只有最外层 `#if V30_ENABLED`, 4 档细分宏在 .cpp 中 **零引用**, 只用作 printf 字面值.
   - 爆炸退化为 1×1 (跟当前比赛 `BOMB_BLAST_RADIUS=0` 一致, 不算 bug).
   - `bomb_table` 是半成品: `new_nodes / new_edges` 永远为 0, 查询时还得现场 rebuild G_base, 预处理表只省了"枚举内墙"这一步.

2. **关键认知调整**: `route_plan_solver_ahead.cpp` 和 `frommao_Project/Project/CODE/semantic_solver_port.cpp` **是两套完全不同的实现**:
   - `route_plan_solver_ahead.cpp` (1857 行, PC 离线版): 用 **DFS 状态空间搜索** `searchStatePlan` 找解, 含 `dead_states` / `rejected_actions` 回溯剪枝.
   - `frommao_Project/.../semantic_solver_port.cpp` (12922 行, 单片机版): **没有任何 DFS**, 而是用 **静态节点图 + bomb_delta 预处理表 + 贪心评分循环** 实现"难地图能力", 含整个 **PreID 阶段** (Phase1 之前预炸).
   - v30_port scaffold 选择移植的是 **PC 离线版** (DFS 风格), 但 mao 上单片机的实际算法是 **frommao Project 版** (decision_* + preid 风格). 二者风格大相径庭.

3. **"它的算法在箱子的观察阶段是进行了每个箱子和目的地的观察"** —— 完全确认:
   - `route_plan_solver_ahead.cpp` 不做观察 (PC 版没硬件), 它通过 **bipartite 完美匹配** 来"在不知道 ID 的情况下保证可解" → 然后再让人喂 mapping.
   - `frommao_Project/.../semantic_solver_port.cpp` 同样跑 `plan_next_semantic_observation`, 但 **入口不调 closure**, 把 `apply_semantic_closure_inference` 顶部加了 23 行 `all_verified` guard 把闭包锁成"全验证完才允许调" (等于死代码), `infer_closure_unique_semantic_slots` 整个被 `#if 0` 包死. 注释明确写"phase1 必须观察".
   - 我们在 `plan_next_semantic_observation` 入口主动调 closure + `has_pending` 早返回 (cpp:4580 / 4593-4604), 是我们独有的速度优势.

---

## 二、frommao 强在哪 (难地图能力, 7 条核心机制)

均位于 `frommao_Project/Project/CODE/semantic_solver_port.cpp`:

| # | 机制 | 行号 | 一句话 |
|---|---|---|---|
| 1 | **`DecisionGraph` 静态节点图** | .h:715 + cpp:5954 `decision_build_graph` | 5 类 cell (WALL/FREE/**HORIZ**/**VERT**/TRAP), 把"可推方向"编码为边方向, 解决"看似可达实际推不过去" |
| 2 | **`DecisionBombDelta` + `DecisionBombTable` 预处理** | .h:729-742 + cpp:6181 `decision_build_bomb_delta` / cpp:6295 `decision_build_bomb_table` | 全棋盘每个可炸墙的"图变化增量"一次性算完, 后续 O(1) 查 |
| 3 | **图缓存 + 哈希失效** | cpp:5790 `decision_compute_cache_hash` / 5812 `decision_ensure_cache` | 同图状态多次复用, 重建摊薄 |
| 4 | **`semantic_preid_run_loop` PreID 阶段** | cpp:7398 | Phase1 之前**先用炸弹修好图**, 让"无论后续识别成什么 ID 排列" → 都至少存在完美匹配. 受 `ENABLE_SEMANTIC_PREID_PLANNING=1` / `MAX_ITER=16` / `MAX_BOMBS_USED=16` 控制 |
| 5 | **`semantic_preid_pick_bomb_candidate` PreID 评分** | cpp:6619 + 配合 cpp:6365 `decision_score_delta_expansion` + cpp:6449 `decision_delta_bridges` | 评分指标 = "炸完后新增多少 box→target 配对可达", 不是只看"路径上是否有墙" |
| 6 | **`decision_rank_phase2_tasks` 任务图序重排** | cpp:6552 | Phase2 用 graph 距离而非曼哈顿距离排 box 推送顺序, 避开"先做 A 反而把 B 堵死" |
| 7 | **物理 vs 图可达双判** | `semantic_preid_evaluate_physical_reachability` | 仅图可达不够, 还要确认 player 物理走得到 |

而 `route_plan_solver_ahead.cpp` 的对应能力 (DFS 风格, PC 版):
- `buildGraph` / `classifyCell` / `canMerge` / `pushAllowed` (L213/226/233/245)
- `pushableWallsForBomb` (L659)
- `chooseBombForBox` + `betterBombChoice` 统一比较器: **direct unlock 总赢 gain; gain 用 `box_gain*2 + target_gain`** (L696/712)
- `searchStatePlan` DFS + `dead_states` + `rejected_actions` (L888)
- `solvePreIdentification` + `evaluateUnknownReachability` (bipartite 完美匹配判定, L1020-1175)
- bitmask DP `solveMultiBox` 找最优推箱顺序 (L559)

---

## 三、我们强在哪 (速度优化 + 闭包推断, 7 条)

均位于 `RTT1064V8_4-move-vision-0425/Project/CODE/semantic_solver_port.cpp`:

| # | 机制 | 位置 | 效果 |
|---|---|---|---|
| 1 | **闭包推断早调用** | cpp:4580 (`plan_next_semantic_observation` 入口主动调 closure) | phase1 中段就能触发推断 |
| 2 | **`has_pending` 早返回** | cpp:4593-4604 | closure 收敛后, 跳过整套 obstacles + A* 循环 |
| 3 | **`apply_semantic_closure_inference` 无前置 guard** | cpp:4422 | 跟 frommao 删除 23 行 `all_verified` guard, 真正能省 1-2 次观察 |
| 4 | **`SOLVER_BFS_EARLY_EXIT 1`** | .h:382 | 找到目标即终止, 不全图泛洪 (profiling 实测 BFS 占 ~39%, -25%) |
| 5 | **`SOLVER_BESTG_USE_DTCM 1`** | .h:339 + cpp 3KB 表迁 DTCM | best-g 表 DTCM 化 (实测仅 0.3-0.6%, 但零成本) |
| 6 | **`SOLVER_PROFILE_SEGMENTS`** | .h:347 | 分段计时基础设施 (`sdbg_prof`) |
| 7 | **`CLASSIC_USE_FULL_LOOKAHEAD` + `classic_try_fast_cost` 真接通** | .h:389 + cpp 多处调用 | 我们多处复用 fast-path, frommao 只 2 处 (相当于他那边接但没真用) |

补充: BFS 缓存 `s_cached_goal_target` + `goal_dist_tbl` 两边都有, 但我们的 fast-path 命中链更长.

---

## 四、v30_port scaffold 现状清单

5 档宏 (`.h:53-61`):
```
V30_ENABLED              = 1
V30_GBASE_ENABLED        = 1
V30_BOMB_TABLE_ENABLED   = 1
V30_BRIDGE_BOMB_ENABLED  = 1
V30_SEARCH_ENABLED       = 1
```

**注: 后 4 档在 .cpp 中实际未引用**, 改它们不会改变行为, 仅供 printf 显示用.

| 模块 | 行 (v30_port.cpp) | 状态 | vs ahead.cpp |
|---|---|---|---|
| `v30_classify_cell` / `can_merge` / `push_allowed` | L115/136/150 | ✅ 完整 | L213/226/233 |
| `v30_build_graph` (G_base) | L166 | ✅ 完整 (含 node-overflow-fix 守卫) | L245 |
| `v30_shortest_path` / `v30_reachable_nodes` | L275/337 | ✅ 完整 | L328/364 |
| `v30_split_map` / `v30_parse_problem` | L381/435 | ✅ 完整 (含 `@` 处理 fix) | L406/422 |
| `v30_with_dynamic_obstacles` | L518 | ✅ 完整 | L506 |
| `v30_explosion_removed_walls` | L589 | ⚠️ **写死 1×1**, 注释提醒"改 3×3 替换此段" | L634 (通用 radius) |
| `v30_apply_explosion` | L607 | ✅ 完整 | L649 |
| **`v30_build_bomb_table`** | L635 | 🟡 **半成品**: `new_nodes/new_edges` 永远 0, 没存"炸完图怎么变" | (mao 也没独立 struct) |
| `v30_pushable_walls_for_bomb` | L684 | ✅ 完整 (含 SDRAM 堆图 fix) | L659 |
| `v30_better_bomb_choice` / `v30_choose_bomb_for_box` | L756/781 | ✅ 完整 | L696/712 |
| `v30_solve_step` / `v30_solve_multi_box` (bitmask DP) | L1004/1051 | ✅ 完整 (n≤5 早退, RT1064 SRAM 限制) | L537/559 |
| **`v30_search_state_plan`** DFS | L1437 | ✅ **完整 1:1 移植** (双分支 + dead_states + 排序) | L888 |
| `v30_solve_with_bombs` | L1654 | ✅ 完整 + fallback solve_multi_box | L1014 |
| `v30_run_on_map` / `v30_dump_graph` / `v30_dump_bomb_table` | L1703/1728/1747 | ✅ 完整 | wrap |
| **未移植**: `rejected_actions` / `rejected_plans` (interactive review 用) | — | ❌ | L789-826 |
| **未移植**: PreID 阶段 (bipartite matching) | — | ❌ | L1020-1175 (ahead 版) |
| 接入点 | `semantic_solver_port.cpp` L8402-8426 | ❌ **只 printf, 不真调用 v30** | 注释明确写 "v30.1 任务" |

---

## 五、本次最关键的决策点 (下次会话首先要拍板)

### Q1: 走哪条路线?

| 选项 | 描述 | 优 | 缺 |
|---|---|---|---|
| **A. 续完 `v30_port` scaffold + 接入 solve()** | 把 v30 死代码激活, 在 solve() 主循环替换 try_chain_bomb_unlock / classic 那一段 | scaffold 大部分已 1:1 移植完, 完成度 ~80% | 走的是**离线 DFS 风格** (路径 ① ahead.cpp), 跟 mao 单片机实际用的**节点图+bomb_table 风格** (路径 ② frommao Project) **不是同一套算法**. 移植完了也只是 PC 版强算法, 不是 mao 单片机版强算法. |
| **B. 抛弃 v30_port, 直接把 frommao Project 的 `decision_*` + `semantic_preid_run_loop` 整套塞进我们的 semantic_solver_port** | 用预编译宏 `ENABLE_DECISION_GRAPH` / `ENABLE_PREID_PLANNING` 隔离, AB 实验 | **是 mao 单片机实战版**, 是真正"它能解我们解不了的难图"的同款代码. 与我们的 closure 早退完全不冲突, 互补性最强. | 工作量更大 (要移植 ~3000 行 decision_*+preid_* 代码进我们 cpp), v30_port 那 1766 行成为废墟. |
| **C. 混合**: 用 frommao Project 的 `decision_*` 数据结构 + 我们 v30_port 已有的 `v30_classify_cell/can_merge/push_allowed` (一致), 移植 preid 但不移植 DFS | 工程量中等, 各取所长 | 需要重新设计接入点 | — |

**推荐**: **方案 B**. 理由:

1. 用户原话: "比我们当前的算法表现还要优异, 我们当前的算法解决不了的地图它都能够解决" —— 这个"它"指的是 frommao 在单片机上跑的版本, 即 `frommao_Project/Project/CODE/semantic_solver_port.cpp`. v30_port 移植的 `ahead.cpp` 是 PC 离线版, 强归强但不是 mao 实战版.
2. frommao Project 没有 DFS, **全是贪心+预处理表**, 移植难度反而比 DFS 低 (DFS 要管 RT1064 栈 / dead_states 内存).
3. 跟我们的 closure 早退完全正交, 不会"破坏我们的长处".
4. 现成的代码: frommao 已经处理完所有"单片机限制" (SDRAM 堆 / 数组上限 / 缓存哈希), 我们直接照搬即可.

**v30_port 怎么处理**: 不删, 保留 `V30_ENABLED 0` 默认关闭, 作为"PC DFS 算法离线对照基线", 万一 frommao Project 那套出问题, 还有这个 fallback 可以 sdbg 跑.

### Q2: 接入策略 (假设走方案 B)?

预编译宏分级控制:
```c
// semantic_solver_port.h 顶部新增
#define ENABLE_DECISION_GRAPH      1   // 总开关: 静态节点图 + bomb_delta + cache
#define ENABLE_PREID_PLANNING      1   // PreID 阶段 (依赖 DECISION_GRAPH)
#define ENABLE_PHASE2_GRAPH_RERANK 1   // Phase2 任务图序重排 (依赖 DECISION_GRAPH)
// 现有的 closure-at-entry 早退保留无条件开
```

3 级 AB:
- `(0,0,0)` = 完全回退到当前行为 (zero diff)
- `(1,0,0)` = 只装 decision_graph 数据结构, 不接入任何决策路径 → 验证编译 / 内存 / cache 正常
- `(1,1,0)` = 启用 PreID → 验证难地图能解
- `(1,1,1)` = 启用 phase2 重排 → 验证简单地图不退步

---

## 六、深度调查 (2026-06-22 第二轮, 3 个 Explore agent 并行)

### 6.1 关键宏对照 (Agent 1 结论)

| 宏 | 我们 | frommao | 处置 |
|---|---|---|---|
| `BOMB_BLAST_RADIUS` | 0 | **0** (一致) | **不用跟随**, 保持现状; 我们的 #if 自动跟随 7 系数机制是独家增强, 保留 |
| `ENABLE_SEMANTIC_PREID_PLANNING` | 无 | **1** | **必须新增** |
| `SEMANTIC_PREID_MAX_ITER` | 无 | **16** | 必须新增 |
| `SEMANTIC_PREID_MAX_BOMBS_USED` | 无 | **16** | 必须新增 |
| `SEMANTIC_PREID_MIN_REMAINING_BOMBS` | 无 | **0** | 必须新增 |
| `SEMANTIC_PREID_MAX_BOMB_COST` | 无 | **120** | 必须新增 |
| `ENABLE_SEMANTIC_OBSERVE_SKIP` | 已删除 (用 closure 早退替代) | 1 | **不恢复** (我们的方案严格更优) |
| `DECISION_MAX_NODES` | 无 | **enum = 192** (= 12×16) | 必须新增 (enum 形式) |
| `DECISION_MAX_NODE_EDGES` | 无 | 32 | 必须新增 |
| `DECISION_MAX_DELTA_EDGES` | 无 | 96 | 必须新增 |
| `DECISION_MAX_BLAST_TILES` | 无 | 25 | 必须新增 |
| `DECISION_MAX_BOMB_DELTAS` | 无 | **192** | 必须新增 |
| `DECISION_MAX_REACH_NODES` | 无 | **192 + 25×(MAX_BOXES+1) = 617** | 必须新增 |
| `DECISION_NEW_NODE_BASE` | 无 | **1000** | 必须新增 (sparse id 编码) |
| 我们独有: `SOLVER_BFS_EARLY_EXIT` / `SOLVER_BESTG_*` / `SOLVER_PROFILE_SEGMENTS` / `CLASSIC_USE_FULL_LOOKAHEAD` | 全留 | 无 | **保留我们的**, frommao 没有这些性能增强 |

**重大发现**: `BOMB_BLAST_RADIUS=0` 在 frommao 也是 0, 两边比赛规则一致, **不需要为了移植改这个**.

### 6.2 移植代码量 + 行号清单 (Agent 2 结论)

精确行号区间 (源: `frommao_Project/Project/CODE/semantic_solver_port.{h,cpp}`):

**.h 移植块** (约 250 行):
- 5 个 PreID 宏 (L73-76)
- `PreIdReachabilityReport` (L664-673, ~1.1KB struct)
- `PreIdBombCandidate` (L675-685, ~1.1KB struct)
- DECISION enum (L687-695)
- `DecisionCellType` enum (L697-703)
- `DecisionNode` struct (L705-713, 268B/node)
- **`DecisionGraph` struct (L715-722, ~53KB)** — 必须 SDRAM
- `DecisionEdge` / `DecisionBombDelta` (L724-736, ~840B/delta)
- **`DecisionBombTable` (L738-742, ~162KB)** — 必须 SDRAM
- Cache 成员声明 (L744-747, 21B)
- 7 个 PreID 函数原型 (L841-856)
- 26 个 decision_* 函数原型 (L857-928)

**.cpp 移植块** (约 2500 行):
- ctor/dtor cache 初始化 (L1555-1558 + L1593-1600)
- **leaf helpers** (~250 行): `_classify_cell`, `_merge_allowed`, `_push_allowed`, `_node_index`, `_node_for_cell`, `_grid_is_wall`, `_compute_cache_hash`, `_invalidate_cache`, `_add_graph_edge`, `_graph_has_edge`, `_node_in_set`, `_delta_overlaps`, `_delta_pushable_from_reach`, `_find_bomb_delta`
- **graph builders** (~400 行): `_build_graph` (L5954-6030), `_collect_reachable` (L6032-6067), **`_collect_reachable_with_deltas` (L6069-6144)** ← 增量 BFS 关键, `_graph_distance` (L6146-6179), `_build_bomb_delta` (L6181-6293), `_build_bomb_table` (L6295-6320), `_score_delta_expansion` (L6365-6435), `_delta_bridges` (L6449-6550), `_ensure_cache` (L5812-5850)
- **phase2 重排** (~70 行): `decision_rank_phase2_tasks` (L6552-6617)
- **PreID 5 件套** (~190 行): `_augment_match` (L5614-5636), `_evaluate_reachability` (L5638-5710), `_evaluate_physical_reachability` (L5712-5758), `_log_report` (L5760-5779), `_candidate_rejected` (L5781-5788)
- **PreID 主体 (重)**:
  - `semantic_preid_pick_bomb_candidate` (L6619-7396, **778 行**, 含内嵌 lambda)
  - `semantic_preid_run_loop` (L7398-7587, **189 行**)

**接入点 (~10 行)**:
- `select_phase2_box_task` 调 `decision_rank_phase2_tasks` (L5174-5180)
- `solve()` 在 phase0 后 phase1 前调 `semantic_preid_run_loop` (L10052)

**SDRAM 估算**: cache 常驻 ~215KB (53+162) + 临时峰值 ~53KB = **总需 SDRAM heap ≥ 320KB**.

**栈风险**: `semantic_preid_run_loop` 局部声明 `DecisionBombDelta applied_deltas[MAX_BOXES]` = 16×840B ≈ **13KB on stack** — 这是最大栈风险点, 移植时**必须改成 solver_malloc 堆分配**.

### 6.3 方案 B vs 方案 C 评估 (Agent 3 结论)

**结论: 方案 B 完胜方案 C**. 关键发现:

1. **`V30Graph` 跟 `DecisionGraph` 是两套不兼容的设计哲学**:
   - V30Graph `cell_node[r][c]` = **dense idx 0..N-1** (单表)
   - DecisionGraph `cell_node[r][c]` = **sparse cell-id = r*16+c** + 额外 `node_index_by_cell[r][c]` 才是紧凑 idx (双表)
   - 这套 sparse 编码是为了支持 **DECISION_NEW_NODE_BASE=1000+ 的虚节点**, 让 `decision_collect_reachable_with_deltas` 在不重建 graph 的情况下 BFS "假设这些墙都炸了"
   - **v30 没有这个增量 BFS 能力**, 这是 frommao 算法的核心机制

2. **`V30BombDelta::new_nodes/new_edges` 全是 placeholder**, 注释承认未填. 而 `decision_build_bomb_delta` 用 130 行真把 edges 算出来. 这是 preid 性能的关键, 必须从头写, **没法借用 v30**.

3. **`V30_MAX_NODES=64` vs `DECISION_MAX_NODES=192`**: 赛场 12×16=192 格, 极端碎图单格一节点 = 192. v30 上限 64 容易踩坑 (v30 自己加了 overflow-fix 补丁承认"碎图退化为该 box 不可解"). 要升到 192 → `V30Node::cells[256]` 内存爆炸 (64 个 = 65KB, 192 个 = 196KB) → 必须改成 frommao 那种 "不存 cells" 设计 → **等于把 V30Graph 改成 DecisionGraph**.

4. v30 `push_allowed(TRAP)` 返回 0, frommao `decision_push_allowed(TRAP)` 走 default 返回 true (实际等价是因 build_graph 兜底). 不能复用同名函数.

5. v30 `pushable_walls_for_bomb` 是 "重 BFS+重 build" 路线, frommao `delta_pushable_from_reach` 是 "查表+增量" 路线, 抽象层级完全错配.

**净结论**: 方案 C 试图复用 v30 的 `build_graph + classify/merge/push`, 表面上能省 200 行, **实际**要写更多桥接代码 (V30Graph ↔ DecisionGraph 翻译, sparse/dense id 转换, V30Node 重构), **净增几百行 + 高风险**.

**走方案 B, v30_port 保留作 sdbg 独立调试工具** (`sdbg_v30_test/graph/bomtable/solve`) 不动, 但不复用其底层数据结构.

---

## 七、最终拍板信息汇总

### 7.1 用户已拍板 (本次会话)

| 问 | 答 |
|---|---|
| 路线 | **先看本节调查结论再决定** → 调查证实 **方案 B 完胜** |
| Phase1 观察策略 | **保留我们 closure 早退** ✓ |
| 分阶段提交 | **7 阶段分 commit** ✓ |

## 7.4 我们求解时间为何能大幅缩短 —— 方法论复盘 (2026-06-22 用户提醒后补)

之前的报告把"我们的优势"列成 7 条孤立清单, 用户提醒后重读最近 14 个 commit + 3 份 plans 文档, 发现这是**一条有方法论的优化链**, 而不是堆砌. 融合方案必须建立在这条方法论之上才能"扬长".

### 7.4.1 6-20~6-22 优化链时间线

**Day 1 (06-20) `ac12457` —— A* 内存分配优化** (实测降至原 1/3)
- 真瓶颈不是 open_list 线性扫描 O(n²), 而是 `StateNode` 内嵌 `SimpleVector<Action> path` 每次 push_back 走 `solver_malloc/free + 深拷贝`
- 重构: `path` 改成 `parent 索引 + 动作段切片`, 终点回溯重建; `OpenEntry` 内联排序键, POD 化, 连续内存 cache 友好
- 还内联了 `get_neighbors` (去每格 malloc) + 障碍改 `player_obs_grid` 查表 + BFS 队列 static 定长
- **核心发现: 嵌入式上 malloc 是真正的隐性热点, 不是算法复杂度**

**Day 2 (06-21) `4779b4a` + `9422d75` —— profiling 工具 + BFS 早停**
- 先做 `SOLVER_PROFILE_SEGMENTS` 编译期 profiling (DWT->CYCCNT, 5 段)
- 量化定位: BFS 占 ~39% → 玩家可达 BFS 改成"发现 ≤4 个候选推位即停, 不再泛洪"
- 硬件实测: map_box **6.33s → 4.77s (-25%)**, BFS 段 **1502M → 457M cyc (-70%)**
- **核心方法: 先量化再优化, 跟瞎猜区分开**

**Day 2 (06-21) `2be20da` —— A/B 实验后保留旧基线**
- `subtask_best_g_table` rekey [12][16][12][16] 144KB → [12][16][4] 3KB + DTCM
- A/B/C 三组实测差异**仅 0.3-0.6%** → 证实"此表存储区非性能杠杆"
- 保留宏开关, 默认回基线
- **核心纪律: 验证后无收益就别合并, 别为"看起来更聪明"牺牲基线**

**Day 3 (06-22) `2837459` + `cd47037` —— 测量本身也要零开销**
- 累加插桩 cache 污染慢 ~几十 ms → 改 frame-diff 后处理在 sdbg_info 时跑 ~50μs, **求解链路 0 开销**
- 砍掉 sdbg "Est. race time" — sdbg 只评估算法本身
- **核心纪律: 拒绝"评估手段干扰被评估对象"**

**Day 3 (06-22) `a943859` —— closure 早退**
- 表面是删 175 行 (-147 cpp -28 h), 实际是把两个**数学等价**的闭包函数合并 (引理 1 + 引理 2 证明)
- 关键改动: `plan_next_semantic_observation` 入口预跑 `apply_semantic_closure_inference()` + `has_pending` **早退**
- 跳过原代码每轮 N 次 `find_best_observation_path` (BFS+A*)
- frommao 同函数等效物被 23 行 `all_verified` guard 锁死成 no-op → 我们删 guard + 提到入口 = 真省 1-2 次 phase1 观察

**Day 3 (06-22) Stage1/2/3 SDRAM 漂移治理 —— 优化的边界**
- Stage1 固定 sdram_heap 基址 → 工作数据 D-cache 稳定 (保留)
- Stage2 scatter 钉求解器代码到固定 SDRAM 基址 → **+600ms** I-cache 自冲突 (回退)
- Stage3 求解器代码迁 OCRAM → I/D-cache 一致性坑, 启动死机 (放弃)
- **最终结论**: ±2% 是可缓存 SDRAM 的良性 cache 噪声, **接受**, benchmark 用同一二进制对比
- **核心纪律: 知道哪条路是死路, 不在死路上浪费时间**

### 7.4.2 三条核心方法论 (融合方案必须遵守)

| # | 方法论 | 来源 commit | 适用于融合 |
|---|---|---|---|
| **M1** | 嵌入式成本模型 = cache miss + malloc, 不是 O 复杂度 | `ac12457` | frommao 的 SDRAM 大对象 + 14 处 solver_malloc 要继承我们的优化思路 |
| **M2** | 先 profiling 再优化, 不拍脑袋 | `4779b4a` `9422d75` | **Phase 5.5 必须用 SOLVER_PROFILE_SEGMENTS 给 PreID 单独建段**, 否则属于盲飞 |
| **M3** | A/B 实测决定取舍, 无收益就别合并 | `2be20da` Stage1/2/3 | 简单图退步必须可量化, 难图增益必须真见效, 不达标的整套回退 |
| 记忆 | `perf-cost-model-freq-times-cost` 写明: 降阶若抬高常数因子在小N高频处可能净负 | 记忆 | frommao 引入预处理表 + cache + 排序 → 单次开销下降但 setup 成本上升, 简单图小 N 可能净负 |
| 记忆 | `diagnostics-via-frame-postprocess` 写明: 累加插桩 cache 污染慢 几十 ms | 记忆 | Phase 5.5 profiling 必须用同样思路, 不能在热路径加插桩 |

---

## 7.5 之前融合方案的三个盲点 (用户提醒后发现, 必须修)

### 盲点 1: 没量化 PreID 实际开销 → 违反 M2

frommao `semantic_preid_pick_bomb_candidate` 778 行内层有 `box_slot × target_slot × wall_order` 三重循环, 每个 wall 触发 `verify_wall_online` 跑 `solve_subtask_by_pos` (完整 A*) **多次**. 单次 PreID 调用真实开销在 RT1064 上**可能数百 ms 到数 s**.

我们当前简单图 map_box 总时长 4.77s, map_2/3/4 推测在 3-5s 范围. **PreID 给简单图加 1-3s 是严重退步**, 性质等同 Stage2 钉固定基址 +600ms (已回退).

frommao 内部有 L6674 short-circuit (`physical_before.perfect_matching → return false`), 但**判定本身已跑一次 `evaluate_physical_reachability`** (N×M 次 box→target A*), 简单图也是几百 ms 级别开销. 不够廉价.

**修正**: 加 `semantic_quick_hard_map_probe()` 廉价探测 (单次 < 10ms), 简单图 short-circuit, 不进 PreID 主体.

### 盲点 2: `decision_rank_phase2_tasks` 跟 closure 早退可能冲突

我们 phase1 因为 closure 早退**少观察 1-2 个物体** → phase2 入口时, 那 1-2 个物体 `verified=true` 但**真实 ID 是推断填的, 没真做过观察站位**.

frommao `decision_rank_phase2_tasks` 重排基于 graph 距离, 如果内部读到了 phase1 留下的元信息 (`phase0_observed_box_idx` / `phase0_observe_pos` / 观察站位等), 而我们的 phase1 提前结束没填 → 可能 bug 或退化默认.

**修正**: Phase 3 接入前**精读** `decision_rank_phase2_tasks` (66 行 L6552-6617), 确认输入只依赖 graph + box/target 位置 + bomb 位置, 跟 phase1 观察历史无关.

### 盲点 3: PreID 内 N×M A* 调用 vs 我们的 A* 优化 → 叠加放大

`pick_bomb_candidate` 每个 wall 调 `verify_wall_online`, 后者内部 `solve_subtask_by_pos` 多次. 我们刚把单次 A* 优化到 1/3 速度, 但 PreID 把 A* 调用次数放大 K 倍 (K = wall_candidates × box_count, 数百倍量级). **绝对耗时可能反而比"老 A* + 没 PreID"还慢**.

正向看: 我们的 A* 加速是 PreID 的**基础设施**, 让 PreID 从"理论可行"变成"实际可用". frommao 单片机版能跑 PreID 本身证明开销不爆炸, 但 mao 那边没有我们 `ac12457` 那波 ~3× 提速, **我们的 PreID 应该比 mao 的更快**.

**修正**: Phase 6 必须 A/B 测难图 vs 简单图, 简单图退步幅度可量化, 不达标必须改为"难图触发, 简单图跳过"门控 (盲点 1 的廉价探测自然解决).

---

## 7.6 SDRAM 容量纠正

之前报告写 "SDRAM 需 ≥ 320KB" 措辞像"挤一挤", 实际:
- 配置: `sdram_heap` = `[0x80800000, 0x81E00000)` = **22.5 MB heap**
- 总 SDRAM: **32 MB**
- frommao 移植后增量 ~320KB **占 heap 不到 1.5%**
- **内存层面零压力**, 不是约束

---

## 7.7 扬长避短的融合方案 (新版, 替代原方案 B)

基于 7.4-7.6, 在原 7 阶段基础上加 3 处约束 + 1 个新 phase:

### 新增约束 1: PreID 廉价探测门控

```c
// .h 新增
#define ENABLE_PREID_PLANNING            1   // 编译开关
// 廉价探测的阈值由实测决定, Phase 5.5 量化后补

// solve() 入口
#if ENABLE_PREID_PLANNING
if (semantic_quick_hard_map_probe()) {       // 廉价 O(N+M) 启发式
    if (!semantic_preid_run_loop()) {
        stage_abort("preid");
        return;
    }
}
#endif
```

`semantic_quick_hard_map_probe` 实现思路:
- 跑一次 `decision_build_graph` (~ms 级, frommao 实测) + 一次 `decision_collect_reachable` 双 BFS (box×target)
- 算 bipartite 可达对数: 如果 graph 上至少存在 N 个 (box→target) 可达对 (二分匹配可饱和) → 简单图, return false 跳 PreID
- 否则 → 难图, return true 走 PreID

**关键**: 廉价探测单次 < 10ms, 不然简单图加几十 ms 也算违反 M3 (我们对 ±2% cache 噪声都不接受, 何况几十 ms).

### 新增约束 2: closure 早退路径**完全不动**

PreID 调用点在 `solve()` 主入口的 phase0 完成后、phase1 开始前. PreID 改的是 `grid` (炸墙), 改完 phase1 照常跑闭包推断, 闭包推断照常早退. **物理上不在同一调用栈, 不冲突**.

### 新增约束 3: `decision_score_delta_expansion` 两个 scratch 改堆 (保留)

精读已发现的栈坑, 改造方案不变. SDRAM 22.5MB heap 容它绰绰有余.

### 新增 Phase 5.5: PreID 量化 + 决定 gate 策略 (1h)

```
- SOLVER_PROFILE_SEGMENTS 加 PROF_PREID 段
- 烧板测 map_2/3/4 (简单图) + 难图 各 5 次
- 量化:
  · 廉价探测开销 (期望 < 10ms)
  · PreID 在简单图开销 (期望 0, 因为应被探测短路)
  · PreID 在难图开销 (绝对值, 决定值不值得)
  · 难图启用 PreID 是否真能解 (功能验证)
- 决定: 廉价探测阈值如何调
```

**只有 Phase 5.5 通过, 才进 Phase 6 (接入 solve)**. 否则回退到 worktree.

---

## 7.9 `decision_rank_phase2_tasks` 精读 (L6552-6617, 66 行)

针对盲点 2 的疑虑, 现在精读完毕. **结论: 跟我们 closure 早退完全无冲突, 可安全接入**.

### 7.9.1 函数功能

输入 `pending_tasks` (map_idx 列表), 输出按 graph 距离从小到大重排的 `ordered_maps[]`. 用于 Phase2 任务调度的初始顺序.

### 7.9.2 关键逻辑 (5 步)

1. **L6557-6562**: `solver_malloc(sizeof(DecisionGraph))` 临时建图 (函数末释放, 不走 cache)
2. **L6573-6589**: 对每个 pending map_idx, 算 `(box_node, target_node)` 在 graph 上的距离
3. **L6584-6588 score 公式**:
   ```c
   score = graph_dist * 100             // 主权重: graph 距离 (考虑推方向)
         + manhattan(box, target) * 10  // 次权重: 曼哈顿距离 tie-break
         - (m == phase0_observed_box_idx ? 50 : 0);  // phase0 锚定优先
   ```
4. **L6594-6604**: 插入排序按 score 升序, 输出 `ordered_maps[]`
5. **L6606-6614**: debug 日志 + free graph

### 7.9.3 跟我们 closure 早退的兼容性 — 安全确认

`phase0_observed_box_idx` 这个唯一可能跟 phase1 状态相关的字段, 在我们项目里:
- L1583 ctor: `phase0_observed_box_idx = -1`
- L8016/8073: **只在 Classic 模式 (game_mode==0) 下被设置** (`apply_phase0_classic` 路径)
- Semantic 模式下永远 = -1

而 PreID + `decision_rank_phase2_tasks` 调用链**只发生在 Semantic 模式** (frommao L10052 `if (game_mode != GAME_MODE_CLASSIC)`):
- Semantic 模式下 `phase0_observed_box_idx = -1` → `m == -1 && -1 >= 0` 永远 false → **L6588 减 50 分支不触发**
- 即使将来 Semantic 模式也设置该字段, 它跟 closure 早退也无关 (closure 影响的是 `verified` 标志, 不动 `phase0_observed_*`)

**结论**: Phase 3 可直接接, 无需额外适配.

### 7.9.4 评分维度

- `graph_dist * 100`: 主权重, graph 上 box→target 的最短推送距离 (考虑 HORIZ/VERT/TRAP 方向性). 比曼哈顿距离更精确.
- `heuristic(box_pos, target_pos) * 10`: 曼哈顿距离作为 tie-break
- `phase0_observed_box_idx` 减 50: phase0 锚定 (Classic 用)

### 7.9.5 内存 / 栈 / 时间开销

- 临时 SDRAM: `sizeof(DecisionGraph)` ≈ 53KB, 函数返回前 free
- 栈: `ranked[MAX_BOXES] = 16 * sizeof(RankedTask)` ≈ 192B 安全
- 时间: 一次 `decision_build_graph` (~2ms) + N 次 `decision_graph_distance` (每次小 BFS, 共 <5ms). 估计 RT1064 上 **<10ms**

---

## 7.10 廉价探测 `semantic_quick_hard_map_probe` 设计

### 7.10.1 frommao `semantic_preid_evaluate_reachability` 已经是"轻量探测"

精读 L5638-5710 (~72 行) 发现, frommao 这个函数本身就是**纯 graph 层**的可达性 + 二分匹配判定, **不跑 A*, 不跑 verify_wall_online**, 跟"昂贵 PreID 主体" (`pick_bomb_candidate` 778 行) 解耦.

开销估算 (RT1064 600MHz, ARM Cortex-M7):
- `decision_build_graph` 一次, ~**1.5k 操作 < 2ms**
- N 次 `decision_collect_reachable` over node graph, N=5 时 **< 5ms**
- N×M 内层数组扫描判可达对, N×M=25 → **< 1ms**
- N 次 `semantic_preid_augment_match` 递归 Hungarian, **< 1ms**
- 临时 SDRAM 一次 `solver_malloc` + 一次 free

**总开销估算: < 10ms**, 满足"廉价探测 < 10ms"的 M3 约束.

### 7.10.2 设计 (精确版, 修正 7.11 后)

```c
bool semantic_quick_hard_map_probe() {
    PreIdReachabilityReport r = semantic_preid_evaluate_reachability();  // ~10ms graph 层
    return !r.perfect_matching;  // graph imperfect 才进 PreID
}
```

**正确性论证** (基于 7.11.3 frommao 自己的 L7415 admit):
- `graph perfect` → frommao L7415 自己已经承认 PreID 救不了, defer 给 Phase2. 我们直接 short-circuit 等价.
- `graph imperfect` → 物理也必然不 perfect (graph 是物理的必要条件) → 走 PreID 正确.

### 7.10.3 接入位置

```c
// solve() 主入口, phase0 后 phase1 前
#if ENABLE_PREID_PLANNING
if (game_mode != GAME_MODE_CLASSIC) {
    if (semantic_quick_hard_map_probe()) {
        if (!semantic_preid_run_loop()) {
            stage_abort("preid");
            return;
        }
    }
}
#endif
```

### 7.10.4 Phase 5.5 要量化确认的 5 件事

1. **`semantic_quick_hard_map_probe` 实测开销** (期望 <10ms)
2. **简单图绕过率** (期望 100%, 即所有 map_2/3/4 都判 false)
3. **难图判定准确率** (期望 100%, 即所有用户提供的难图都判 true)
4. **PreID 主体在难图实测开销** (绝对值, 决定值不值得)
5. **`decision_rank_phase2_tasks` 在简单图实测开销** (期望 <10ms)

---

## 7.14 栈风险重新评估 (第四轮发现 solver 线程栈 64KB)

### 7.14.1 我们 solver 线程实际栈

`semantic_solver_port.cpp:8938` 创建 solver 线程时栈分配:
```c
rt_thread_t tid = rt_thread_create("solver", semantic_solve_entry, RT_NULL,
                                   64 * 1024,    // ★ 64 KB stack
                                   20, 20);
```

**栈预算 64KB**, 不是之前推测的 8KB. `sdbg_prof` 调试线程 (solver_debug.cpp L571) 也是 64KB.

### 7.14.2 PreID 移植后栈占用估算

最坏栈深 (`pick_bomb_candidate` 主循环中调 `score_delta_expansion`, 同时 `run_loop` 的 `applied_deltas` 在外层栈帧):

| 数组 | 大小 | 累计 |
|---|---|---|
| `run_loop` 内 `applied_deltas[MAX_BOXES]` | 16 × ~840B = **13.4 KB** | 13.4 KB |
| `pick_bomb_candidate` 局部 (verified_wall, before_*_any, physical_before, ...) | ~2 KB | 15.4 KB |
| `verify_wall_online` lambda 帧 (saved_bombs, after, physical_after, ...) | ~3 KB | 18.4 KB |
| `decision_score_delta_expansion` 内 2×scratch | 2 × 1.6 KB = **3.2 KB** | 21.6 KB |
| 其他调用链 (solve_subtask_by_pos A* 栈) | ~5 KB | **26.6 KB** |

**估算最坏栈占用 ~27 KB / 64 KB ≈ 42%**, 安全余量充足.

### 7.14.3 栈→堆改造必要性重评估

之前 7.3.5 / Phase 5 升级方案要改 2 处 (applied_deltas 13KB + score_delta_expansion 3.2KB 双 scratch). 现在重新评估:

| 改造 | 必要性 | Phase 5 影响 |
|---|---|---|
| `applied_deltas` 13KB → solver_malloc | **推荐** (占栈 21%, 移到 22.5MB SDRAM heap 无压力) | 改 run_loop 函数体一处 |
| `score_delta_expansion` 双 scratch 改 caller 提供 | **可选** (3.2KB 不爆栈, 改函数签名风险大) | **暂缓**, Phase 5.5 量化后再决定 |

### 7.14.4 Phase 5 工时回调

之前升级到 3-4h (含 2 处栈→堆 + 改函数签名同步调用点). 现在只改 1 处, 不改签名: **回到 3h**.

如果 Phase 5.5 量化发现 PreID 在难图深度递归栈深超 50KB, 再补 `score_delta_expansion` 那一处 (Phase 5.5 增量 0.5h).

### 7.14.5 同步更新 Phase 5 改造清单

照抄期间允许改的:
1. 字符串字面量 (日志 tag)
2. include 路径调整
3. **`semantic_preid_run_loop` 内 `DecisionBombDelta applied_deltas[MAX_BOXES]` 13KB 改 solver_malloc + 函数末 solver_free + 全部错误 return 路径加 free 兜底** (1 处, 不改签名)
4. **PreID 接入点后加 `s_cached_goal_target = {-1, -1};` cache 一致性维护** (1 行, 见 7.13.2)

其他**坚决不改**, 包括 `decision_score_delta_expansion` 内 2 个 1.6KB scratch 保留栈, fast-path 缓存逻辑, insertion-sort, 12 处陷阱清单等.

---



### 7.13.1 我们已有的 cache 失效协议

`CLASSIC_BFS_CACHE` 控制的 `s_cached_goal_target` + `s_cached_goal_dist[12][16]` 已在 10 处手动 invalidate:
- L9756, 9773 (`classic_try_path_bomb_unblock` 内 bomb 评估前后)
- L9914, 9931 (`classic_try_bomb_gain_unblock` 同)
- L10176, 10190 (`classic_try_bomb_unblock_assignment` 同)
- L10322 (`classic_solve_greedy` 主循环开头, 一次性 invalidate)

**协议**: `execute_bomb_task` 本身**不主动**失效, caller 在炸完后或下一轮规划开始时手动 `s_cached_goal_target = {-1, -1}`.

`try_chain_bomb_unlock` 调 `execute_bomb_task` 后**直接 return true**, 不失效. 因为外层主循环 continue 重新进入 `classic_solve_greedy` 时, L10322 一次性 invalidate. 协议自洽.

### 7.13.2 PreID 接入时的 cache 失效义务

frommao `semantic_preid_run_loop` 主循环每轮 (L7551) `execute_bomb_task` 后会 `capture_replay_frame + print_grid + re-evaluate`, 但**不 invalidate `s_cached_goal_target`** (frommao 那边可能没有 BFS_CACHE 或者协议不同).

我们移植后必须在 PreID 主体后接入点显式 invalidate:

```c
#if ENABLE_PREID_PLANNING
if (game_mode != GAME_MODE_CLASSIC) {
    if (semantic_quick_hard_map_probe()) {
        if (!semantic_preid_run_loop()) {
            stage_abort("preid");
            return;
        }
        // ★ PreID 炸了 N 颗墙, grid 变, 我们的 BFS cache 失效
#ifdef CLASSIC_BFS_CACHE
        s_cached_goal_target = {-1, -1};
#endif
        // ★ frommao decision_cache 由 hash 自动失效, 不用动
    }
}
#endif
```

frommao 自己的 `decision_*_cache` 通过 `decision_compute_cache_hash` (基于 grid + box/target 位置 + BOMB_BLAST_RADIUS 的 FNV-1a) 自动检测失效, 不需手动 invalidate. 这是 frommao 设计上的优势, 比我们手动 invalidate 更鲁棒.

### 7.13.3 跟 Phase 2 chain bomb 协议兼容性

Phase 2 内的 chain bomb 还是按现有协议工作 (`execute_bomb_task → return → 外层 L10322 invalidate`). 我们只在 PreID 阶段额外加一次 invalidate, 不动 Phase 2 既有协议. ✓

### 7.13.4 同步进入 Phase 5 改造清单

之前 7.3.6 列的"唯一允许 2 处栈→堆改造", 现在加第 3 处:

**新增改动**: PreID 接入点后加 `s_cached_goal_target = {-1, -1};` 一行 (假设 CLASSIC_BFS_CACHE 启用). 这不是栈→堆改造, 是 cache 一致性维护, 不算违反"原样照抄"原则.

---



### 7.12.1 我们 solve() 完整流程 (确认接入点)

```
solve()
├─ Phase 0  (L7728-8101): 游戏模式识别 (Classic/Semantic 二选一)
│  └─ apply_phase0_classic / phase0_observed_box_idx 仅 Classic 设值
│
├─ ★ PreID 阶段 (新增接入点, L8101-L8119 之间)
│  └─ if (semantic_quick_hard_map_probe()) { semantic_preid_run_loop(); }
│       └─ 真实 execute_bomb_task (改 grid + 减 bomb_count, 不可逆)
│
├─ Phase 1  (L8119-8335): Semantic 才走, 逐点 ID 识别
│  └─ plan_next_semantic_observation 入口 closure 早退 (我们独家)
│  └─ try_observation_bomb_unblock (Phase 1 内的炸墙不属于 PreID)
│
├─ Phase 2  (L8337-8709):
│  ├─ Classic (game_mode==0): classic_solve_phase2() → classic_solve_greedy
│  │  └─ 4 套 bomb 决策: try_chain_bomb_unlock / classic_try_path_bomb_unblock
│  │                     classic_try_bomb_gain_unblock / classic_try_buffer_unblock
│  │
│  └─ Semantic (game_mode!=0): L8341-L8709 内联代码块
│     └─ 调用 evaluate_tasks + select_phase2_box_task ← ★ rank_phase2 接入点
│     └─ 也会调用 try_chain_bomb_unlock (跨模式共享)
│
└─ Phase 3  (L8711-): 返回起点
```

### 7.12.2 Bomb 决策 6 套梳理 (确认无冲突)

接入后我们将拥有的 bomb 决策入口:

| # | 名称 | 时机 | 触发条件 | 来源 |
|---|---|---|---|---|
| 1 | `semantic_preid_run_loop` | **Phase 0 后 Phase 1 前** | graph imperfect (廉价探测) | frommao 新引入 |
| 2 | `try_observation_bomb_unblock` | **Phase 1 内** | 观察点不可达 | 我们已有 |
| 3 | `try_chain_bomb_unlock` | Phase 2 (Classic + Semantic 都用) | box 死锁需链式炸 | 我们已有 |
| 4 | `classic_try_path_bomb_unblock` | Phase 2 Classic | 路径上有墙阻 | 我们已有 |
| 5 | `classic_try_bomb_gain_unblock` | Phase 2 Classic | 收益型炸墙 | 我们已有 |
| 6 | `classic_try_buffer_unblock` | Phase 2 Classic | 缓冲格调度 (caged box) | 我们已有 |

**时间上完全不重叠**: ①在 Phase 1 之前, ②在 Phase 1 内, ③④⑤⑥在 Phase 2. **不存在算法冲突**.

**物理资源 (bomb_count) 共享**: ①消耗多少, ②③④⑤⑥可用就少多少. PreID 的 `SEMANTIC_PREID_MIN_REMAINING_BOMBS=0` 是个**风险默认值**, 它允许 PreID 把 bomb 用光. 建议:

> **改默认 `SEMANTIC_PREID_MIN_REMAINING_BOMBS = 1`** (留 1 颗给 Phase 2 兜底), 或者等用户烧板量化后再决定. 这条记入 Phase 5.5 待量化清单.

### 7.12.3 Phase 2 接入点细节 (`decision_rank_phase2_tasks`)

我们项目的 Phase 2 有两路:
- **Classic 路径**: `classic_solve_phase2() → classic_solve_greedy()`, Hungarian 选 box
- **Semantic 路径**: L8341-L8709 内联代码块, 调 `evaluate_tasks` + (推测) `select_phase2_box_task`

frommao 在 `select_phase2_box_task` (L5174) 接入 `decision_rank_phase2_tasks`. **我们的接入必须只发生在 Semantic 路径**, Classic 路径 `classic_solve_greedy` 内部已有 Hungarian, 不复用 frommao 这套.

Phase 3 接入伪代码:
```c
// 在 select_phase2_box_task 入口
#if ENABLE_PHASE2_GRAPH_RERANK
int ordered_maps[MAX_BOXES];
int ordered_count = 0;
if (decision_rank_phase2_tasks(pending_tasks, ordered_maps, &ordered_count)) {
    // 按 ordered_maps[] 重排 tasks 后再走原逻辑
    // 失败 → 走原 cost-matrix 路径
}
#endif
```

**关键**: 不动 `classic_solve_greedy` Classic 路径, 简单图 Classic baseline 100% 保留.

### 7.12.4 物理风险 (PreID 真炸墙) 实际可控

PreID 调用 `execute_bomb_task` 跟我们 Phase 2 已有的 6 处 `execute_bomb_task` 调用是**同一个函数** (cpp L5503), 物理行为完全一致:
- 跑 `solve_subtask` A* 算 bomb→wall 路径
- 真实驱动小车把 bomb 推到 wall 撞爆
- 改 grid (墙变空) + 减 bomb_count + 触发 `capture_replay_frame`

**风险等同 Phase 2 任意一颗 bomb**, 不是 PreID 引入的新风险. 我们已经在比赛实战中跑过 chain bomb 链式 N 颗, 路径有完整的 desync/abort 保护. PreID 复用同一套兜底.

**唯一新风险**: 廉价探测误判, 把简单图也送进 PreID. 这就是为什么 7.10.4 的量化清单第二条 "简单图绕过率 100%" 是硬指标 —— 一旦绕过率 <100%, 默认 PreID 必须关闭直到探测改对.

---



精读完发现两个**修正之前理解**的关键事实:

### 7.11.1 PreID 阶段会**真实执行**炸弹, 不是 dry-run

L7551 `if (execute_bomb_task(candidate.wall))` —— 这是真实调用小车炸墙执行, 改变 grid + 减 bomb_count + 触发 `capture_replay_frame`. 一旦 PreID 启动, 物理上是不可逆的.

**意味着**:
- PreID 失败 (拿不到候选 / pose desync / move failed) 不能简单回退, 已经炸的墙回不来.
- 必须确保**廉价探测足够保守**, 防止简单图误判进 PreID 浪费宝贵的 bomb.
- Phase 6 烧板时**先测难图**, 简单图 A/B 只能用 dry_run 模式验证开销, 真实小车测难图时要做好"炸错也只能继续"的心理准备.

### 7.11.2 frommao 自己**已经**有分级探测, 但没我们廉价探测彻底

主循环顶部 (L7434-7445) 真实流程:

```c
PreIdReachabilityReport before = semantic_preid_evaluate_reachability();   // ① graph 层 ~10ms
if (before.perfect_matching) {
    PreIdReachabilityReport physical_before =
        semantic_preid_evaluate_physical_reachability();                    // ② 物理层 ~几百 ms (仅 graph perfect 才跑)
    if (physical_before.perfect_matching) return true;
    ...
    if (before.active_box_count > 1) {
        // graph perfect 但 physical imperfect 且 multi-box
        // → defer 到 Phase2, 不在 PreID 阶段解决
        return true;
    }
}
// graph 不 perfect → pick_bomb_candidate (主体 778 行)
```

**修正之前 7.10.2 的错误估算**: frommao 简单图 (graph perfect) 开销不是"几百 ms 跑主体", 而是 "①10ms graph 探测 + ②几百 ms physical 验证 = 几百 ms". 物理验证用作"确认 graph perfect 时 physical 也 OK".

### 7.11.3 我们廉价探测的真正贡献 = 信任 graph 层, 跳过物理验证

frommao L7415 的 multi-box defer 分支已经承认: **graph perfect 且 multi-box 但 physical imperfect → PreID 救不了, 让 Phase2 处理**. 这等价说: **当 graph perfect, 不管 physical 如何, PreID 都不该做事**.

我们廉价探测利用这个事实:

```c
bool semantic_quick_hard_map_probe() {
    PreIdReachabilityReport r = semantic_preid_evaluate_reachability();  // ~10ms
    return !r.perfect_matching;  // graph imperfect 才进 PreID
}
```

**graph perfect → 我们立刻 short-circuit** (省下 frommao 的物理验证几百 ms).
**graph imperfect → 进 PreID 主体** (跟 frommao 完全一致).

**正确性**: 跳过的情况完全等价于 frommao 自己的 L7415 + L7433 两个 return true 分支, 没有损失任何 PreID 救援能力.

### 7.11.4 简单图开销修正

| 配置 | 简单图退步 (graph perfect 时) |
|---|---|
| 不接 PreID | 0 |
| 接 frommao 原 run_loop | ~几百 ms (graph 10ms + physical 几百 ms) |
| 接我们廉价探测 + frommao run_loop | **~10 ms** (只跑 graph 层) |

简单图退步 **~10ms / 4770ms ≈ 0.2%**, 远低于 ±2% cache 噪声基线, **可接受**.

### 7.11.5 难图开销估算 + 其他重要事实

- **`SEMANTIC_PREID_MAX_ITER = 16`**: 主循环最多 16 轮
- **`SEMANTIC_PREID_MAX_BOMBS_USED = 16`**: 最多用 16 颗炸弹
- 单轮: `evaluate_reachability` (10ms) + `pick_bomb_candidate` (主体, 估几百 ms ~ 数 s 取决于地图) + `execute_bomb_task` (真实炸墙含小车物理动作)
- **`SEMANTIC_PREID_MIN_REMAINING_BOMBS = 0`**: PreID 可以把 bomb 用光. **这是个风险点**: 如果 PreID 用尽 bomb 但仍未完美匹配, Phase2 chain bomb 兜底就没弹药了.
- **`SEMANTIC_PREID_MAX_BOMB_COST = 120`**: bomb→wall 的 A* cost 超过 120 直接 reject (L6751 hard reject, 不进 verify)

### 7.11.6 错误处理路径

主循环遇 `last_action_status` 含 "Pose desync" / "Move failed" → `return false` (即 stage_abort), 上层 solve() 应当中止整局.

其余路径 (bomb_limit / min_remaining / graph perfect / no candidate / iter_limit) 全部 `return true` (PreID 阶段 OK, 继续 phase1).

**关键陷阱**: PreID 中途 `execute_bomb_task` 失败但**不是** desync/move failure → 走 L7574 `rejected_walls.push_back(candidate.wall)`, 下一轮 pick_candidate 会避开这面墙. 但**之前的 bomb 已经炸了不能回退**.

---



### 7.10.1 frommao `semantic_preid_evaluate_reachability` 已经是"轻量探测"

精读 L5638-5710 (~72 行) 发现, frommao 这个函数本身就是**纯 graph 层**的可达性 + 二分匹配判定, **不跑 A*, 不跑 verify_wall_online**, 完全跟"昂贵的 PreID 主体" (`pick_bomb_candidate` 778 行) 解耦.

开销:
- `decision_build_graph` (L5954-6030): 一次, 4 个 12×16 双重循环 + 一遍 BFS 节点合并 + 一遍建边. 大约 192 + 192 + 192*4 = **~1.5k 次基础操作**, RT1064 上 **<2ms**.
- N 次 `decision_collect_reachable` (L6032-6067): 每次 BFS over node graph, 节点数 ≤192, 边数 ≤32/node. 单次 **<1ms**, N=5 时 **<5ms**.
- N×M 次内层数组扫描判定可达对: O(N*M*reach_count) ≤ 5×5×192 = **5k 操作**, **<1ms**.
- N 次 `semantic_preid_augment_match` (递归 Hungarian augment, 深度 ≤ M): O(N*M²) = 125, **<1ms**.
- 临时 SDRAM: `sizeof(DecisionGraph)` ≈ 53KB, malloc/free 一次, 函数末释放.

**总开销估算**: **<10ms** (RT1064 600MHz, ARM Cortex-M7), 满足"廉价探测 < 10ms"的 M3 约束.

### 7.10.2 物理 vs graph 探测的取舍

frommao 有两个判定函数:
- **`evaluate_reachability`** (graph 层, <10ms): 看 graph 上 box→target 可达. **乐观**, 不验证物理可推 (push_allowed/box 互堵).
- **`evaluate_physical_reachability`** (物理层, ~几百 ms): 跑 N×M 次 `solve_subtask_by_pos` 完整 A*. **权威但贵**.

PreID 主体 `pick_bomb_candidate` 内 L6663-6676 调的是 **物理层**, 用作 short-circuit. 这就是为什么 frommao 简单图也要付几百 ms 代价 —— 它没有"两层探测分级".

**我们的廉价探测策略**: 用 graph 层做第一道门控.

```c
// 伪代码
bool semantic_quick_hard_map_probe() {
    // 1. 跑 graph 层 evaluate_reachability (~5-10ms)
    PreIdReachabilityReport r = semantic_preid_evaluate_reachability();

    // 2. graph 层 perfect_matching → 简单图, 跳 PreID
    if (r.perfect_matching) return false;

    // 3. graph 层 already infeasible → 难图, 走 PreID
    return true;
}
```

**正确性论证**:
- 如果 graph 层都 perfect → 物理层**几乎必然** perfect (graph 是物理的必要条件, 不充分但极接近). 唯一漏掉的情况是"图上可达但物理上箱箱互堵", 这是 PreID 的目标 (炸墙), 而箱箱互堵炸墙救不了 → 即使漏判, PreID 跑下去也救不回, 等同 false positive 等价空跑. **简单图视角下零代价, 难图视角下信息无损**.
- 如果 graph 层都不 perfect → 物理层必然也不 perfect (graph 是必要条件) → 走 PreID 是正确的.

### 7.10.3 开销对比

| 配置 | 简单图开销 (graph perfect) | 难图开销 (graph imperfect) |
|---|---|---|
| 不接 PreID (当前 baseline) | 0 | 0 (但解不出难图) |
| 接 frommao 原 short-circuit (物理层) | **~几百 ms** (跑 evaluate_physical_reachability) | ~几百 ms 探测 + 完整 PreID |
| 接我们的 graph 层廉价探测 | **<10 ms** (跑 evaluate_reachability) | <10ms 探测 + 完整 PreID |

简单图退步: **<10ms / 4770ms ≈ 0.2%** —— 远低于我们 ±2% cache 噪声基线, 可接受.

### 7.10.4 接入位置

`solve()` 主入口的 `stage_done("phase0")` 后, phase1 之前:

```c
#if ENABLE_PREID_PLANNING
if (game_mode != GAME_MODE_CLASSIC) {
    if (semantic_quick_hard_map_probe()) {
        if (!semantic_preid_run_loop()) {
            stage_abort("preid");
            return;
        }
    }
}
#endif
```

### 7.10.5 Phase 5.5 量化要确认的事

1. **`semantic_quick_hard_map_probe` 实测开销** (期望 <10ms)
2. **简单图绕过率** (期望 100%, 即所有 map_2/3/4 都判 false)
3. **难图判定准确率** (期望 100%, 即所有用户提供的难图都判 true)
4. **PreID 主体在难图实测开销** (绝对值, 用于评估值不值得)
5. **`decision_rank_phase2_tasks` 在简单图实测开销** (期望 10-20ms)

---



针对盲点 2 的疑虑, 现在精读完毕. **结论: 跟我们 closure 早退完全无冲突, 可安全接入**.

### 函数功能

输入 `pending_tasks` (map_idx 列表), 输出按 graph 距离从小到大重排的 `ordered_maps[]`. 用于 Phase2 任务调度的初始顺序.

### 关键逻辑 (6 步)

1. **L6557-6562**: `solver_malloc(sizeof(DecisionGraph))` 临时建图 (函数末释放, 不走 cache)
2. **L6573-6589**: 对每个 pending map_idx, 算 `(box_node, target_node)` 在 graph 上的距离
3. **L6584-6586 score 公式**:
   ```c
   score = graph_dist * 100             // 主权重: graph 距离 (考虑推方向)
         + manhattan(box, target) * 10  // 次权重: 曼哈顿距离 tie-break
         - (m == phase0_observed_box_idx ? 50 : 0);  // phase0 锚定优先
   ```
4. **L6594-6604**: 插入排序按 score 升序, 输出 `ordered_maps[]`
5. **L6606-6614**: debug 日志 + free graph

### 跟我们 closure 早退的兼容性分析

`phase0_observed_box_idx` 这个唯一可能跟 phase1 状态相关的字段, 在我们项目里:
- L1583 ctor: `phase0_observed_box_idx = -1`
- L8016/8073: **只在 Classic 模式 (game_mode==0) 下被设置** (`apply_phase0_classic` 路径)
- Semantic 模式下永远 = -1

而 PreID + `decision_rank_phase2_tasks` 调用链**只发生在 Semantic 模式** (frommao L10052 `if (game_mode != GAME_MODE_CLASSIC)`):
- Semantic 模式下 `phase0_observed_box_idx = -1` → `m == -1 && -1 >= 0` 永远 false → **L6588 减 50 分支不触发**
- 即使将来 Semantic 模式也设置该字段, 它跟 closure 早退也无关 (closure 影响的是 `verified` 标志, 不动 `phase0_observed_*`)

### 评分维度

- `graph_dist * 100`: 主权重. graph 上 box→target 的最短推送距离, 考虑 HORIZ/VERT/TRAP 方向性. 比曼哈顿距离更精确.
- `heuristic(box_pos, target_pos) * 10`: 曼哈顿距离作为 tie-break (graph dist 一致时优先几何近的)
- `phase0_observed_box_idx` 减 50: phase0 锚定优化 (Classic 用), Semantic 用不到

### 内存 / 栈 / 时间开销

- 临时 SDRAM: `sizeof(DecisionGraph)` ≈ 53KB, 函数返回前 free
- 栈: `ranked[MAX_BOXES] = 16 * sizeof(RankedTask)` ≈ 192B 安全
- 时间: `decision_build_graph` 一次 + N 次 `decision_graph_distance` (每次小 BFS). 估计 RT1064 上 10-20ms 量级

### 接入策略 (Phase 3 用)

```c
// select_phase2_box_task() 入口插入
#if ENABLE_PHASE2_GRAPH_RERANK
int ordered_maps[MAX_BOXES];
int ordered_count = 0;
if (decision_rank_phase2_tasks(pending_tasks, ordered_maps, &ordered_count)) {
    // 按 ordered_maps[] 重排 tasks, 优先尝试 graph 距离短的 box
    // 失败 fallback 到原有 cost-matrix 路径
}
#endif
```

**结论**: Phase 3 可直接接, 无需额外适配. Phase 5.5 量化也包含这条 (`decision_rank_phase2_tasks` 简单图也调一次, 10-20ms 开销需观察).

---



| Phase | 工作 | 工时 | 验收 |
|---|---|---|---|
| 0 | 准备 (worktree + progress.md) | 0.5h | — |
| 1 | .h 数据结构 + 宏 (#if 0 包) | 1h | build pass, binary 一致 |
| 2 | .cpp decision_* 函数实现 (~650 行) | 2-3h | build pass |
| 3 | **先精读 `decision_rank_phase2_tasks` 66 行** + Phase2 重排接入 | 1.5h | `(1,0,1)` 烧板, map_2/3/4 不退步 |
| 4 | PreID 5 件套 helper (~190 行) | 1h | build pass |
| 5 | PreID 主体 (778+189 行) + 2 处栈→堆改造 | 3-4h | build pass |
| **5.5** | **PreID profiling 量化 + 廉价探测设计** | **1h** | **简单图退步 < 5%, 难图 PreID 可量化** |
| 6 | solve() 接入 PreID + A/B 烧板 (难图 + 简单图) | 1.5h | `(1,1,0)` 解难图 + `(0,0,0)` 0-diff |
| 7 | 收尾 + commit + CHANGELOG | 0.5h | commit + 记忆 |
| **总** | | **~12-14h** | |

---



- `BOMB_BLAST_RADIUS` 两边都是 0 (1×1), **不需要为移植改它**
- 移植代码量精确清单已出, 总 **.h ~250 行 + .cpp ~2500 行 + 接入 ~10 行 ≈ 2760 行**
- SDRAM 需 ≥ 320KB (已有 solver_malloc 池子能扛)
- 最大栈风险点: `semantic_preid_run_loop` 13KB 局部 `applied_deltas[]` → 移植时改堆分配
- `decision_invalidate_cache` + `decision_delta_bridges` 在 frommao 源码中**已定义但未调用** (dead-but-declared) → 一并移植但保持死代码状态, 不要试图自创调用点

---

## 7.3 `semantic_preid_pick_bomb_candidate` 778 行精读结论 (Agent 第三轮)

### 7.3.1 灵魂

> **778 行 = 用 graph-edges-delta 做"虚拟可达性扩展"(粗筛, cheap) → 用真实 A* (`solve_subtask_by_pos`) 做"物理验证"(细筛, 慢但权威) → 三段 gain 综合打分, 选出能让物理推箱 *strict* 新增一个 (box→target) 的最优 (bomb, wall) pair**.

两层 verify 串联: `decision_score_delta_expansion` 极快但乐观(只看 graph push-edge 增量); `verify_wall_online` 真跑 A*, 极慢但权威. 所有 score/gain 全部以**物理验证后**的结果为准.

### 7.3.2 函数三层骨架

| 层 | 行号 | 作用 |
|---|---|---|
| **入口 + physical_before** | L6625-6677 | sanity check; 算物理可达; **若 physical_before 已 perfect_matching → 直接 return false 不炸** |
| **lambda `bomb_wall_order_cost`** | L6679-6685 | bomb↔wall 曼哈顿+对角惩罚, 用于排序 |
| **lambda `verify_wall_online` (290 行核心)** | L6687-6976 | 物理验证主体, 算 score, 更新 best |
| **第一轮主循环: physical-missing fallback** | L6978-7002 | 沿 `astar_path_through_walls` 收墙逐个 verify, 第一颗成功就 return true |
| **lambda `build_local_delta_from_removed` (100 行)** | L7004-7104 | 重叠 bomb 情况下重建合并 delta |
| **拿 cache + 14 个 solver_malloc** | L7106-7195 | `decision_ensure_cache` + box/target/bomb reach 集 + wall_xxx 调度缓存表 |
| **wall_order 排序** | L7197-7240 | 按 wall→最近 bomb 距离插入排序; 每 wall 内 bomb 也按距离排 |
| **第二轮主循环: box_slot × target_slot × wall_order** | L7242-7371 | overlap 判定/fast path/score_delta_expansion 粗筛/verify_wall_online 细筛 |
| **solver_free 14 个堆数组** | L7372-7386 | 必须配对 free |
| **return** | L7388-7395 | best.found 决定 true/false |

### 7.3.3 三段 gain 合成 score 公式 (L6942-6948)

```c
int score = physical_gain_box_any   * 20000   // 物理层新增"任一可推"的 box 数
          + physical_gain_target_any * 20000   // 物理层新增"任一可被推"的 target 数
          + gain_reach              *  1000   // graph 层新增 (box,target) 可达对数
          + removed.size            *    50   // blast 区面积 (附带破坏价值)
          + expansion_score / 10              // graph 粗筛分作 tie-break
          - best_bomb_cost                    // bomb→wall 真实 A* 代价(代价低胜)
          - best_push_cost / 4;               // box→target 推送 A* 代价
```

**关键认知调整**:
- **没有 "direct unlock 总赢 gain" 的独立分支**! ahead.cpp 的 `if (a.direct != b.direct) return a.direct` 哲学**这里改用 score 量级差实现** (`physical_*_any * 20000` vs `gain_reach * 1000` 差 20 倍 → 一颗能物理解锁的 bomb score 必然 ≥20000 起步, 必胜只 graph 解锁的).
- **`SEMANTIC_PREID_MAX_BOMB_COST=120`** 是 hard reject (bomb A* cost > 120 直接 continue 抛弃), 不是扣分.
- best 更新: `score > best.score || (score == best.score && bomb_cost < best.bomb_cost)` — 严格大于, tie 时 cost 小者胜.

### 7.3.4 内嵌 lambda `build_local_delta_from_removed` (L7004-7104) 关键认知

- **签名**: `[&](graph, wall, removed[], n, out_delta) → bool`
- **`[&]` 捕获仅为方便, 实际只用 `rows/cols/this`** → 理论上可抽成成员函数, 但抄的时候**保持内嵌不动**, 别试图重构
- **跟 `decision_build_bomb_delta` 的本质区别**: 后者输入"wall", 内部 `collect_blast_tiles` 自己算 removed; 这个 lambda 输入"已经被炸掉的 tile 列表 removed[]" → 用于把当前 wall 的 delta.removed **与所有 overlap 的 applied_deltas[ai].removed[] 合并去重** 后重算虚边, 这是**链式 bomb 的精确建模**
- **关键编码**: 节点 ID 混合用两套
  - 原 graph 节点: `graph.cell_node[r][c]` (小整数)
  - 被炸虚节点: `DECISION_NEW_NODE_BASE + r * SOLVER_REPLAY_MAX_COLS + c = 1000 + r*16 + c`
  - `+1000` 偏移避免冲突, `collect_reachable_with_deltas` 内部能识别两种 ID

### 7.3.5 **新发现的栈风险点 (比之前估算严重得多)**

之前只识别了 `semantic_preid_run_loop` 13KB 栈数组. 这次精读发现:

| 位置 | 数组 | 大小 | 处理 |
|---|---|---|---|
| `semantic_preid_run_loop` L7400+ | `DecisionBombDelta applied_deltas[MAX_BOXES]` | **13KB** | 改堆 (已定) |
| `decision_score_delta_expansion` L6377-6378 | 2 个 `int[DECISION_MAX_REACH_NODES]` | **~3.3KB** (617×2×int) | **新发现**: 被外层循环高频调用, 每次进函数都炸栈. 改: 让 caller 传 scratch 缓冲区 |
| `verify_wall_online` L6760 | `point saved_bombs[MAX_BOXES]` | 128B | 保持 (小) |
| `pick_bomb_candidate` L6649 | `uint8_t verified_wall[12][16]` | 192B | 保持 (小) |
| `pick_bomb_candidate` L7260 | `point overlap_removed[DECISION_MAX_BLAST_TILES]` | 200B | 保持 (小) |

**3.3KB × 函数调用栈深度** = `pick_bomb_candidate` 主循环 → `decision_score_delta_expansion` 每次 push 3.3KB. RT1064 主栈 8KB 边缘, 加上 13KB 已经爆.

**Phase 5 改造方案升级**:
1. `applied_deltas[]` (13KB) → solver_malloc 一次, 函数末 free
2. `decision_score_delta_expansion` 两个 1.6KB 数组 → **改函数签名加两个 scratch int* 参数**, caller 在 pick_bomb_candidate 顶部 solver_malloc 一次复用 (因为 box_reach[] 等已经 malloc 了, 多两个无所谓)

### 7.3.6 移植期间**唯一允许的改动** (最终明确)

照抄期间只能改这 3 类:
1. **字符串字面量**: 日志 tag 调整为我们项目风格
2. **include 路径** 调整
3. **栈→堆改造 (2 处, 不是 1 处)**:
   - `semantic_preid_run_loop` 内 `applied_deltas[MAX_BOXES]` 改 solver_malloc
   - `decision_score_delta_expansion` 两个 scratch 数组改 caller 提供, 顶部 solver_malloc + 函数末 free
   - **签名改动需要同步改 .h 声明 + 所有调用点 (pick_bomb_candidate 内多次调用)**

其他**坚决不改**: 包括 fast-path 缓存逻辑、insertion-sort、12 处陷阱清单中的所有"看似可简化"的代码.

### 7.3.7 12 处设计陷阱 (照抄时逐条对照)

精读 agent 标定的潜在踩坑点 (按行号顺序):

1. **L6676-6677**: `physical_before_*` *覆盖* graph `before_*_any` 的 memcpy, 漏抄 → gain 全乱
2. **L6789-6790 vs L6927-6938 vs L6969-6970**: 三套 gain 变量名相似 (`gain_box_any` 丢弃 / `physical_gain_box_any` 写 best / `before/after_box_any` 过程数组), 别写错
3. **L6962-6963**: best 更新用严格 `>`, tie 时 `bomb_cost < best.bomb_cost` 胜 (别写 `>=`)
4. **L6767-6770**: bomb swap-and-pop, `best_bomb < bomb_count-1` 才 swap. restore 时整体复原, 不要逐个 swap 回
5. **L6815-6817**: restore 把 removed tile 全部填回 `'#'` (依赖 `collect_blast_tiles skip_player=true, skip_boxes=true` 保证 removed 全是墙)
6. **L7281-7304 fast path**: `wall_scored && !wall_accepted` 全局 continue → 同一 wall 在 graph 层一旦 reject, 所有 (bs,ts) 组合都不会再考虑 (仅非 overlap 情况)
7. **L7212-7225 wall_bomb_order 插入排序**: 容量满 MAX_BOXES 时丢末位, while 循环 + if 写入顺序微妙, **不要重排**
8. **L7257 vs L7258 顺序**: 先 `candidate_rejected` 再 `wall_sent_to_verify`, 颠倒会破坏 caller/callee scope 语义
9. **L7339 `accepted_bridge = direct_bridge && expansion_score > 0`**: 有 bridge 但 expansion_score 被扣到 0 也 reject
10. **L7311 双重 memset**: `build_local_delta_from_removed` 内部已 memset, 这里再 memset 是双重保险, **别删**
11. **`break` 跳出层数**: L6755 跳 bomb 循环, L7300/L7366 跳 wall_bomb_order, 没有 break 跳 box_slot/target_slot → 本函数只返回单颗 bomb, 链式靠 caller (`run_loop`) 反复调
12. **栈数组隐藏**: `decision_score_delta_expansion` 内两个 1.6KB int 数组, 被本函数高频调用导致栈累积 → 见 7.3.5

### 7.3.8 14 个 solver_malloc 配对 + 错误路径

主算法分支内分配的堆数组:
```
L7118 box_reach          (MAX_BOXES × DECISION_MAX_REACH_NODES × sizeof(int))
L7120 target_reach       (MAX_TARGETS × ... × sizeof(int))
L7122 box_reach_count    (MAX_BOXES × sizeof(int))
L7124 target_reach_count
L7126 bomb_reach
L7128 bomb_reach_count
L7181 wall_order         (DECISION_MAX_BOMB_DELTAS × sizeof(int) = 192 × 4 = 768B)
L7183 wall_order_score
L7185 wall_bomb_order    (DECISION_MAX_BOMB_DELTAS × MAX_BOXES × sizeof(int))
L7187 wall_bomb_order_count
L7189 wall_scored        (192 × 1B)
L7191 wall_accepted
L7193 wall_score_cache   (192 × 4B)
L7195 wall_sent_to_verify
```

全部在 L7372-7386 配对 free. **每个 malloc 后都有 `if (xxx)` NULL 检查**, 设计陷阱: 如果 box_reach 等成功但 wall_xxx 失败, 主循环进入但 wall_order_count=0 啥都不做就正常 free → 安全但低效, **抄就行不要"修复"**.

### 7.3.9 跟 ahead.cpp `chooseBombForBox` (75 行) 对比

| 维度 | ahead.cpp (75 行) | frommao (778 行) |
|---|---|---|
| 评分 | `boxGain*2 + targetGain`, direct unlock 单独最高优先级 (`a.direct != b.direct return a.direct`) | 7 项加权 score, direct vs gain 用量级差 (×20000 vs ×1000) 隐式实现 |
| 链式 bomb | 无 | `applied_deltas[]` + `decision_delta_overlaps` + `build_local_delta_from_removed` |
| reject 列表 | 无 | `rejected` 黑名单 + `verified_wall[][]` 单次去重 |
| 物理验证 | 无 (纯 graph 层) | `verify_wall_online` 跑 `solve_subtask_by_pos` A* + strict_new_push_verified 严格门控 + 现场 save/restore |
| Sparse id 虚边 | 无 (真改 grid 重建 graph) | `DECISION_NEW_NODE_BASE=1000` 编码 + `collect_reachable_with_deltas` 增量 BFS |
| 缓存 | 无 | `decision_graph_cache` + `bomb_table_cache` + `wall_score_cache[]` + `wall_scored[]/accepted[]/sent_to_verify[]` |
| 排序 | 无 | `wall_order[]` (按 wall→最近 bomb 距离) + `wall_bomb_order[][]` (每 wall 内 bomb 排序) |

ahead.cpp 多出来的 ~700 行全是工程加固 + 性能优化 (链式/缓存/排序/物理验证/sparse id), 算法核心 (direct 优先 + dual-side gain) 在 frommao 里被改成更精细的 score 公式 + 7 项 tie-break.

---

## 八、下次会话开干顺序 (走方案 B, 已根据调查细化)

> ⚠️ 全程 `isolation: "worktree"`, 默认 `ENABLE_DECISION_GRAPH=0 / ENABLE_PREID_PLANNING=0 / ENABLE_PHASE2_GRAPH_RERANK=0`, 任何阶段失败都能 0-diff 回滚.
>
> ⚠️ **核心原则**: frommao 代码原样照抄, **不做任何"优化/重命名/精简"**. 移植期间唯一允许改的是:
> 1. 字符串字面量 (日志 tag)
> 2. include 路径
> 3. 上述 13KB 栈风险点改堆分配
>
> 别的所有"看着可以简化"都不动. 等移植完且烧板验证通过, 再做优化.

### Phase 0 (0.5 小时): 准备工作

- 新建 worktree 分支 `feat/frommao-decision-graph-port`
- 在 `docs/plans/` 下复制本报告到 `frommao-port-progress.md` 用于记录每阶段烧板结果

### Phase 1 (1 小时): .h 数据结构 + 宏 + 类成员声明

文件: `Project/CODE/semantic_solver_port.h`

- 新增 3 个总开关宏 (默认 0):
  ```c
  #define ENABLE_DECISION_GRAPH      0
  #define ENABLE_PREID_PLANNING      0
  #define ENABLE_PHASE2_GRAPH_RERANK 0
  ```
- 新增 PreID 5 个宏 (frommao .h L73-77, 直接照抄):
  ```c
  #define ENABLE_SEMANTIC_PREID_PLANNING     1   // 仅在 ENABLE_PREID_PLANNING=1 时生效
  #define SEMANTIC_PREID_MAX_ITER            16
  #define SEMANTIC_PREID_MAX_BOMBS_USED      16
  #define SEMANTIC_PREID_MIN_REMAINING_BOMBS 0
  #define SEMANTIC_PREID_MAX_BOMB_COST       120
  ```
- 类内 `#if ENABLE_DECISION_GRAPH` ... `#endif` 块内, 照抄 frommao .h L664-928 全部:
  - `PreIdReachabilityReport` / `PreIdBombCandidate` struct
  - DECISION enum (sizing constants)
  - `DecisionCellType` enum
  - `DecisionNode` / `DecisionGraph` / `DecisionEdge` / `DecisionBombDelta` / `DecisionBombTable` struct
  - 4 个 cache 成员声明 (`mutable DecisionGraph* decision_graph_cache;` 等)
  - 7 个 preid_* + 26 个 decision_* 函数原型
- **验证**: `keil build all` → 0 warning 0 error, binary size 跟 main 完全一致 (`#if 0` 不增加字节码).

### Phase 2 (2-3 小时): .cpp decision_* 函数实现

文件: `Project/CODE/semantic_solver_port.cpp`

- `#if ENABLE_DECISION_GRAPH` ... `#endif` 块内, 按 **依赖图 leaf-first** 顺序照抄 frommao .cpp:
  1. 14 个 leaf helper (~250 行): classify/merge/push/node_index/grid_is_wall/add_edge/...
  2. 9 个 graph builder (~400 行): build_graph/collect_reachable/collect_reachable_with_deltas/graph_distance/build_bomb_delta/build_bomb_table/score_delta_expansion/delta_bridges/ensure_cache
- ctor/dtor 内补 cache 字段初始化 + free (frommao L1555-1558 + L1593-1600)
- **验证**: build pass + binary size 一致 (`#if 0` 关掉).
  此阶段尚不接入任何调用路径, 仅验证 \"代码能编过\".

### Phase 3 (1 小时): Phase2 重排 + 接入

- 照抄 `decision_rank_phase2_tasks` (frommao .cpp L6552-6617, ~70 行)
- 在 `select_phase2_box_task` 入口插入接入 (frommao L5174-5180, 5 行 5 行 `#if ENABLE_PHASE2_GRAPH_RERANK`)
- **AB 验证**: 开 `(1,0,1)` (DECISION_GRAPH=1 + PREID=0 + RERANK=1), 烧板跑简单图 (map_2/3/4) 看 sdbg 耗时**不退步** + 同样能解.

### Phase 4 (1 小时): PreID 5 件套 + helper

- 照抄 `semantic_preid_augment_match` / `_evaluate_reachability` / `_evaluate_physical_reachability` / `_log_report` / `_candidate_rejected` (~190 行)
- 全部 `#if ENABLE_PREID_PLANNING` 包
- **验证**: build pass, 默认 PREID=0 binary 一致.

### Phase 5 (3-4 小时, 升级版): PreID 主体 (重头戏)

- 照抄 `semantic_preid_pick_bomb_candidate` (frommao .cpp L6619-7396, **778 行**, 含 3 个内嵌 lambda — 全保持内嵌不抽出)
- 照抄 `semantic_preid_run_loop` (frommao .cpp L7398-7587, **189 行**)

**栈→堆改造 (2 处, 不是 1 处)**:

1. **`run_loop` 内 `applied_deltas[MAX_BOXES]` (13KB)** → 函数入口 solver_malloc, 末尾 solver_free, 全部错误 return 路径加 free 兜底
2. **`decision_score_delta_expansion` 两个 scratch `int[DECISION_MAX_REACH_NODES]` (各 1.6KB, 共 3.3KB)** → 改函数签名加 2 个 `int* scratch_a, int* scratch_b` 参数, 由 `pick_bomb_candidate` 在 L7118 那波 solver_malloc 时一起 malloc 两个 scratch 缓冲区. 复用同一对 scratch 供整个外层 box×target×wall 循环使用 (因为是单线程纯过程式调用, 复用安全).
   - 同步改 .h 函数声明
   - 同步改所有调用点: 本函数有 L7331/L7333 两处调 (粗筛分支), 还要检查 `semantic_preid_run_loop` 和其他可能的调用者

**其他坚决不改**:
- fast-path 缓存逻辑 (L7281-7304)
- 14 个 solver_malloc 错误处理路径 (NULL 检查 + 部分失败仍能跑空循环 free)
- insertion-sort (L7212-7225)
- 12 处陷阱清单中的所有"看似可简化"代码

**抄完后逐行对照 7.3.7 的 12 处陷阱**, 每条打勾确认没踩.

**验证**: build pass, 默认 ENABLE_PREID_PLANNING=0 binary 跟 main 一致.

### Phase 6 (1 小时): solve() 接入 PreID + 烧板

- 在 `solve()` 中, phase0 完成之后 phase1 之前的位置 (对应 frommao L10052), 加:
  ```cpp
  #if ENABLE_PREID_PLANNING
      if (game_mode != GAME_MODE_CLASSIC) {
          if (!semantic_preid_run_loop()) {
              stage_abort("preid");
              return;
          }
      }
  #endif
  ```
- **AB 验证**:
  - 关 (默认 `(0,0,0)`): 烧板跑 map_2/3/4 → 跟当前完全一致
  - 开 `(1,1,0)`: 烧板跑**难图** (用户提到"我们解不了 frommao 能解的"那张) → 应该能解
  - 开 `(1,1,1)`: 烧板再跑 map_2/3/4 → 不退步

### Phase 7 (0.5 小时): 收尾

- 把 `V30_ENABLED` 默认改 0, v30_port 保留为 sdbg 独立调试工具
- 默认配置:
  - `ENABLE_DECISION_GRAPH = 1`
  - `ENABLE_PREID_PLANNING = 1`
  - `ENABLE_PHASE2_GRAPH_RERANK = 1` (如果 phase3 烧板没退步)
- commit message: `feat(solver): 移植 frommao decision-graph + preid 阶段 [frommao-port-v1]`
- 更新 CHANGELOG / memory

---

## 九、参考调查产物 (本次会话已采集)

本次会话已并行跑 6 个 Explore agent (两轮各 3 个), 关键产出:

**第一轮 (定位)**:
1. `route_plan_solver_ahead.cpp` 完整解读 (PC DFS 版, 含调用图 + 10 段关键代码 + 5 个原语清单)
2. v30_port 现状清单 (5 档宏失效真相 + 每个 v30_* 函数完成度 + bomb_table 半成品细节)
3. 我们 vs frommao 差异对比 (成员函数三分类 + SOLVER_* 宏 + 7+7 长短互补)

**第二轮 (深度, 决策拍板用)**:
4. 关键宏对照 (`BOMB_BLAST_RADIUS=0` 一致 + PreID 5 宏 + DECISION enum + 我们独有 SOLVER_* 全保留)
5. 精确行号清单 + SDRAM/栈估算 (.h L664-928 + .cpp L5614-7587 全部行号区间 + 13KB 栈风险点)
6. 方案 B/C 评估 (V30Graph dense idx vs DecisionGraph sparse id + 1000+ 虚节点编码不兼容, 方案 C 净增几百行高风险)

---

## 十、一句话总结给下次会话的我

> 当前 v30_port 是一套**完整移植了 PC 版 DFS 强算法但完全没接生产 solve() 的死代码**;
> 而"难图能解"的真正 baseline 是 **frommao_Project 单片机版的 `decision_*` + `semantic_preid_*`** (无 DFS, 贪心+预处理表+sparse id 虚节点增量 BFS 风格);
> **走方案 B**: 抛弃 v30_port 复用尝试 (方案 C 已验证净亏), 按 7 个 Phase 顺序照抄 frommao 的 .h L664-928 + .cpp L5614-7587 (~2760 行), 全部 3 宏 `#if ENABLE_DECISION_GRAPH/PREID_PLANNING/PHASE2_GRAPH_RERANK` 默认 0 包住.
> **核心 778 行函数 `semantic_preid_pick_bomb_candidate` 灵魂**: 用 graph-edges-delta 粗筛 + 真实 A* 物理验证细筛 + 7 项 score (`physical_*_any * 20000 + gain_reach * 1000 + tie-breaks`), 选出物理 strict 新增一个 (box,target) 配对的最优 bomb.
> **允许的 2 处栈→堆改造**: `run_loop` 内 13KB `applied_deltas[]`, `decision_score_delta_expansion` 两个 1.6KB scratch (改签名加参数).
> 我们的 closure-at-entry 早退 + 全部 SOLVER_* 宏**完整保留**, 与 frommao 那套完全正交.
> SDRAM 需 ≥ 320KB (cache 常驻 215KB + 临时 53KB), 主栈估算 +16KB 安全裕度.
> `BOMB_BLAST_RADIUS` 两边都是 0, 不动.
> **抄完逐行核对 7.3.7 的 12 处陷阱清单**, 每条打勾确认没踩.
> 总工期 ~11-12 小时 (Phase 5 升到 3-4h), 7 个独立 commit, 任一阶段失败 0-diff 回退.
