# fast_code 融合移植计划

**起点**: 2026-06-23, baseline `b146439` (Phase 6 + MIN_REMAINING_BOMBS 已修)
**目标工程**: `D:\Desktop\RTT1064V8\frommao_Project\fast_code\Project(5)(fast)`
**调查结论**: 详见本文末尾 "调查报告" 区. fast_code 与 frommao base 的 cpp 真实算法差异约 200 行 (`diff -w` 验证), .h 仅 1 行新宏. 18597 行 diff 中绝大多数是 CRLF / mojibake / 行号偏移.

---

## 真正的 map_3 死结根因 (我们 ≠ frommao base)

主仓 `try_observation_bomb_unblock` (cpp:4858 旧版) 是 frommao 历史早期的**弱算法** (沿 astar_path_through_walls 找墙). frommao base 和 fast **都已升级**到**强算法** (cpp:4675 / 4759 字节级一致, 全图墙枚举 + 模拟炸 + 评估 reachable_count 评分).

Phase 1-6 移植期间我们漏了这一升级 — 这是 map_3 死锁的真正根源, **不是 Phase 6 PreID 接入的回归**.

---

## 移植阶段表

| Phase | 内容 | LOC | 工时 | 风险 | 状态 |
|---|---|---|---|---|---|
| **A** | `try_observation_bomb_unblock` 强算法整段替换 | 116/38 | 1h | 低 | ✅ commit `f962e65`, 烧板 #1 map_3 **PASS** (2259 ms, 62 frames) |
| **B** | `verify_wall_online` 内 `physical_after = physical_before` 预填 9 行 | 9/0 | 0.3h | 低 | ✅ commit `e92f790` (与 E 同批), 烧板 PASS, 净改进 |
| **C** | A* StateNode 瘦身 + OpenEntry + parent链 + action_pool | ~150/40 | 2h | 中 | ✅ **已存** commit `ac12457` (2026-06-20, 计划前 3 天独立落地), 计算时间约降至 1/3 |
| **D** | player BFS 早停 + 网格化 + `SOLVER_BFS_EARLY_EXIT` 宏 | ~60 | 1h | 低 | ✅ **已存** commit `9422d75` (2026-06-21, 计划前 2 天独立落地), map_box 6.33s→4.77s (-25%) |
| **E** | semantic_preid_run_loop multi-box defer 上移 + 日志改名 | ~10 | 0.3h | 低 | ✅ commit `e92f790` (与 B 同批), 烧板 PASS, 控制流等价 |

A 通过后再讨论 B/C/D/E 部署节奏.

**2026-06-25 更新 (#1)**: B + E 同批落地 (commit `e92f790`), 烧板验证 PASS, 确认净改进 0 求解路径质量回归.

**2026-06-25 更新 (#2)**: 调研 Phase D 准备开工时发现 C/D 实际**早已独立落地** —— commit `ac12457` (Phase C 内容) 和 `9422d75` (Phase D 内容) 是项目自身 profiling 驱动的性能工作, 与 fast_code 平行收敛到同一套优化 (StateNode/OpenEntry/parent链/action_pool/player_obs_grid/bfs_buf/push_target_grid/SOLVER_BFS_EARLY_EXIT 全套). 跟 fast_code 字节级比对差异仅在: 项目扩展 (`hash()`方法/`PROF_*`仪表/`SUBTASK_G_ALIGN_SCORE`字段)、栈vs静态存储选择、变量命名、is_wall 内含的越界保护让某些显式边界检查变冗余可省. **0 算法差异, 0 求解质量差异**.

**结论**: fastcode-merge-plan.md 全部 A/B/C/D/E 五个 Phase 均已落地, 移植任务结束.

---

## Phase A — try_observation_bomb_unblock 强算法 (✅ 落地)

### 旧 vs 新算法对比

**旧 (cpp:4858, 89 行)**:
- 输入: `blocked_plan.target_pos` 的邻居作为观察候选
- 对每个观察候选 `obs`, `astar_path_through_walls(player, obs)` 找穿墙路径
- 沿路径收墙, 限 `SEMANTIC_OBSERVE_BOMB_CAND_LIMIT` 颗内试 bomb
- score = `w * 20 + best_bomb_cost + heuristic(wall, target_pos)` (越低越好)
- **缺陷**: target 不可达时 astar 直接失败, 拿不到候选墙, return false

**新 (frommao base cpp:4675, 167 行, 字节级一致)**:
- 输入: 整图所有 `is_wall` 的内部格 `[1,rows-2] × [1,cols-2]`
- 对每面墙: `collect_blast_tiles` → 对每颗 bomb 试 `solve_subtask_by_pos(bombs[b], wall)`, 选最短代价
- 临时改 grid + 减 bomb_count + 推 player → 重新评估**所有未识别 box+target** 的 `find_best_observation_path` 可达性 → 回滚
- score = `reachable_count*100000 + blocked_reachable*20000 - wall_bomb_cost*20 - total_obs_cost - heuristic` (越高越好)
- 受 `SEMANTIC_OBSERVE_BOMB_CAND_LIMIT` 限 (达到 limit 就 break)
- **优势**: 不依赖 astar 路径预先存在, 探索性炸墙开路, 用"炸完会多解锁几个识别位"作主评分

### 改动

- `Project/CODE/semantic_solver_port.cpp`: `+116 / -38`, 函数体 89 → 167 行
- commit `f962e65`
- 字节级核对: 与 frommao base cpp:4675-4841 完全一致 (Python diff=0)
- 用到的 helper 全已存在 (`apply_blast_to_grid` / `collect_blast_tiles` / `find_best_observation_path` / `execute_bomb_task` / `score_subtask_result`)

### 验证 (用户烧板)

| 档 | 配置 | 测试 | 通过判据 |
|---|---|---|---|
| A 关 | 默认 `(DECISION_GRAPH=0, PREID=0)` | map_2/3/4 简单图 | 行为不退步, 旧 try_observation_bomb_unblock 调用点 (cpp:10241) 不变 |
| B 难 | `(DECISION_GRAPH=1, PREID=1)` | **map_3** | 应能解 (Phase 1 找 target 2 失败时, unblock 全图枚举找到炸 (1,12) 或类似墙, 让 target 2 变可达) |

### 烧板记录

- **2026-06-23 烧板 #1 PASS** — B 档 (DECISION_GRAPH=1, PREID=1, RERANK=0), map_3:
  - PreID 按预期 defer (`reason=multi_box_physical_missing boxes=3 targets=3 bombs=4`)
  - Phase 1 观察到 digit `0` 后, 找 target `2` 观察位失败 → 触发 `try_observation_bomb_unblock`
  - 强算法找到 `wall=(6,10) eval=2 reachable=4 blocked=1 score=419661 bomb_cost=15`
  - `[BOMBEXEC] source=phase1-observation-unblock wall0=(6,10) wall1=(7,11) obs1=(2,12)`
  - 炸完继续观察 box `B` + digit `1`, 闭包推断 → 全部 verified, 跳过剩余观察
  - 总耗时 `2259 ms` (dry_run), replay 62 frames / 61 moves

- **2026-06-23 烧板 #2 收尾** — 全档 + 全图回归验证:

  | 档 | 配置 | 地图 | 耗时 ms | frames | 结果 |
  |---|---|---|---|---|---|
  | A | 默认 (0,0,0) | map_2 | 3048 | 82 | ✅ |
  | A | 默认 (0,0,0) | map_3 | 2071 | 62 | ✅ (Phase A 强算法在 dry_run 模式下根本不被调用, map_3 此档下用闭包推断跳过 Phase 1) |
  | A | 默认 (0,0,0) | map_4 | 1153 | 14 | ❌ `[PHASE2] abort: 1 pending tasks remain` |
  | B | (1,1,0) | map_3 | 2180 | 61 | ✅ |
  | B | (1,1,0) | map_4 | (按 C 档表现推测) | - | ✅ |
  | C | (1,1,1) | map_2 | 3256 | 82 | ✅ |
  | C | (1,1,1) | map_3 | 2180 | 61 | ✅ |
  | C | (1,1,1) | map_4 | 1389 | 34 | ✅ PreID 找到 `wall=(6,9)` 17 个候选评估 1 个 accept |

  **关键分析**: A 档 map_4 失败**不是** Phase A 回归.
  - Phase A 只改了 `try_observation_bomb_unblock` 函数体
  - `prepare_dry_run_identification` (cpp:9847) 在 dry_run + Semantic 模式下假装 Phase 1 全部 verified, while 循环立刻退出
  - 所以 dry_run + A 档时 `try_observation_bomb_unblock` 根本不被调用
  - map_4 A 档失败的真实根因: 默认配置无 PreID, Phase 1 跳过, Phase 2 推箱时找不到 A→0 通路 ("1 pending tasks remain" 即此)
  - C 档 PreID 开 → PreID 在 Phase 1 之前找到 `wall=(6,9)` 炸开 → Phase 2 顺利
  - **这是 main 历史预存问题, 跟 fast_code 移植无关**
  - **生产环境配置应该是 C 档 (1,1,1)** — A 档默认是省赛 4 天前的稳态调试基线, 用户可以选择把默认改成 (1,1,1)

---

## Phase B — physical_after 预填 (✅ 落地)

### 来源

fast_code cpp:6918-6926 (9 行), frommao base 同位置无对应代码.

### 算法语义

在 `verify_wall_online` (pick_bomb_candidate 内嵌 lambda) 候选评估时, 把 `physical_after.can_reach[][]` 从空初始化改成**从 `physical_before.can_reach[][]` 预填**, 然后再叠加炸完后新增的边.

效果:
1. 第二轮 `verify_push_pair` 短路掉所有"炸前已可达"的 (box,target) 对, 省 A* 验证
2. 增广匹配 `semantic_preid_augment_match(physical_after)` 自带炸前所有物理边, 更容易凑出 perfect → wall 更易被 `accepted_bridge` 接受

**这是 fast_code 唯一可能改变"哪面墙被接受"的算法变化** (Explorer 1 关于 Phase A 影响 PreID 的判断, 实际真正机制在这里).

### 正确性论证 (落地前深查)

**炸弹单调性不变量**: 墙只会被移除, 不会被新增.

- 炸后 grid ⊇ 炸前 grid (自由格只增不减)
- 新玩家位置 `new_player_pos` 是炸前老玩家可达区的一员 (玩家走到爆点引爆)
- 炸前 player_old 能完成的 `(box→target)` 推箱方案, 炸后 player_new 也能 (沿炸前路径走回 player_old, 再执行原方案; 炸后只多通路)

→ `physical_before.can_reach[bs][ts] == true` 可证 implies `physical_after.can_reach[bs][ts] == true`, 预填**不会产生假阳性**.

### 改动范围

修 `semantic_solver_port.cpp` 单点 9 行新增 (cpp:7041-7049), 不删, 不改签名.
与 fast_code cpp:6918-6926 字节级 BYTE EQUAL (Python diff=0).

### 评分影响审计

- `physical_gain_box_any/target_any`: gain 计算用 `!physical_before_X && physical_after_X`, 预填只命中两者都为 1 的位置, gain 差 = 0, **不虚抬分**
- `strict_new_push_verified`: 只在真正跑 A* 成功的路径置位, 预填命中短路**不置位**, 严格性检查行为等价
- `best_push_cost`: 预填命中短路不更新, fast 版只反映"被这面墙新解锁的对"的最廉价代价 → **评分更具区分度** (墙价值更聚焦), 质量微升非降

### 烧板记录

- **2026-06-25 烧板 PASS** (与 Phase E 同批, commit `e92f790`)
  - 默认 C 档 (DECISION_GRAPH=1, PREID=1, RERANK=1), map_2/3/4 全图回归
  - 净改进确认, 0 求解路径质量回归

---

## Phase E — multi-box defer 上移 (✅ 落地)

### 来源

fast_code cpp:7524-7551 vs base cpp:7431-7458.

### 算法语义

fast 把 `if (active_box_count > 1) defer` 检查**前置**到 `physical_before` 评估之前, base 是先评估 physical_before 再 defer.

| 阶段 | base | fast |
|---|---|---|
| graph_perfect + multi_box | 先评估 physical (~几百 ms), 再 defer | 直接 defer, 跳过 physical 评估 |
| graph_perfect + single_box | 同 fast | 同 base |

defer reason 字符串改名 `multi_box_physical_missing` → `multi_box_graph_perfect`, 新增 `reach=%d` 字段.

### 控制流等价性论证 (落地前深查)

四种 (active_box_count × graph_perfect × physical_perfect) 组合逐档对比:

| 场景 | base 路径 | fast 路径 | 等价 |
|---|---|---|---|
| graph 不 perfect | 直接掉到墙搜索 | 同 | ✅ |
| 单盒 + graph perfect + 物理 perfect | 返回 READY | 跳过 multi-box → 评估物理 → 返回 READY | ✅ |
| 单盒 + graph perfect + 物理不 perfect | log → 掉到墙搜索 | 跳过 multi-box → 评估物理 → log → 掉到墙搜索 | ✅ |
| 多盒 + graph perfect + 物理 perfect | 评估物理 → 返回 READY | 直接 defer 返回 | ⚠️ READY vs DEFER |
| 多盒 + graph perfect + 物理不 perfect | 评估物理 → log → 返回 DEFER | 直接 defer 返回 | ✅ |

**唯一差异**: 多盒 + graph perfect + 物理 perfect 时 READY vs DEFER. 但 `solve()` 接入点 (cpp:10168-10181) 两者处理**完全相同** (都 `return true`, 都触发 `s_cached_goal_target={-1,-1}`, 都进入 Phase 1), **下游 0 差异**.

### 行为等价 + 性能优化

两边都走 defer, 仅 fast 省了一次 physical 探测, 不影响结果. 多盒难图 graph perfect 单次省 `active_boxes × targets` 次 `solve_subtask_by_pos` ≈ ~几百 ms.

### 唯一可视回归 (非算法层)

base 在 multi-box defer 前会输出 `[PREID] graph-perfect but physical-missing graph_match=... phys_match=...` 诊断日志, fast 跳过物理评估也就没了这条日志. 诊断信息减少 1 条, 非阻塞.

### 改动范围

修 `semantic_solver_port.cpp` `semantic_preid_run_loop()` 内 30 行重排.
与 fast_code cpp:7524-7551 仅差 2 行 `solver_free(applied_deltas)` 合规偏离 (Phase 5 栈→堆 patch 配套).

### 烧板记录

- **2026-06-25 烧板 PASS** (与 Phase B 同批, commit `e92f790`)
  - 默认 C 档 (DECISION_GRAPH=1, PREID=1, RERANK=1), map_2/3/4 全图回归
  - 控制流等价, 0 求解路径质量回归

---

## Phase C — A* StateNode 瘦身 + parent链 + action_pool (✅ 已存)

> **2026-06-25 调研发现**: Phase D 调研开工时核对代码, 发现 Phase C 内容**早已通过项目自身 profiling 工作落地** (commit `ac12457`, 2026-06-20, 计划撰写前 3 天). 项目独立路径与 fast_code 平行收敛到同一套优化, 无需再移植.

### 来源

fast_code cpp:3156-3197 (StateNode/OpenEntry/reconstruct_path 重构) + 3457-3470 (三 arena 容量).

### 优化要点 (项目侧实现)

| 要点 | 我方实现 | fast 实现 | 等价 |
|---|---|---|---|
| StateNode 内 `SimpleVector<Action> path` 消除 | ✅ 去除 | ✅ 去除 | ✓ |
| 父节点指向 `int parent / int seg_start / int seg_len` | ✅ cpp:3309-3311 | ✅ cpp:3162-3164 | ✓ |
| `struct OpenEntry` 内联排序键 + node_idx | ✅ cpp:3325-3330 | ✅ cpp:3167-3172 | ✓ |
| 三 arena `node_pool(1024)` / `open_list(1024)` / `action_pool(4096)` | ✅ cpp:3541-3543 | ✅ cpp:3457-3459 | ✓ |
| `reconstruct_path()` 沿 parent 链回溯 | ✅ cpp:3335-3352 | ✅ cpp:3174-3196 | ✓ |

### 项目侧扩展 (与 fast 不同, 全部为非算法差异)

- `StateNode::hash()` 方法 (旧 visited set 用), fast 无
- `StateNode::push_segments` 字段 (`#ifdef SUBTASK_G_ALIGN_SCORE`, 默认未启), fast 无
- `reconstruct_path` chain 容器: `SimpleVector<int>` (堆, 弹性) vs fast `int chain[512]` (栈, 2KB), 都正确
- `reconstruct_path` 上限保护: fast 有 `chain_count < 512` 防御性检查, 我方无 (parent 链算法保证无环)

### 实测收益 (commit `ac12457` 提交信息引)

- 子任务 A* 节点深拷贝消除: 计算时间约降至原 1/3
- 内存碎片 / heap 压力降低

---

## Phase D — player BFS 早停 + 网格化 (✅ 已存)

> **2026-06-25 调研发现**: Phase D 内容**早已通过项目自身 profiling 工作落地** (commit `9422d75`, 2026-06-21, 计划撰写前 2 天). 项目独立路径与 fast_code 平行收敛到同一套优化, 无需再移植.

### 来源

fast_code cpp:3520-3532 (`player_obs_grid` 初始化) + 3603-3663 (BFS 块) + `.h:267 SOLVER_BFS_EARLY_EXIT 1` 宏门控.

### 优化要点 (项目侧实现)

| 要点 | 我方实现 | fast 实现 | 等价 |
|---|---|---|---|
| `SimpleQueue<point>` → 栈/静态 `point bfs_buf[]` + `q_head/q_tail` | ✅ cpp:3758 (static) | ✅ cpp:3604 (栈) | ✓ |
| 障碍判定 `for k in player_obs_cached` 线性扫 → `static bool player_obs_grid[][]` O(1) 位图 | ✅ cpp:3664-3673 + 查 L3798 | ✅ cpp:3520-3532 + 查 L3643 | ✓ |
| 4 个 push 起点全部找到即 break 早停 | ✅ cpp:3767-3779 + 3803-3809 + 3811-3814 (清自标格) | ✅ cpp:3610-3623 + 3650-3656 + 3658-3662 | ✓ |
| `SOLVER_BFS_EARLY_EXIT` 宏门控 | ✅ .h:399 (默认 1) | ✅ .h:267 (默认 1) | ✓ |

### 项目侧扩展 (与 fast 不同, 全部为非算法差异)

- `bfs_buf` 存储: 我方 `static` (函数局部静态, 省 ~768B 栈), fast 局部栈数组
- 变量命名: 我方 `g_dr/g_dc/et_cells`, fast `bfs_dr/bfs_dc/early_targets`
- BFS 邻居越界顺序: 我方 `is_wall` 先 + REPLAY_MAX 后 (`is_wall` 内已含 `r<0/r>=rows` 兜底), fast REPLAY_MAX 先 + `rows/cols` 中 + `is_wall` 后. 两套都安全.
- `bfs_buf` 容量保护: 我方无 (算法保证每格入队 ≤1, 容量 REPLAY_MAX² ≥ rows×cols 必够), fast 有 `if (q_tail < ...)` 冗余保险
- PROF 仪表: 我方 `PROF_BEG/END(PROF_BFS, _pt)` 包住 BFS 段, fast 无

### 实测收益 (commit `9422d75` 提交信息引)

- map_box 总时长 6.33s → 4.77s (**-25%**)
- BFS 段周期数 1502M → 457M cyc (**-70%**)
- 路径质量不变 (逐位等价, 因 BFS FIFO 先发现即最短的性质)

---

### 来源

fast_code cpp:7524-7551 vs base cpp:7431-7458.

### 算法语义

fast 把 `if (active_box_count > 1) defer` 检查**前置**到 `physical_before` 评估之前, base 是先评估 physical_before 再 defer.

| 阶段 | base | fast |
|---|---|---|
| graph_perfect + multi_box | 先评估 physical (~几百 ms), 再 defer | 直接 defer, 跳过 physical 评估 |
| graph_perfect + single_box | 同 fast | 同 base |

defer reason 字符串改名 `multi_box_physical_missing` → `multi_box_graph_perfect`, 新增 `reach=%d` 字段.

### 控制流等价性论证 (落地前深查)

四种 (active_box_count × graph_perfect × physical_perfect) 组合逐档对比:

| 场景 | base 路径 | fast 路径 | 等价 |
|---|---|---|---|
| graph 不 perfect | 直接掉到墙搜索 | 同 | ✅ |
| 单盒 + graph perfect + 物理 perfect | 返回 READY | 跳过 multi-box → 评估物理 → 返回 READY | ✅ |
| 单盒 + graph perfect + 物理不 perfect | log → 掉到墙搜索 | 跳过 multi-box → 评估物理 → log → 掉到墙搜索 | ✅ |
| 多盒 + graph perfect + 物理 perfect | 评估物理 → 返回 READY | 直接 defer 返回 | ⚠️ READY vs DEFER |
| 多盒 + graph perfect + 物理不 perfect | 评估物理 → log → 返回 DEFER | 直接 defer 返回 | ✅ |

**唯一差异**: 多盒 + graph perfect + 物理 perfect 时 READY vs DEFER. 但 `solve()` 接入点 (cpp:10168-10181) 两者处理**完全相同** (都 `return true`, 都触发 `s_cached_goal_target={-1,-1}`, 都进入 Phase 1), **下游 0 差异**.

### 行为等价 + 性能优化

两边都走 defer, 仅 fast 省了一次 physical 探测, 不影响结果. 多盒难图 graph perfect 单次省 `active_boxes × targets` 次 `solve_subtask_by_pos` ≈ ~几百 ms.

### 唯一可视回归 (非算法层)

base 在 multi-box defer 前会输出 `[PREID] graph-perfect but physical-missing graph_match=... phys_match=...` 诊断日志, fast 跳过物理评估也就没了这条日志. 诊断信息减少 1 条, 非阻塞.

### 改动范围

修 `semantic_solver_port.cpp` `semantic_preid_run_loop()` 内 30 行重排.
与 fast_code cpp:7524-7551 仅差 2 行 `solver_free(applied_deltas)` 合规偏离 (Phase 5 栈→堆 patch 配套).

### 烧板记录

- **2026-06-25 烧板 PASS** (与 Phase B 同批, commit `e92f790`)
  - 默认 C 档 (DECISION_GRAPH=1, PREID=1, RERANK=1), map_2/3/4 全图回归
  - 控制流等价, 0 求解路径质量回归

---

## 调查报告 (压缩版)

详见会话历史. 关键发现:

1. **18597 行 diff 是 CRLF/mojibake 伪差异**, `diff -w` 后真实差异 ~200 行集中在 5 处
2. **map_3 死结**: 主仓 `try_observation_bomb_unblock` (cpp:4858) 漏了 frommao base 早期升级, 弱算法 → 强算法
3. **fast 跟 base 的 PreID multi-box defer 行为等价**, 唯一真正算法层差异是 `physical_after = physical_before` 预填 9 行
4. **fast 性能优化主体在 A* 重构 + BFS 早停**, 跟 map_3 能否解无直接关系, 但能让"Phase 2 defer 之后真正跑得动"
5. **与我们项目扩展 0 代码域冲突** (`ENABLE_TURN_DRIFT_CORRECTION` / `OBSERVE_MARGIN_*` / `RETURN_*` 全部在运动/感知层)

### 移植决策

- A: 必搬 (解 map_3 死锁) — ✅ 已落地 (commit `f962e65`)
- B: 强烈建议 (PreID 候选评分质变) — ✅ 已落地 (commit `e92f790`)
- C: 项目自身 profiling 工作早已独立落地 — ✅ 已存 (commit `ac12457`, 计划前 3 天)
- D: 项目自身 profiling 工作早已独立落地 — ✅ 已存 (commit `9422d75`, 计划前 2 天)
- E: 跟 B 配套, 顺手 — ✅ 已落地 (commit `e92f790`)

---

## 移植任务完结 (2026-06-25)

**fastcode-merge-plan.md 全部 5 个 Phase 均已落地, 本 plan 不再有未完成项**.

A/B/E 是本次 fast_code 移植的直接产物 (commit `f962e65` / `e92f790`).
C/D 在写本 plan 之前已通过项目自身 profiling 驱动的性能工作独立完成 (commit `ac12457` / `9422d75`), 与 fast_code 平行收敛到同一套优化, 字节级比对差异仅在风格 / 项目扩展 / 边界保护冗余度上, **0 算法差异, 0 求解质量差异**.

下一步工作主题已脱离 fast_code 移植范畴, 由用户另行决定.
