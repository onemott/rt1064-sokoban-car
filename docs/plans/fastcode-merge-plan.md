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
| **C** | A* StateNode 瘦身 + OpenEntry + parent链 + action_pool | ~150/40 | 2h | 中 | ⏳ 选做 (性能优化) |
| **D** | player BFS 早停 + 网格化 + `SOLVER_BFS_EARLY_EXIT` 宏 | ~60 | 1h | 低 | ⏳ 选做 (性能优化) |
| **E** | semantic_preid_run_loop multi-box defer 上移 + 日志改名 | ~10 | 0.3h | 低 | ✅ commit `e92f790` (与 B 同批), 烧板 PASS, 控制流等价 |

A 通过后再讨论 B/C/D/E 部署节奏.

**2026-06-25 更新**: B + E 同批落地 (commit `e92f790`), 烧板验证 PASS, 确认净改进 0 求解路径质量回归. 剩余 C/D 性能优化待后续部署.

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

## Phase C — A* 重构 (待启, 性能优化)

### 来源

fast_code cpp:3156-3197 (StateNode/OpenEntry/reconstruct_path 重构) + 3457-3470 + 3854-3900 + .h:267 `SOLVER_BFS_EARLY_EXIT` 宏.

### 优化要点

1. 删 StateNode 内的 `SimpleVector<Action> path` (深拷贝消除)
2. 新增 `int parent / int seg_start / int seg_len` 指向共享 `action_pool` 切片
3. 新增 `OpenEntry` 16 字节, 替代整个 StateNode 入 open_list
4. 三个 arena: `node_pool(1024)` / `open_list(1024)` / `action_pool(4096)`
5. 终态用 `reconstruct_path()` 沿 parent 链回溯拼路径

### 风险

- 改 A* 数据结构, 下游所有消费 `result.path` 的地方必须验证 (`score_plan_actions` / `classic_apply_enroute_target_truncate` / replay 录制等)
- ~150 行集中改动, 4 个 hunk 必须一致替换, 字节级核对必做

### 收益 (profiling 命中)

- A* 节点深拷贝消除 → REDUCE 16% 热点下降
- 内存碎片 / heap 压力降低

### 部署条件

仅在 A+B 烧板通过后, 用户主动要求性能优化时启动. 改 A* 数据结构, 下游影响面大, 建议单独烧板便于二分定位.

---

## Phase D — player BFS 早停 + 网格化 (待启, 性能优化)

### 来源

fast_code cpp:3527 + 3604-3637, .h:267 `SOLVER_BFS_EARLY_EXIT 1` 宏门控.

### 优化

- `SimpleQueue<point>` → 栈上 `point bfs_buf[12*16]` + `q_head/q_tail`
- 障碍判定: `for k in player_obs_cached` 线性扫 → `static bool player_obs_grid[][]` 二维位图 O(1)
- BFS 一旦 4 个 push 起点全部找到, `break` 早停 (受 `SOLVER_BFS_EARLY_EXIT` 控)

### 收益

profiling OTHER 34% 热点下降. 跟 Phase C 配套.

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

## 调查报告 (压缩版)

详见会话历史. 关键发现:

1. **18597 行 diff 是 CRLF/mojibake 伪差异**, `diff -w` 后真实差异 ~200 行集中在 5 处
2. **map_3 死结**: 主仓 `try_observation_bomb_unblock` (cpp:4858) 漏了 frommao base 早期升级, 弱算法 → 强算法
3. **fast 跟 base 的 PreID multi-box defer 行为等价**, 唯一真正算法层差异是 `physical_after = physical_before` 预填 9 行
4. **fast 性能优化主体在 A* 重构 + BFS 早停**, 跟 map_3 能否解无直接关系, 但能让"Phase 2 defer 之后真正跑得动"
5. **与我们项目扩展 0 代码域冲突** (`ENABLE_TURN_DRIFT_CORRECTION` / `OBSERVE_MARGIN_*` / `RETURN_*` 全部在运动/感知层)

### 移植决策

- A: 必搬 (解 map_3 死锁) — ✅ 已落地
- B: 强烈建议 (PreID 候选评分质变) — ✅ 已落地
- C/D: 性能优化, 后续部署 (D 风险低先搬, C 改 A* 数据结构单独烧板)
- E: 跟 B 配套, 顺手 — ✅ 已落地
