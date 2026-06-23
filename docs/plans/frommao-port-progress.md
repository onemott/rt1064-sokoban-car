# frommao decision-graph + PreID 移植进度日志

> 调查报告 (只读引用): [v30-port-staged-investigation.md](v30-port-staged-investigation.md)
> 本文件: 每阶段烧板结果 / AB 验证 / 风险记录的活跃日志, 随 Phase 推进持续追加.

---

## 元信息

- 分支: `feat/frommao-decision-graph-port`
- Phase 0 起点 commit: `b59dacb` (main HEAD on 2026-06-23)
- 计划工期: ~11-12 小时, 8 个 Phase (含 Phase 5.5 量化)
- 默认宏: 全 `#if 0` 包住, 任一阶段失败 0-diff 回退
- 全局原则 (备忘录):
  - 照抄 frommao 代码, 只允许改: 日志 tag / include 路径 / `applied_deltas[16]` 13KB 栈→堆 / PreID 接入点后 `s_cached_goal_target = {-1,-1}` cache 失效
  - `BOMB_BLAST_RADIUS=0` 不动
  - `SEMANTIC_PREID_MIN_REMAINING_BOMBS` 取 1 而非 0 (留 1 颗给 Phase 2 兜底)
  - closure 早退 (cpp:4580) 绝对不动, PreID 插在 phase0 后 phase1 前
  - Keil 工程文件 (.uvprojx/.uvoptx) CRLF+BOM, 改完字节级核对; 用 Python 字节级编辑, 不用 Edit/Write

---

## Phase 状态总览

| Phase | 内容 | 状态 | 起 commit | 验证结果 |
|---|---|---|---|---|
| 0 | 准备工作 (分支 + 进度日志) | ✅ 通过 | b59dacb → e315426 | — |
| 1 | .h 宏 + 数据结构 + 类成员声明 | ✅ 通过 | e315426 → 8d709d9 | 0 error/0 新增 warning, axf 零字节码增量 (map 无 decision_*/preid_* 符号), Total ROM 363.50 KB baseline |
| 2 | .cpp decision_* 实现 (依赖图 leaf-first) | ✅ 通过 | f81ed4a → f788932 | 0 error/0 新增 warning, axf 372224 bytes (零增量), map 无 decision_* 符号 |
| 3 | Phase2 重排接入 (`decision_rank_phase2_tasks`) | 🟡 待编译验证 | 4e147da → be0c4d3 | 字节级双侧确认: 函数体 2371 B + 接入码 1156 B 与 frommao L6552-L6617/L5174-L5201 100% 相等 |
| 4 | PreID helper (5 件套) | ✅ 通过 | 4693aab → cf91ca9 | 0 error/0 新增 warning, axf 372224 bytes 零增量 (用户烧板 2026-06-23) |
| 5 | PreID 主体 (`pick_bomb_candidate` 778 + `run_loop` 189) | ✅ 通过 | c2b8b76 → c542b39 | 0 error/0 新增 warning, axf 372224 bytes 零增量 (用户烧板 2026-06-23) |
| 5.5 | 量化 + 廉价探测 gate 决策 | ⚪ 未开始 | — | — |
| 6 | 接入 solve() + 难图烧板 | ⚪ 未开始 | — | — |
| 7 | 收尾 (默认宏开启 + memory 更新) | ⚪ 未开始 | — | — |

图例: 🟢 进行中 / 🟡 待验证 / ✅ 通过 / ❌ 回退 / ⚪ 未开始

---

## Phase 0 — 准备工作

### 完成项

- [x] 主仓 baseline clean (commit `b59dacb`, maps.h sdbg 第一张地图调试变体已落盘为前置 commit)
- [x] 新建并切到 `feat/frommao-decision-graph-port` (从 `b59dacb` 派生)
- [x] 新建 `docs/plans/frommao-port-progress.md` 进度日志 (本文件)

### 待办

- [ ] Phase 0 自身 commit 落盘 (含本进度日志初始版本)

### 注意事项 (给后续 Phase 的 agent)

- Phase 1+ 派 worktree agent 必须用 `baseRef: head` 从本分支当前 head 派生 (而非默认 fresh, 见 worktree-baseref-pitfall.md)
- 派单前先 `git status` 主仓 clean, agent 报清单不符立即停
- Keil .uvprojx/.uvoptx 改完用 Python 字节级核对 CRLF+BOM 无漂移

---

## Phase 1 — .h 宏 + 数据结构

### 完成项

- [x] 顶部插入 3 个总开关宏 + 5 个 PreID 宏 (L59-73)
- [x] 类内 private 区追加 `#if ENABLE_DECISION_GRAPH` 大块 (L1089-1272, 184 行)
  - 2 个 struct: `PreIdReachabilityReport` / `PreIdBombCandidate`
  - 1 个匿名 enum (DECISION 7 个常量) + 1 个 `DecisionCellType` enum (5 个)
  - 5 个 struct: `DecisionNode/Graph/Edge/BombDelta/BombTable`
  - 4 个 mutable cache 成员
  - 7 个 `semantic_preid_*` + 24 个 `decision_*` 函数原型
- [x] 字节级写入: CRLF 单一行尾终止符, 无 BOM, 无 LF 混合
- [x] `SEMANTIC_PREID_MIN_REMAINING_BOMBS = 1` (非 frommao 原值 0, 留弹给 Phase 2)
- [x] `RT_NULL` 保留 frommao 风格不替换

### 改动 (worktree agent → 主仓 sync)

- Agent: `ae9e805afb9f7d626` (worktree `agent-a6522cddfc6632f1b`)
- 起 baseline: `e315426` (Phase 0 head)
- diff stat: `Project/CODE/semantic_solver_port.h | 199 +++` (1 file, 199 insertions, 0 deletions)
- agent 9 项自检 6 项 PASS (status / stat / file 编码 / wc / 前 5 字节 / MIN_REMAINING_BOMBS=1)
- 2 项 grep 计数 +1 系清单写法漏算注释行出现的关键字, 内容正确
- 1 项 `git diff --check` 398 trailing-whitespace warnings = CRLF 在 `core.autocrlf=false` 下的伪报警, 跟历史 commit (如 `a943859`) 行为一致, **接受**

### 验证

- [x] 文件结构 / 行尾 / 行数 / 内容关键 grep (本地)
- [x] `keil build all` → 0 error, 0 新增 warning (用户烧板 2026-06-23 18:34)
- [x] binary size 零字节码增量 (axf 372224 bytes, map file 无 decision_*/preid_* 符号, 证实 `#if 0` 全包住)

### 烧板记录

- 2026-06-23 18:34 — Keil build pass, Total ROM 363.50 KB (Code+RO 363.14 KB / RW 1617 KB), 作为后续 Phase 2-7 baseline

---

## Phase 2 — .cpp decision_* 实现

### 完成项

- [x] ctor (L1567-1572) 加 4 行 cache 字段 init (`#if ENABLE_DECISION_GRAPH` 包住)
- [x] dtor (L1604-1613) 加 cache 字段 solver_free (同样 `#if` 包住)
- [x] 主函数体: 照抄 frommao .cpp L5790-L6550 共 761 行 → 我们 cpp 插入到 `phase2_bomb_unlocks_pending` (L5605-5664) 之后, 整段 `#if ENABLE_DECISION_GRAPH ... #endif` 包住
- [x] 23 个 `decision_*` 函数全部就位 (依赖图 leaf-first 物理顺序, 与 frommao 完全一致)
- [x] 字节级一致性: agent 报 byte diff = 0; **主仓侧独立 Python 验证**: 29554 字节完全相等 (frommao block vs our block, 仅 CRLF→LF 行尾转换)
- [x] CR=0 / LF=11708 / 无 BOM (LF only 风格保持)

### 改动

- Agent: `a52226735f47e8299` (再次踩 worktree-baseref-pitfall, HEAD 跑到 `9acfd2c`, 直接在主仓 working tree 操作完成)
- 起 baseline: `f81ed4a`
- 终 commit: `f788932`
- diff stat: `Project/CODE/semantic_solver_port.cpp | 787 ++++` (1 file, 787 insertions, 0 deletions)

### 验证

- [x] 字节级一致性 (本地 Python 双侧独立确认)
- [x] 文件结构 / 行尾 / 行数 / 关键 grep (9 项自检 + 主仓侧重核)
- [x] `keil build all` → 0 error, 0 新增 warning (用户烧板 2026-06-23 18:55)
- [x] binary size 零字节码增量 (axf 372224 bytes, Total ROM 363.50 KB, map 无 23 个 decision_* / 5 个 semantic_preid_* 符号)

### 烧板记录

- 2026-06-23 18:55 — Keil build pass, axf 372224 bytes (与 Phase 1 baseline 完全相等), ENABLE_DECISION_GRAPH=0 完整短路 23 个 decision_* + ctor/dtor 6 行 init 代码

### 经验记录

- 第二次踩 worktree-baseref-pitfall (Phase 1 / Phase 2 都中). worktree 隔离模式在这个 repo 下不可靠, **下次 Phase 3+ 派单建议放弃 worktree, 改用直接在主仓上派 agent + 严格三件套校验**.

---

## Phase 3 — Phase2 重排接入

### 完成项

- [x] `decision_rank_phase2_tasks` 函数体 (66 行) 照抄 frommao L6552-6617, 放在 Phase 2 的 `#endif // ENABLE_DECISION_GRAPH` 之后, 用独立的 `#if ENABLE_PHASE2_GRAPH_RERANK ... #endif` 包住
- [x] `select_phase2_box_task` 入口接入代码 (28 行) 照抄 frommao L5174-L5201, 同样 `#if` 包住
- [x] 字节级双侧确认: 函数体 2371 B + 接入码 1156 B 与 frommao 完全相等
- [x] CR=0 / LF=11814 / 无 BOM

### 设计要点

- `ENABLE_PHASE2_GRAPH_RERANK` 是独立开关, **但内部依赖 `ENABLE_DECISION_GRAPH` 提供的 `decision_build_graph` / `decision_node_for_cell` / `decision_graph_distance`**. 所以"RERANK=1 必须 DECISION_GRAPH=1"是隐含约束 (Phase 5.5 决策时再写编译期 #error 检查)
- 失败兜底: `decision_rank_phase2_tasks` 返回 false 时, `select_phase2_box_task` 自动 fall through 到原 beam-search 逻辑 (frommao 行为相同)
- `phase0_observed_box_idx` 在 Semantic 模式下永远 = -1, score 减 50 分支不触发 → 跟我们 closure 早退完全无冲突 (调查报告 7.9.3 已论证)

### 改动

- Agent: `a1a9452e55d22bcc0` (本次直接在主仓派, 跳过 worktree, **顺利**)
- 起 baseline: `4e147da`
- 终 commit: `be0c4d3`
- diff stat: `Project/CODE/semantic_solver_port.cpp | 106 ++++` (66 函数 + 28 接入 + 12 行 `#if/#endif/banner`)

### 验证

- [x] 字节级一致性 (主仓 + agent 双侧 Python 独立确认)
- [ ] `keil build all` 默认宏关 → 0 error, 0 新增 warning (**待用户烧板**, 应仍 372224 bytes)
- [ ] `keil build all` 开 `(DECISION_GRAPH=1, RERANK=1)` → 0 error 0 新增 warning, ROM 涨幅可见
- [ ] **AB 烧板**: 开 `(DECISION_GRAPH=1, RERANK=1, PREID=0)` 跑 map_2/3/4 → 不退步 + 同样能解 (Phase 3 通过判据)

### 烧板记录

(待补)

### 经验记录

- 放弃 worktree, 直接主仓派单, 流程顺畅, 0 baseline 错位, 0 重新派单. Phase 4+ 继续这模式.

---

## Phase 4 — PreID helper

### 完成项

- [x] 5 个 PreID helper 函数照抄 frommao .cpp L5614-L5788 (175 行) → 我们 cpp 插入到 `phase2_bomb_unlocks_pending` (L5710) 之后, Phase 2 `#if ENABLE_DECISION_GRAPH` 块 (原 L5713) 之前
  - `semantic_preid_augment_match` (L5614-5636, 23 行) — Hungarian augment 递归核心
  - `semantic_preid_evaluate_reachability` (L5638-5710, 73 行) — graph 层探测 (依赖 Phase 2 的 `decision_build_graph` / `decision_node_for_cell` / `decision_collect_reachable`)
  - `semantic_preid_evaluate_physical_reachability` (L5712-5758, 47 行) — 物理层探测 (依赖 `solve_subtask_by_pos`)
  - `semantic_preid_log_report` (L5760-5779, 20 行) — solver_log + 可选 rt_kprintf 双通道
  - `semantic_preid_candidate_rejected` (L5781-5788, 8 行) — 墙拒绝去重 helper
- [x] 整段用独立 `#if ENABLE_PREID_PLANNING ... #endif` 包住 (默认 0)
- [x] 字节级一致性: **主仓侧独立 Python 验证**: 6401 字节 (LF) == frommao 6576 字节 (CRLF) 完全相等, 仅 CRLF→LF 行尾转换
- [x] CR=0 / LF=11997 / 无 BOM (LF only 风格保持)

### 设计要点

- 函数原型在 Phase 1 落盘的 .h `#if ENABLE_DECISION_GRAPH` 块内 (L1183-1193). 函数体外层包 `#if ENABLE_PREID_PLANNING` (= 0) → 既不冲突也不引用未定义符号 (因为 Phase 5+ 会同时开 DECISION_GRAPH 和 PREID_PLANNING).
- `evaluate_reachability` 内部直接 call Phase 2 落盘的 `decision_build_graph` / `decision_collect_reachable` 等 → 隐含约束 "PREID=1 必须 DECISION_GRAPH=1" (Phase 5.5 决策时再写编译期 #error 检查).
- frommao 原文里 `evaluate_physical_reachability` 没有调 graph, 仅靠 `solve_subtask_by_pos` 直接物理探测; 作为 fallback / 验证手段 (Phase 5 主体 `pick_bomb_candidate` 才决定先 graph 探还是物理探).

### 改动

- 本次直接在主仓 working tree Python 字节级写入 (跳过 worktree, 跳过 Edit/Write, 跟 Phase 3 一样平稳)
- 起 baseline: `4693aab`
- 终 commit: `cf91ca9`
- diff stat: `Project/CODE/semantic_solver_port.cpp | 183 ++++` (1 file, 183 insertions, 0 deletions — 175 函数体 + 6 banner + 1 #endif + 1 末尾空行)

### 验证

- [x] 字节级一致性 (主仓 Python 独立确认 diff=0)
- [x] 5 个函数签名全部在 `#if ENABLE_PREID_PLANNING ... #endif` 块内
- [x] `keil build all` 默认宏关 → 0 error, 0 新增 warning (用户烧板 2026-06-23)
- [x] binary size 零字节码增量 (axf 372224 bytes, 与 Phase 1/2/3 baseline 完全相等)

### 烧板记录

- 2026-06-23 — Keil build pass, axf 372224 bytes, ENABLE_PREID_PLANNING=0 完整短路 5 个 helper

### 经验记录

- 继续放弃 worktree, 直接主仓 + Python 字节级写入, 流程顺畅, 0 baseline 错位.

---

## Phase 5 — PreID 主体 (重头戏)

### 完成项

- [x] `semantic_preid_pick_bomb_candidate` (frommao .cpp L6619-7396, 778 行, 3 个内嵌 lambda 全保持内嵌) **字节级 BYTE EQUAL** (37498 字节, LF == 779 行 CRLF, 仅行尾)
- [x] `semantic_preid_run_loop` (frommao .cpp L7398-7587, 190 行) 含**唯一允许的栈→堆 patch**: `applied_deltas[MAX_BOXES]` (13 KB) → 函数入口 `solver_malloc`, 末尾 + 7 个 return 路径全 `solver_free` 配齐 (含 malloc 失败的早退兜底, 共 8 个 free 配 8 个 post-malloc return)
- [x] 整段 frommao L6619-L7587 (969 行) 用第二个 `#if ENABLE_PREID_PLANNING ... #endif` 块包住 (跟 Phase 4 块平级, 物理顺序: phase2_bomb_unlocks_pending → Phase 4 helper → Phase 2 decision_* → Phase 3 RERANK → Phase 5 PreID 主体)
- [x] 12 处陷阱清单 (调查报告 7.3.7) 全部通过: `physical_before_*` / `gain_box_any` / strict > tie-break / swap-and-pop / `= '#'` restore / `wall_scored` fast-path / `wall_bomb_order` 插入排序 / `candidate_rejected` 顺序 / `accepted_bridge` 双重判定 / `build_local_delta_from_removed` 双 memset / `wall_order_count` break 边界 / `decision_score_delta_expansion` scratch (未抽 — 留 5.5 决策)

### 设计要点

- **`applied_deltas` 栈→堆 patch 是 Phase 5 唯一允许的 frommao 偏离**: 13 KB 栈占用在 64 KB 总栈预算下风险太高 (调查报告 7.3.5). malloc 失败时早退 `return true` (PreID 失效不影响后续 phase, 即廉价兜底).
- **`decision_score_delta_expansion` 双 scratch (3.2 KB) 暂缓**: Phase 5.5 量化栈占用后再决定. 当前栈预算 ~42% 安全 (见 7.14 节).
- pick_bomb_candidate 内部所有 14 处 solver_malloc null-check 全照抄, 失败时进入空循环然后正常 free (设计陷阱: 不要"修复").
- `ENABLE_SEMANTIC_PREID_PLANNING` 在 .h 里硬编码 1 (Phase 1 已落), 由外层 `ENABLE_PREID_PLANNING` (默认 0) 控制总开关.

### 改动

- 本次直接在主仓 working tree Python 字节级写入 + Edit 微调
- 起 baseline: `c2b8b76`
- 终 commit: `c542b39`
- diff stat: `Project/CODE/semantic_solver_port.cpp | 991 ++++` (1 file, 991 insertions, 0 deletions — 969 函数体 + 7 banner + 14 patch + 1 footer)

### 12 处陷阱逐条核对 (调查报告 7.3.7)

| # | 陷阱 | 标志 | 状态 |
|---|---|---|---|
| 1 | `physical_before_*` 覆盖 graph `before_*_any` 的 memcpy | `physical_before_box_any` / `physical_before_target_any` 各 6 次出现 | ✅ 保留 |
| 2 | 三套 gain 变量名易混 (`gain_*_any` / `physical_gain_*_any` / `before_*_any`) | 名字全部照抄 (10 / 5 / 12 次) | ✅ 不重名 |
| 3 | best 严格 `>`, tie 时 `bomb_cost < best.bomb_cost` 胜 | `bomb_cost < best.bomb_cost` 1 次 | ✅ 严格 > |
| 4 | bomb swap-and-pop `best_bomb < bomb_count - 1` 才 swap | `best_bomb < bomb_count - 1` 1 次 | ✅ |
| 5 | restore 把 removed tile 全填 `'#'` | `= '#'` 16 次 (含 fast-path + main path) | ✅ |
| 6 | fast-path `wall_scored && !wall_accepted` 全局 continue | `wall_scored[` 3 次 | ✅ |
| 7 | `wall_bomb_order` 插入排序 (容量满时丢末位) | `wall_bomb_order` 25 次, 围绕同一段插入逻辑 | ✅ |
| 8 | `candidate_rejected` 在 `wall_sent_to_verify` 之前 (顺序敏感) | 两标志均出现 (3 / 8 次) | ✅ 顺序照抄 |
| 9 | `accepted_bridge = direct_bridge && expansion_score > 0` 双重判 | `accepted_bridge` 3 次 | ✅ |
| 10 | `build_local_delta_from_removed` 双重 memset 保险 | lambda 名 2 次 (定义 + 1 调) | ✅ 未删 |
| 11 | break 跳出层数 (跳 bomb / wall_bomb_order 不跳 box_slot/target_slot) | `wall_order_count` 4 次 | ✅ 单 bomb 单次返回, 链式靠 caller |
| 12 | `decision_score_delta_expansion` 双 scratch 1.6 KB 各 (栈风险) | 函数被调 2 次 (粗筛分支) | ⏸ 暂留, Phase 5.5 量化决策 |

### 验证

- [x] 字节级 pick_bomb_candidate 100% 等价 frommao (37498 B)
- [x] run_loop diff 仅 14 + 1 行 (栈→堆 patch, 行号 / 内容全核对过)
- [x] 8 个 post-malloc return 全配 `solver_free(applied_deltas)`
- [x] 12 陷阱清单全 PASS
- [x] `keil build all` 默认宏关 → 0 error, 0 新增 warning (用户烧板 2026-06-23)
- [x] binary size 零字节码增量 (axf 372224 bytes, 与 Phase 1/2/3/4 baseline 完全相等)

### 烧板记录

- 2026-06-23 — Keil build pass, axf 372224 bytes, ENABLE_PREID_PLANNING=0 完整短路 969 行 PreID 主体 + Phase 4 helper 175 行 + Phase 2 decision_* 760 行 + Phase 3 RERANK 95 行 → 总计 ~2000 行新增代码默认全部 #if 短路, 0 字节码增量

### 经验记录

- Phase 5 是最大块 (~12 KB 文本, 31% 单文件改动量), 但 frommao 内部已经把所有陷阱写成"看着像 bug 其实是设计"的形式, 字节级照抄 + 12 陷阱清单 audit 是最稳的路径.

---

## Phase 5.5 — 量化 + gate 决策

(待开工)

### 量化清单 (5 件事, 调查报告 7.10.4)

1. [ ] `semantic_quick_hard_map_probe` 实测开销 (期望 <10ms)
2. [ ] 简单图绕过率 (期望 100%, 即 map_2/3/4 都判 false)
3. [ ] 难图判定准确率 (期望 100%)
4. [ ] PreID 主体在难图实测开销 (绝对值, 决定值不值得)
5. [ ] `decision_rank_phase2_tasks` 在简单图实测开销 (期望 <10ms)

### 决策点

- [ ] 廉价探测阈值如何调
- [ ] `SEMANTIC_PREID_MIN_REMAINING_BOMBS` 最终取值 (建议 1)
- [ ] `score_delta_expansion` 双 scratch 改不改 (若难图深度递归栈深超 50KB 才补)

### Profile 接入

- [ ] `SOLVER_PROFILE_SEGMENTS` 加 `PROF_PREID` 段
- [ ] 测量手段用 frame-diff 后处理, 不在热路径插桩 (方法论 M2 + 备忘录 diagnostics-via-frame-postprocess)

---

## Phase 6 — 接入 solve() + 烧板

🟡 代码已落, 待用户分 3 档烧板验证

### 完成项

- [x] `solve()` 主入口 phase0 末尾 ↔ phase1 入口边界插入 14 行 PreID 接入块 (`cpp:10168-10181`)
- [x] 接入块用 `#if ENABLE_PREID_PLANNING ... #endif` 包住, 默认 0 → 整块短路
- [x] PreID 炸完后显式 `s_cached_goal_target = {-1, -1}` (调查报告 7.13.2 唯一允许的自加偏离)
- [x] 对位 frommao L10048-10056 (11 行), 字节级偏离:
  - L10053 `stage_abort("preid");` → 我们 `SDBG_LOG("[PREID] abort\n");` (允许日志 tag 偏离, 因 stage_end/t_stage_start 整套计时框架我们未移植)
  - L10057 `stage_done(...)` → 丢失 (同上, 日志层)
  - 新增 3 行 `CLASSIC_BFS_CACHE` 失效 (调查报告 7.13.2 唯一允许的自加偏离)

### 改动

- 单文件 `Project/CODE/semantic_solver_port.cpp` +14 / -0
- 起 baseline: `f0dfe76`

### 接入点实际代码 (cpp:10168-10181)

```cpp
// === Phase 6: PreID 接入 (frommao L10048-10056 对位; ENABLE_PREID_PLANNING 默认 0 → 零字节码增量) ===
#if ENABLE_PREID_PLANNING
if (game_mode != GAME_MODE_CLASSIC) {
    PRINT_MSG("Pre-ID: planning bomb preprocessing...\n");
    if (!semantic_preid_run_loop()) {
        SDBG_LOG("[PREID] abort\n");
        return;
    }
    // PreID 炸过墙 -> BFS goal cache 失效 (调查报告 7.13.2, 唯一允许的自加偏离)
#ifdef CLASSIC_BFS_CACHE
    s_cached_goal_target = {-1, -1};
#endif
}
#endif
```

### AB 三档验证 (用户烧板)

| 档 | 宏配置 | 测试地图 | 通过判据 | 状态 |
|---|---|---|---|---|
| A 关 | `(DECISION_GRAPH=0, PREID=0, RERANK=0)` 默认 | map_2/3/4 简单图 | 跟当前完全一致, axf 仍 372224 bytes | ⏳ |
| B 难 | `(DECISION_GRAPH=1, PREID=1, RERANK=0)` | "frommao 能解我们解不了"那张难图 | 应能解 | ⏳ |
| C 回归 | `(DECISION_GRAPH=1, PREID=1, RERANK=1)` | map_2/3/4 简单图 | 不退步 (sdbg 耗时不爆涨) | ⏳ |

### 烧板记录

- 2026-06-23 烧板 #1 — B 档 (DECISION_GRAPH=1, PREID=1, RERANK=0) **失败**: 难图无法解决.
  - 根因: `SEMANTIC_PREID_MIN_REMAINING_BOMBS=1` (Phase 1 偏离, frommao 原值 0).
  - PreID 在 `bomb_count<=1` 时早退 (`[PREID] stop reason=min_remaining`), "最后一颗弹"被锁死留给 Phase 2 兜底, 但 Phase 2 `select_phase2_box_task` 在 graph imperfect 时不主动找墙炸 → 弹永远剩 1 颗烂在手里 → 难图死锁.
  - 修复: `.h:72` 改回 0 (commit pending). 默认宏仍 0, 零字节码增量不破.
  - 待用户重烧 B 档复验.

### 经验记录

- `stage_abort` lambda 我们当初没移植 (frommao L9686, 依赖 stage_end + t_stage_start 整套计时), 接入块里 stage_abort 替换成 `SDBG_LOG("[PREID] abort\n")` 是允许的日志 tag 偏离.
- frommao L10057 `stage_done` 同理丢失, 不影响控制流.
- **(2026-06-23 教训)**: Phase 1 移植 `.h` 常量时把 `SEMANTIC_PREID_MIN_REMAINING_BOMBS` 从 0 改成 1, 自加注释 "留弹给 Phase 2 兜底". 这是**未验证的耦合假设**: frommao 原版 0 + Phase 2 兜底是一套耦合设计, 单独改保守一边会导致两边都不接力. 调查报告 7.10.3 / 7.10.4 之前的 `.h 直接照抄` 硬约束就是为了避开这类偏离, 这次回到 0.

---

## Phase 7 — 收尾

(待开工)

- [ ] `V30_ENABLED` 默认改 0 (v30_port 已废弃, 仅 sdbg 调试工具留作可选)
- [ ] 默认开启: `(DECISION_GRAPH=1, PREID=1, RERANK=1)` (RERANK 视 Phase 3 烧板结果)
- [ ] 更新 memory (`v30-port-investigation-2026-06-22.md`) → 标记移植完成
- [ ] 合并 commit message: `feat(solver): 移植 frommao decision-graph + preid 阶段 [frommao-port-v1]`

---

## 风险记录 / 待解决问题

(空 — 每个阶段遇到的非预期问题在此追加, 不写 commit message 里)

- 2026-06-23 — Phase 1 偏离 `SEMANTIC_PREID_MIN_REMAINING_BOMBS` 已撤回 (commit `bef74f5` 或后续修复). 此处提醒: **未来如果再次出现"frommao .h 直接照抄"硬约束的偏离冲动, 必须先写出"原值如何与上下游耦合 + 改后哪条调用链兜底"的双向论证, 否则禁止改**.

---

## 烧板原始日志归档

(空 — 每次烧板把 sdbg 输出截屏 / 串口 log 路径登记在此)
