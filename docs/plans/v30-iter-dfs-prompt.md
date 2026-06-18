# V30 searchStatePlan 真递归 → 迭代 + 显式栈 改造 — 新 Session 启动 Brief

> **新 session 启动后, 先 Read AGENTS.md + 本文件 + 详细计划 (v30-iter-dfs-plan.md), 再动手.**

---

## 0. 项目背景 (必读, 30 秒摘要)

**第 21 届全国大学生智能汽车竞赛 智能视觉组 (推箱子)** 比赛车项目.
- RT1064 + RT-Thread + ARMCC/Keil MDK
- 比赛说明: `docs/competition-brief.md` (必读)
- AGENTS.md: 项目根目录, **必读** (项目规则, 16 项核对, 用户偏好)
- 调试入口: `sdbg_*` shell + 串口日志 (COM8), 用户自己刷板
- 区赛 2026-07-19 (~5 周), 国赛 8 月

---

## 1. 任务 (一句话)

**`v30_search_state_plan` 真递归改迭代 + 显式栈, 修 5 决赛栈爆.** 用户 2026-06-18 16:34 拍板 "破坏就破坏呗, 不是 1:1 就是最好的, 适合的才是最好的".

**详细计划**: `docs/plans/v30-iter-dfs-plan.md` (本仓内, 新 session 必读).

**当前 HEAD**: `12d2599 docs: CHANGELOG 顶插 v30-sdbg-static-fix 里程碑 (C14, 配 fix commit)`

---

## 2. 用户偏好 (严格遵守, 5 条铁律)

1. **参数只能用户改** — POS_KP / POS_KD / MAX_* / KF_MIN_P / f 系数 / 1→0 翻转系数, **例外**: 用户当场说"帮我改 + 给我值"才动手, 标 `[❗EXCEPTION❗]`
2. **结构性 0/1 总开关 + 容量宏** (V30_MAX_DEAD_STATES / V30_MAX_STACK_DEPTH) **不算参数**, agent 可改
3. **用户 uncommitted 一并 commit**, `git add <file>`, commit message 写明
4. **commit 风格**: 简洁主题 + 详细 body, 顶插 CHANGELOG (Keep a Changelog)
5. **不抠字眼** ("不是文字狱"), 控制流/结构/流程一致即可, 不抠字眼

---

## 3. 16 项核对 (必跑, 全 ✓ 才能 commit)

### 3.1 4 项 ✓ (AGENTS.md §4)

1. **决策块数值**: V30SearchFrame 字段 (delivered_mask / used_bomb_mask / walls / stage / push_cursor / bomb_cursor / wall_cursor) 物理意义对得上 (跟真递归栈帧对齐)
2. **helper 选档正确**: v30_search_solve_step / v30_make_state_key / v30_dead_contains / v30_dead_insert / v30_bomb_ids_by_used_mask / v30_remaining_box_ids / v30_with_dynamic_obstacles / v30_pushable_walls_for_bomb / v30_explosion_removed_walls / v30_apply_explosion / v30_make_push_action_id / v30_make_bomb_action_id / v30_push_action_text / v30_bomb_action_text / v30_push_steps_to_plan — **全部不动**
3. **global 残留**: V30SearchFrame[32] 显式栈 + 共享 static 变量都是 BSS 0 初始化; 入口 `s_v30_search_sp = 0` 清栈; 跨帧共享变量在 stage 内重置 (push_cursor / bomb_cursor / wall_cursor / s_v30_push_candidate_count 等)
4. **流程/结构 5 路对称**: 真递归 → 5 stage 状态机; 5 个原始分支 (base case / dead check / 推箱循环 / 炸墙循环 / dead insert) → 5 stage (0/1/2/3/4) + while 循环; 流程对称

### 3.2 5 项 实质 (本 session 必跑, 漏核 4 次栽)

1. **改的目标**: 修 5 决赛栈爆 + 1:1 移植转实用
2. **目标在哪一步**: `semantic_solver_v30_port.cpp` v30_search_state_plan 主体 (L1396-1587)
3. **怎么验证**: 烧板 8 张图 + v30 vs v23 推数对比
4. **改的代码段跑得到**: V30_SEARCH_ENABLED=1 → v30_solve_with_bombs → v30_search_state_plan (改后是迭代版) → v30_search_solve_step (不动)
5. **充要条件 != 跑得到**: 链接过 + 烧板验证 + 推数对比 (sdbg_v30_test 0..7 + sdbg_solve 对比)

### 3.3 5 项 编译过 (本 session 必跑, 漏核栽过)

1. **新引用字段**: V30SearchFrame 字段调整 (启用 #if 0 块 + 改字段, 加 stage + wall_cursor, 删 bomb_action + bomb_in_progress)
2. **新引用函数**: **不加新函数**, 用现有 helper
3. **新引用类型**: V30SearchFrame 已定义 (启用 #if 0), 不加新类型
4. **没抄伪代码**: 不是抄 ahead.cpp, 是工程化改写
5. **静态字段/函数核对**: V30SearchFrame 字段对齐 + 共享 static 变量 (s_v30_search_stack / s_v30_search_sp / s_v30_unused_bombs / s_v30_push_candidates / s_v30_remaining_boxes / s_v30_movement_grid / s_v30_wall_set / s_v30_walls_to_try / s_v30_next_walls / s_v30_bomb_action / s_v30_frame_key / s_v30_action_id / s_v30_log / s_v30_other_bombs / s_v30_unused_bombs_count / s_v30_push_candidate_count / s_v30_remaining_box_count) 全部对齐

### 3.4 2 新 (本 session 必跑)

1. **静态 .bss 总大小 vs DTCM 431K**: V30_MAX_DEAD_STATES 128→64 省 19.2K + V30SearchFrame[32] 8.96K + 共享 static 5K = 净 -5.24K; 新总 .bss 估 ~421K 余 10K 紧但够
2. **main 栈够递归**: tshell 48K 装 sdbg 局部 0 + v30 迭代 1 层 < 1K + search_solve_step 5-6K + 子调用 1-2K = 6-7K, 富余 40K

---

## 4. 已栽坑 (避坑, 5 次 session 教训)

| 坑 | 教训 | 关联 |
|----|------|------|
| v30 L200 rt_application_init 失败 | ARMCC .ANY 装不下不严查, size 算 .bss 总和 | v30.1-link-fix-retry (56aac1f) |
| sdbg_v30_test 0 "unknown map" | 字符串路径没数字 alias | v30-sdbg-num-alias (fc1b2e8) |
| parse_problem 返 -3 不识别 @ | ahead.cpp 自身也漏, 我们补 1 行 | v30-port-parse-at-fix (056c24d) |
| sdbg_v30_test 0 HardFault tshell 4K | tshell 栈小, 不只是 main 栈 | v30-tshell-stack-fix (e384702) |
| sdbg_v30_test 0 HardFault PC=0 INVSTATE | sdbg 局部 V30FullPlan + log_buf 16-19K 吃栈 | v30-sdbg-static-fix (da56495) |
| maps.h #if 0 死代码改不算 | #if 0 永不编译, 改 #else 才生效 | 永久规则 |
| 4 项 ✓ 漏核 4 次栽 KEY1/3 | 决策块/helper/global/流程 | 永久规则 |
| 5 项 (实质) 漏核 4 次栽 | 改前自问 5 项 | 永久规则 |
| 5 项 (编译过) 漏核栽编译失败 | 伪字段/伪 API/伪函数 | 永久规则 |
| 用户 uncommitted 一并 commit | git reset/clean 弄丢 | 永久规则 |

---

## 5. 改造步骤 (4 步, 必按顺序)

### 5.1 改前 (必跑)

1. `git status` 看工作区状态 (用户可能有 uncommitted 改动, **不要 git checkout/reset/clean** 弄丢)
2. `git log --oneline -5` 确认 HEAD 是 12d2599
3. `Read` 详细计划 `docs/plans/v30-iter-dfs-plan.md` (本仓内)
4. `Read` `semantic_solver_v30_port.cpp` L1153-1180 (宏 + V30SearchFrame #if 0 块) + L1396-1587 (真递归主体)
5. `Read` `frommao_Project\route_plan_solver_ahead.cpp` L888-985 (1:1 移植参考)
6. 跑 16 项核对, 全部 ✓ 才能动手

### 5.2 改中 (2 步)

1. **改宏 + 启用 V30SearchFrame + 加 static** (L1153-1180) — 1 个 Edit
   - `V30_MAX_DEAD_STATES 128 → 64` (标 `[❗EXCEPTION❗]` 用户拍板)
   - `V30_MAX_STACK_DEPTH 64 → 32` (标 `[❗EXCEPTION❗]` 用户拍板)
   - `V30SearchFrame #if 0` → `#if 1` + 字段调整
   - 加 `static V30SearchFrame s_v30_search_stack[V30_MAX_STACK_DEPTH]`
   - 加 `static int s_v30_search_sp = 0`
   - 加 跨帧共享 static (s_v30_unused_bombs / s_v30_push_candidates / s_v30_remaining_boxes / s_v30_movement_grid / s_v30_wall_set / s_v30_walls_to_try / s_v30_next_walls / s_v30_bomb_action / s_v30_frame_key / s_v30_action_id / s_v30_log / s_v30_other_bombs + 3 个 count 变量)
2. **改 v30_search_state_plan 主体** (L1396-1587 ~95 行) — 1 个 Edit 大块
   - 改 while 显式栈 (见详细计划 §5 完整代码骨架)
   - 5 stage 状态机 (0=init, 1=push, 2=bomb_init, 3=bombing, 4=dead)
   - 保留所有 helper 调用 (v30_search_solve_step / v30_make_state_key / v30_dead_contains / v30_dead_insert / ...)
   - 推帧 / 弹帧 / base case / dead check / 推箱循环 / 炸墙循环 全在 while 循环内

### 5.3 改后 (必跑)

1. 跑 5 项 (实质) 改后自评
2. 跑 5 项 (编译过) 静态字段/函数自检 (grep 字段 / 函数 / 类型)
3. `git add Project/CODE/semantic_solver_v30_port.cpp`
4. `git commit -F temp` (commit message 写明 `[❗EXCEPTION❗]` 改 2 个宏 + 1:1 移植偏离)
5. **CHANGELOG 顶插 v30-iter-dfs-fix 里程碑** (新 session 写)
6. `git add CHANGELOG.md`
7. `git commit -F temp` (docs commit)
8. `git log --oneline -5` 看新 commit 链
9. `mavis-trash` 临时文件 (不要带 commit)
10. 报告给用户 (2 commit + 烧板验证清单)

### 5.4 烧板验证 (用户自己刷板, 详细清单见 plan §6)

```
# 阶段 0 - L200 验证
# 期望: 不报 L200, 进 msh

# 阶段 1 - 简单图
msh > sdbg_v30_test 0    # map_box 期望 plan ok
msh > sdbg_v30_test 1    # map_2
msh > sdbg_v30_test 2    # map_3

# 阶段 2 - 5 决赛
msh > sdbg_v30_test 5    # map_5
msh > sdbg_v30_test 7    # map_7
msh > sdbg_v30_test 8    # map_8

# 阶段 3 - v30 vs v23 推数对比
msh > sdbg_v30_test 2    # 记 v30 推数
msh > sdbg_load 2
msh > sdbg_solve        # 记 v23 推数
# 期望: v30 推数 ≤ v23 推数
```

---

## 6. 失败回退 (1 个 fix commit 可 git revert)

如果烧板 HardFault / 推数不对 / 求不出解:
1. `git revert <新 fix commit hash>` 回滚 (1 个 reverse commit)
2. 1 docs commit (CHANGELOG 顶插 v30-iter-dfs-fix-rollback 里程碑)
3. 改回 v30.1 真递归版 (db8b7bd 之前)
4. 5 决赛真爆备选: 升 tshell 栈 48K→96K + V30_MAX_DEAD_STATES 128→64 (v30-sdbg-static-fix-2 思路)

---

## 7. 跟 1:1 移植的边界 (明确允许 / 不允许)

**允许改**:
- `v30_search_state_plan` 主体 (L1396-1587) — 真递归改迭代
- `V30SearchFrame` 字段调整 (启用 #if 0 + 加 stage + wall_cursor)
- `V30_MAX_DEAD_STATES 128 → 64` (用户拍板 `[❗EXCEPTION❗]`)
- `V30_MAX_STACK_DEPTH 64 → 32` (用户拍板 `[❗EXCEPTION❗]`)
- 加 BSS static 变量 (s_v30_search_stack + 跨帧共享)
- commit message 写明 "ahead.cpp 升级时 (v30.3) 需要适配本迭代版"

**不允许改**:
- `v30_search_solve_step` (L1326-1392) — 不动
- `v30_build_graph` / `v30_shortest_path` / `v30_with_dynamic_obstacles` / `v30_pushable_walls_for_bomb` / `v30_explosion_removed_walls` / `v30_apply_explosion` — 不动
- 15 个 helper 函数 (v30_make_state_key / v30_dead_contains / v30_dead_insert / v30_bomb_ids_by_used_mask / v30_remaining_box_ids / v30_make_push_action_id / v30_make_bomb_action_id / v30_push_action_text / v30_bomb_action_text / v30_push_steps_to_plan / ...) — 不动
- `v30_solve_with_bombs` (L1594-1636) — 不动 (调 v30_search_state_plan, 签名不变)
- `v30_solve_multi_box` (L1060+ cache[32][10]) — 不动
- 5 档开关宏 (V30_ENABLED / V30_GBASE / V30_BOMB_TABLE / V30_BRIDGE_BOMB / V30_SEARCH) — 不动

---

## 8. 工作约定 (跟用户合作)

- **不生成/不跑车上脚本** (边界明确, agent 不仿真)
- **链接器链接过后才刷板验证** (用户自己刷板)
- **调试入口**: sdbg_* shell + 串口日志 (COM8)
- **commit 前先跟用户对齐范围** (这次用户已拍板, 不用再问)
- **新 session 不要直接动值** (V30_MAX_DEAD_STATES / V30_MAX_STACK_DEPTH 是结构性常量, 标 `[❗EXCEPTION❗]` 用户已授权, 但 commit message 必须显式标)

---

## 9. 关联资源 (新 session 参考)

- `AGENTS.md` (项目根, 16 项核对规则) — **必读**
- `docs/competition-brief.md` (比赛说明) — **必读**
- `docs/plans/v30-iter-dfs-plan.md` (本仓, **详细改造计划 + 完整代码骨架**) — **必读**
- `docs/plans/COM8_2026_06_18.11.34.25.600.txt` (最近串口日志) — 参考
- `CHANGELOG.md` (顶插 v30-iter-dfs-fix 里程碑, Keep a Changelog 格式) — 必写
- `Project/CODE/semantic_solver_v30_port.cpp` (主改文件) — 必改
- `D:\Desktop\RTT1064V8\frommao_Project\route_plan_solver_ahead.cpp` L888-985 (1:1 移植参考) — 参考
- `D:\Desktop\RTT1064V8\frommao_Project\rount_plan_\最终方案.txt` (Phase 0/1/2a/2b 桥接炸弹 step 1-6) — 参考
- `D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\docs\rt1064-high-speed-memory.md` (RT1064 RAM 实战手册) — 参考

---

## 10. 用户拍板事项 (新 session 改前必确认)

1. ✅ 改的范围: 只改 v30_search_state_plan (其他 v30 求解器不动)
2. ✅ .bss 平衡: V30_MAX_DEAD_STATES 128→64 + V30_MAX_STACK_DEPTH 64→32 (2 处, 标 `[❗EXCEPTION❗]`)
3. ✅ commit 风格: 1 fix commit (改算法) + 1 docs commit (CHANGELOG)
4. ✅ 测试: 烧板 8 张图 + v30 vs v23 推数对比
5. ✅ 用户拍板 "破坏 1:1 移植" (2026-06-18 16:34)

**新 session 不用再问, 直接干. commit message 显式标 `[❗EXCEPTION❗]` 即可.**
