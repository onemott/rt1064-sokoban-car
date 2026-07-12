# code_fiiiiinal3 求解算法完整移植 Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 将固定 SHA-256 的 `code_fiiiiinal3` 求解、搜索、排序、模拟、死锁、炸弹解锁与兜底算法完整迁入主仓安全外壳，并完成 1x1/3x3 双爆炸半径的真实构建、烧录和 47 图 SDBG 板测。

**Architecture:** 以当前 `semantic_solver_port.cpp/.h` 为宿主，先用 `code_fiiiiinal -> code_fiiiiinal3 -> 当前主仓` 三方差异隔离算法增量，再按函数适配。爆炸影响统一为 `collect_blast_tiles -> apply_blast_to_grid -> 状态/缓存更新`，执行仍唯一进入 step-by-step；ABS、collision-margin/pending、位姿同步、Phase 3 dock 与失败收口不变。

**Tech Stack:** RT1064、RT-Thread、C++、Keil MDK ARMCLANG V6.24、FinSH、pyserial、COM8、SDBG。

---

### Task 1: 固定输入与函数级审计

**Files:**
- Create: `docs/实验日志/20260712/code_fiiiiinal3 求解算法完整移植与 1x1-3x3 双爆炸半径验证/函数级迁移矩阵.md`

1. 核对主仓 HEAD/clean、来源四文件 SHA-256 和 47 图原始报告。
2. 对比 `code_fiiiiinal -> code_fiiiiinal3`，将增量按函数和调用点分类。
3. 反向核对当前安全实现、运行时差异和禁止移植项。
4. 要求矩阵无 `pending` 后才能提交最终实现。

### Task 2: 统一爆炸语义

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`

1. 删除/替换绕过统一入口的爆炸模拟。
2. 真实执行、dry-run、链式候选、收益、PreID、观察、residual、Classic delta/gain/assignment/replay 全部走统一 tile 收集和 grid 应用。
3. 每次状态改变后统一处理炸弹消耗、cache invalidation 和 replay；模拟后完整恢复墙、TNT、player、box 状态和缓存。
4. 静态扫描确认无硬编码 3x3 `dr/dc` 或固定 9 格模拟。

### Task 3: 移植 code_fiiiiinal3 算法增量

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/maps.h`

1. 移植 inactive-box retry 与缓存隔离。
2. 移植车体网格距离/转向评分及单活动箱双路线比较。
3. 接入 Phase 2、Semantic interleave、Classic cost/buffer/bomb/gain/assignment 的全部新增调用点。
4. 移植 Semantic safe-prefix 与 Classic self-buffer/safe-prefix 兜底。
5. 将来源 47 图注册表迁入当前 `SDBG_ENABLED`/日志门控，保留 map 35 新内容；map 32/41 只标记 `MAP_INVALID`。
6. 执行四项核对：决策数值、helper 选档、global 残留、流程结构对称。

### Task 4: 双半径板测

**Files:**
- Create: `scripts/sdbg_capture.py`
- Create: `docs/实验日志/20260712/code_fiiiiinal3 求解算法完整移植与 1x1-3x3 双爆炸半径验证/1x1/*`
- Create: `docs/实验日志/20260712/code_fiiiiinal3 求解算法完整移植与 1x1-3x3 双爆炸半径验证/3x3/*`

对 `BOMB_BLAST_RADIUS=0` 和 `1` 分别执行：

1. 临时设置 `RTT_LOG_ENABLED=0`，保持 `SDBG_ENABLED=1`、`SDBG_PERF_ALWAYS=1`、`BUZZER_MORSE_ENABLE=0`。
2. Keil `-r` 全量构建并检查 `0 Error(s), 0 Warning(s)`、大小、map、AXF SHA-256。
3. Keil `-f` 烧录并检查 `Programming Done`、`Application running`。
4. COM8 验证 `msh>`、`list_memheap`、`list_thread`、`sdbg_list`，确认 tshell priority 21/stack 48KB。
5. 捕获 47 图；单图超时保存日志后继续。
6. 解析 CSV/JSON，45 张有效图必须全部通过；map 32/41 分类为 `MAP_INVALID`。

### Task 5: 最终配置、报告与安全集成

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/My_all_headfile.h`
- Modify: `CHANGELOG.md`
- Create: `docs/实验日志/20260712/code_fiiiiinal3 求解算法完整移植与 1x1-3x3 双爆炸半径验证/综合报告.md`

1. 恢复 `BOMB_BLAST_RADIUS=1`、`RTT_LOG_ENABLED=1`。
2. 最终全量构建、烧录并重复 FinSH/SDBG 证据。
3. 写有效地图清单、双半径正确性/moves/稳定性对照和严格可比性说明。
4. 更新 CHANGELOG，排除临时宏切换、Keil 产物与 TEMP 日志。
5. `git diff --check`、提交、确认 worktree clean。
6. 主仓无漂移时 `git merge --ff-only codex/code-fiiiiinal3-full-port`，确认 main clean；不 push。
