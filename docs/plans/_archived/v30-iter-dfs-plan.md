# V30 searchStatePlan 真递归 → 迭代 + 显式栈 详细改造计划

> **目的**: 修 5 决赛栈爆 (v30_search_state_plan 真递归 7 层 84-98KB > tshell 48K), 1:1 移植 ahead.cpp 偏离, 改实用工程方案.
> **作者**: 2026-06-18 v30 求解器栈优化 session
> **目标 commit**: C15 (1 fix commit + 1 docs commit)
> **关键决策** (用户 2026-06-18 16:34 拍板): "破坏就破坏呗, 不是 1:1 就是最好的, 适合的才是最好的"

---

## 0. 上下文 (新 session 必读)

### 0.1 项目

- 推箱子智能视觉小车, 智能视觉组 (西科视觉九队)
- RT1064 + RT-Thread + ARMCC/Keil
- 区赛 2026-07-19 (~5 周), 国赛 8 月
- AGENTS.md 必读 (项目规则, 4 项 ✓ + 5 项实质 + 5 项编译过 + 2 新 = 16 项核对)
- 比赛说明: `docs/competition-brief.md`
- v30 算法移植背景: 1:1 ahead.cpp 移植 (D:\Desktop\RTT1064V8\frommao_Project\route_plan_solver_ahead.cpp)

### 0.2 当前 HEAD

```
12d2599 docs: CHANGELOG 顶插 v30-sdbg-static-fix 里程碑 (C14, 配 fix commit)
da56495 fix(solver): v30-sdbg-static-fix 修 sdbg_v30_test tshell 栈爆 (V30FullPlan + log_buf 改 static) (1 文件 1 处)
d94662c docs: CHANGELOG 顶插 v30-tshell-stack-fix 里程碑 (C13, 配 fix commit)
e384702 fix(solver): v30-tshell-stack-fix 修 sdbg_v30_* HardFault (tshell 栈 4K->48K + push_candidates static)
5968040 docs: CHANGELOG 顶插 v30-port-parse-at-fix 里程碑 (C12, 配 fix commit)
056c24d fix(solver): v30-port-parse-at-fix 修 v30_parse_problem 不识别 @ 玩家位置返 -3 失败 (1 行)
63fbe90 docs: CHANGELOG 顶插 v30-sdbg-num-alias 里程碑 (C11, 配 feat commit)
fc1b2e8 feat(solver): v30-sdbg-num-alias 加 sdbg_v30_* 数字 alias (sdbg_v30_test 0 走 map_box)
196e7b4 docs: CHANGELOG 顶插 v30-link-fix-retry 里程碑 (C10, 配 fix commit)
56aac1f fix(solver): v30.1-link-fix-retry 修 RT-Thread main 线程创建 L200 断言失败 (3 文件 3 处)
```

### 0.3 当前 v30 状态

- v30 模块 5 档细分默认全 1: V30_ENABLED / V30_GBASE / V30_BOMB_TABLE / V30_BRIDGE_BOMB / V30_SEARCH
- v30 算法**未接入** solve() Phase 2 (仅 SDBG_LOG scaffold, 见 semantic_solver_port.cpp L8226-L8250)
- 走 v30 算法唯一入口: sdbg_v30_test (solver_debug.cpp L825)
- v30 vs v23 求解器对比: v30 真递归 DFS (慢但全局最优), v23 classic+chain-bomb (快但局部最优)
- 5 决赛 (5 推 + 2 炸 = 7 步) 真递归 7 层 84-98KB > tshell 48K 紧 36-50K, 真爆

### 0.4 已栽坑 (新 session 避坑)

| 坑 | 教训 | 文件 / 行 |
|----|------|----------|
| v30 MAX_DEAD_STATES=1024 装不下 DTCM | 改前 size 算 .bss | semantic_solver_v30_port.cpp L1153 |
| v30 L200 报 rt_application_init 失败 | ARMCC .ANY 装不下不严查 | rtconfig.h + scf |
| sdbg_v30_test 0 报 "unknown map" | 字符串路径没数字 alias | solver_debug.cpp L801 (已修) |
| parse_problem 返 -3 不识别 @ | ahead.cpp 自身也漏 | semantic_solver_v30_port.cpp L463 (已修) |
| sdbg_v30_test 0 HardFault IACCVIOL tshell | tshell 栈 4K 不够 | rtconfig.h L74 (已修 48K) |
| sdbg_v30_test 0 HardFault PC=0 INVSTATE main | sdbg 局部 16-19K + v30 递归每层 12-14K | solver_debug.cpp L842-843 (已修 static) |
| maps.h #if 0 死代码段改不算 | #if 0 永不编译 | maps.h L2-L116 |
| 用户 uncommitted 改动要一并 commit | git reset/clean 弄丢 | 全工作区 |
| 4 项 ✓ 漏核 4 次栽 KEY1/3 | 决策块/helper/global/流程 | AGENTS.md §4 |
| 5 项 (实质) 漏核 4 次 | 改前自问 5 项 | AGENTS.md + user profile |
| 5 项 (编译过) 漏核 = 编译失败 | 伪字段/伪 API/伪函数 | commit 前编译过自检 |
| size 估 vs 链接后实际 .bss | .o size 总和 GC/重叠扣 | AGENTS.md |
| git reset --hard 物理抹掉 | 大改前 backup + git log | AGENTS.md |
| 4 项核对只核形式不核实质 | 充要条件 != 跑得到 | commit 前自问 |

### 0.5 用户偏好 (严格遵守)

- **参数只能用户改**: POS_KP / POS_KD / MAX_* / KF_MIN_P / f 系数 / 1→0 翻转系数. 例外: 用户当场说"帮我改 + 给我值"才动手, 标 `[❗EXCEPTION❗]`
- **结构性 0/1 总开关** (V30_ENABLED / V30_MAX_DEAD_STATES / V30_MAX_STACK_DEPTH) **不算参数**, agent 可改
- **用户 uncommitted 一并 commit**, 用 `git add <file>`, commit message 写明
- **commit 风格**: 简洁主题 + 详细 body, 顶插 CHANGELOG (Keep a Changelog)
- **区赛 7-19, 避免一次性大改**, 保留可回滚 commit
- **不抠字眼** ("不是文字狱"), 控制流/结构/流程一致即可
- **沟通中文为主, 中英混用**, 简洁直接

---

## 1. 改造目标

### 1.1 现状 (commit 12d2599)

| 项 | 数值 |
|----|------|
| v30_search_state_plan 栈使用 (1 层) | ~12-14KB |
| 5 决赛 7 步 7 层栈使用 | 84-98KB |
| tshell 栈 (FINSH_THREAD_STACK_SIZE=49152) | 48KB |
| 5 决赛跑通率 | **几乎 0%** (紧 36-50K 必爆) |
| 烧板 HardFault 现场 (map_box 4 层 50-56K vs 48K 紧 2-8K) | PC=0 LR=0 R0-R12=0 INVSTATE |
| 跟 ahead.cpp 1:1 移植 | ✓ 严格 1:1 (C++ 真递归) |

### 1.2 目标 (改后)

| 项 | 数值 |
|----|------|
| v30_search_state_plan 栈使用 (1 层) | **< 1KB** (迭代 + 显式栈) |
| 5 决赛 7 步栈使用 | **~6-7KB** (searchStatePlan 迭代 1 层 + search_solve_step 5-6K) |
| tshell 栈 48K 装得下? | ✓ **富余 40K** |
| 5 决赛跑通率 | **稳** |
| 跟 ahead.cpp 1:1 移植 | ✗ 偏离 (C++ 真递归 → C 迭代) |

### 1.3 收益 / 风险

**收益**:
- 5 决赛稳跑通, 比赛可用
- tshell 栈富余 40K, 未来加新功能不爆
- C 移植比 C++ 移植易维护 (无 C++ class 依赖)

**风险**:
- 1:1 移植偏离, ahead.cpp 升级时需适配 v30.3
- 改写 95 行 searchStatePlan 主体, 大改
- 错误引入 bug 概率中, 需要 8 张图回归测试

---

## 2. 改造设计

### 2.1 V30SearchFrame 字段 (启用 C5 留的 #if 0 + 调整)

**当前 L1164-1173** (`#if 0` 死代码):
```c
typedef struct {
    int delivered_mask;
    int used_bomb_mask;
    char walls[V30_MAX_ROWS][V30_MAX_COLS];
    int push_cursor;
    int bomb_cursor;
    V30BombAction bomb_action;
    bool bomb_in_progress;
} V30SearchFrame;
```

**改后** (启用 + 加 `stage` 状态机 + 加 `wall_cursor`):
```c
// 显式栈帧 (v30-iter-dfs: 启用 C5 留的 #if 0, 加 stage 状态机 + wall_cursor)
typedef struct {
    // === 状态 (替代真递归栈帧) ===
    int delivered_mask;            // 当前已送达 box mask
    int used_bomb_mask;            // 当前已用 bomb mask
    char walls[V30_MAX_ROWS][V30_MAX_COLS];  // 16*16 当前墙图
    
    // === 状态机 (迭代控制) ===
    int stage;                     // 0=init, 1=推箱循环, 2=推箱失败, 3=炸墙循环, 4=全失败待弹
    int push_cursor;               // 推箱分支: push_candidates 数组 cursor
    int bomb_cursor;               // 炸墙分支: unused_bombs 数组 cursor
    int wall_cursor;               // 炸墙分支: walls_to_try 数组 cursor
} V30SearchFrame;
```

**V30SearchFrame 大小**: 4+4+256+4+4+4+4 = **280B/帧**

### 2.2 共享 static 变量 (从 frame 移出, 跨帧共享)

**真递归每层**:
- `push_candidates[V30_MAX_BOXES]` (2.7K) — 共享, 已有 `static` (e384702 改的)
- `unused_bombs[V30_MAX_BOMBS]` (40B)
- `remaining_boxes[V30_MAX_BOXES]` (40B)
- `movement_grid[V30_MAX_ROWS][V30_MAX_COLS]` (256B)
- `wall_set[V30_MAX_WALLS]` (100*4=400B)
- `walls_to_try[V30_MAX_WALLS]` (100*4=400B)
- `next_walls[V30_MAX_ROWS][V30_MAX_COLS]` (256B) — 炸墙分支"如果炸这个墙, 新墙图"
- `bomb_action` (sizeof(V30BombAction) ~256B)
- `key[V30_MAX_HASH_LEN]` (300B)
- `action_id[64]` (64B)
- `log[128]` (128B)

**总共享 static** (BSS): ~5K (估)

**这些都改 static**, 跨帧共享. sdbg 串行无多线程竞争. 注意: 同一帧内访问, 跨帧靠 frame 状态机保证不冲突.

### 2.3 显式栈 (BSS 静态数组)

```c
// 显式栈 (sdbg 串行共享, 跨调用残留 = 当前 sp 位置)
static V30SearchFrame s_v30_search_stack[V30_MAX_STACK_DEPTH];
static int s_v30_search_sp = 0;   // 栈指针, 0=空
```

**大小**: `V30_MAX_STACK_DEPTH=32` × 280B = **8.96K** (调小到 32 帧, 5 决赛 7 步 32 帧够)

### 2.4 状态机 (5 stage)

| stage | 含义 | 动作 |
|-------|------|------|
| 0 | INIT: 刚推入新帧, 还没尝试任何分支 | base case check → dead check → 进 stage 1 |
| 1 | PUSH: 推箱分支循环中 | 当前 push_candidates[push_cursor] 试推 → 成功推帧 / 失败 push_cursor++ |
| 2 | BOMB: 推箱全失败, 进炸墙分支 | wall_set 计算 → walls_to_try 计算 → 进 stage 3 |
| 3 | BOMBING: 炸墙分支循环中 | 当前 bomb + wall 试炸 → 成功推帧 / 失败 cursor 推进 |
| 4 | DEAD: 全失败, dead insert, 待弹帧 | v30_dead_insert → 弹栈 → 继续循环 |

**状态转移图**:
```
[init] → 0 (推入新帧)
   ↓ base case? → 写 result 返 true
   ↓ dead check? → 弹栈
   ↓ → 1 (推箱循环)
[1] → push cursor 试推
   ↓ 成功 → 推入新帧 (delivered | step.box), 重置新帧 stage=0
   ↓ 失败 → push_cursor++ → 继续 1 / 走完 → 2
[2] → wall_set 计算 → walls_to_try 计算 → 3
[3] → bomb+wall cursor 试炸
   ↓ 成功 → 推入新帧 (next_walls, used | bomb_id), 重置新帧 stage=0
   ↓ 失败 → cursor 推进 → 继续 3 / 走完 → 4
[4] → dead insert → 弹栈 → 继续 while (s_sp > 0)
```

### 2.5 帧推入 (push) / 弹出 (pop)

**push** (替代递归调用前):
```c
// 推入新帧: 复制 walls (新帧独立 walls) + 设初始 state
s_v30_search_stack[s_v30_search_sp].delivered_mask = 新 delivered_mask;
s_v30_search_stack[s_v30_search_sp].used_bomb_mask = 新 used_bomb_mask;
memcpy(s_v30_search_stack[s_v30_search_sp].walls, 当前 walls, sizeof(...));
s_v30_search_stack[s_v30_search_sp].stage = 0;
s_v30_search_stack[s_v30_search_sp].push_cursor = 0;
s_v30_search_stack[s_v30_search_sp].bomb_cursor = 0;
s_v30_search_stack[s_v30_search_sp].wall_cursor = 0;
s_v30_search_sp++;
if (s_v30_search_sp >= V30_MAX_STACK_DEPTH) {
    return false;  // 溢出保护
}
```

**pop** (替代递归调用返回):
```c
s_v30_search_sp--;
// 当前帧 (s_v30_search_stack[s_v30_search_sp - 1]) 还在, walls/delivered 不动
// 推进 cursor 继续循环
```

### 2.6 5 个分支对应 (从真递归到迭代的精确翻译)

| 真递归 (ahead.cpp L888-985 / v30_port.cpp L1396-1587) | 迭代 (新) |
|--------------------------------------------------|------------|
| base case (L1406-1415) | stage 0 检测 → 写 result → 返 true (不入栈) |
| dead check (L1417-1421) | stage 0 检测 → 弹栈 |
| 推箱循环入口 (L1428-1432) | stage 0 → 算 push_candidates + sort → stage 1 |
| 推箱递归调 (L1476-1477) | stage 1 cursor 试推成功 → push 新帧 (stage 0) |
| 推箱 pop_back (L1480-1483) | 推栈失败 → pop → stage 1 cursor++ |
| 推箱循环结束 (L1484) | stage 1 走完 → stage 2 |
| 炸墙 wall_set/walls_to_try 计算 (L1499-1532) | stage 2 计算 → stage 3 |
| 炸墙递归调 (L1573-1574) | stage 3 cursor 试炸成功 → push 新帧 (stage 0) |
| 炸墙 pop_back (L1577-1580) | 推栈失败 → pop → stage 3 cursor 推进 |
| 炸墙循环结束 (L1581-1582) | stage 3 走完 → stage 4 |
| dead insert (L1584-1586) | stage 4 → v30_dead_insert → 弹栈 |
| 函数返回 (L1587) | while 循环继续 (s_sp > 0) |

---

## 3. 改造范围 (精确)

### 3.1 改的文件 (1 个)

`Project/CODE/semantic_solver_v30_port.cpp`

### 3.2 改的位置

| 行 | 改法 | 行数 |
|----|------|------|
| L1153-1155 | `V30_MAX_DEAD_STATES 128 → 64` + `V30_MAX_STACK_DEPTH 64 → 32` (2 个宏调小) | 2 行 |
| L1163-1174 | `V30SearchFrame #if 0` → `#if 1` + 字段调整 (删 bomb_action + bomb_in_progress, 加 stage + wall_cursor) | +12 行 |
| L1175-1180 (现) | 加显式栈 BSS 静态: `static V30SearchFrame s_v30_search_stack[V30_MAX_STACK_DEPTH]` + `static int s_v30_search_sp` | +3 行 |
| L1396-1587 | `v30_search_state_plan` 主体改 while 显式栈 (~95 行重写) | -95 + 130 行 |

### 3.3 静态变量 (新加)

```c
// 显式栈 (sdbg 串行共享, 跨调用残留 = 当前 sp 位置)
static V30SearchFrame s_v30_search_stack[V30_MAX_STACK_DEPTH];  // 32 * 280B = 8.96K
static int s_v30_search_sp = 0;

// 跨帧共享 (从原真递归局部提出来, BSS static, sdbg 串行)
// push_candidates 已有 static (e384702 改的), 不重复
// 下面这些原本是真递归的局部, 改 static 共享
static int s_v30_unused_bombs[V30_MAX_BOMBS];
static int s_v30_remaining_boxes[V30_MAX_BOXES];
static char s_v30_movement_grid[V30_MAX_ROWS][V30_MAX_COLS];
static point s_v30_wall_set[V30_MAX_WALLS];
static point s_v30_walls_to_try[V30_MAX_WALLS];
static char s_v30_next_walls[V30_MAX_ROWS][V30_MAX_COLS];
static V30BombAction s_v30_bomb_action;
static char s_v30_frame_key[V30_MAX_HASH_LEN];
```

**总共享 static BSS**: ~5K

### 3.4 改完 .bss 影响

| 项 | 改前 | 改后 | 差 |
|----|------|------|-----|
| V30_MAX_DEAD_STATES=128 × 300B | 38.4K | (V30_MAX_DEAD_STATES=64) **19.2K** | **-19.2K** |
| V30SearchFrame[32] × 280B | 0 | **8.96K** | **+8.96K** |
| 共享 static (跨帧) | 0 | **~5K** | **+5K** |
| push_candidates[10] (已有 static) | 2.7K | 2.7K | 0 |
| 旧的真递归局部 (现在不分配) | (栈) | (BSS 0) | 0 |
| **净影响** | — | — | **-5.24K** |

**新总 .bss** 估: 426.3K - 5.24K = **~421K vs DTCM 431K 余 10K 紧但够**

---

## 4. 改造步骤 (改前 / 改中 / 改后)

### 4.1 改前 (必跑)

- [ ] `git status` 看工作区状态 (用户可能有 uncommitted 改动)
- [ ] `git log --oneline -5` 确认 HEAD 是 12d2599
- [ ] 用 PS size 算 v30_port.o 当前 .bss (改前基线)
- [ ] Read v30_search_state_plan 完整 L1396-1587 确认改前代码
- [ ] Read V30SearchFrame #if 0 块 L1163-1174 确认字段
- [ ] Read ahead.cpp L888-985 1:1 参考 (frommao_Project)
- [ ] 跑 16 项核对 (4 项 ✓ + 5 项实质 + 5 项编译过 + 2 新) 改前自评
- [ ] 16 项核对**全部 ✓** 才能动手

### 4.2 改中 (3 步顺序)

1. **改宏 + 启用 V30SearchFrame + 加 static** (L1153-1180) — 1 个 Edit
2. **改 v30_search_state_plan 主体** (L1396-1587 ~95 行) — 1 个 Edit 大块
3. **5 项 (编译过) 静态自检** (改完 grep 字段 / 函数 / 类型)

### 4.3 改后 (必跑)

- [ ] 跑 5 项 (实质) — 改完自评
- [ ] git add 1 个文件
- [ ] git commit -F temp (commit message 写明 `[❗EXCEPTION❗]` 改 V30_MAX_DEAD_STATES 128→64, V30_MAX_STACK_DEPTH 64→32)
- [ ] CHANGELOG 顶插 v30-iter-dfs-fix 里程碑 (新 session 写)
- [ ] docs commit (CHANGELOG)
- [ ] git log --oneline -5 看新 commit 链
- [ ] mavis-trash 临时文件
- [ ] 报告给用户 (2 commit + 烧板验证清单)

---

## 5. v30_search_state_plan 主体改写 (精确骨架)

```c
// v30-iter-dfs: 真递归改迭代 + 显式栈 (ahead.cpp L888-985 1:1 移植改为实用工程方案)
// 栈使用: 真递归 12-14KB/层 × 7 步 7 层 = 84-98KB vs 迭代 < 1KB/层
// 5 决赛 7 步栈使用: 84-98KB → 6-7KB (searchStatePlan 迭代 + search_solve_step 5-6K)
// tshell 48K 装得下, 富余 40K
//
// 状态机 (5 stage):
//   0 = INIT: 刚 push, 待 base case / dead check
//   1 = PUSH: 推箱循环
//   2 = BOMB_INIT: 推箱失败, 算 wall_set/walls_to_try
//   3 = BOMBING: 炸墙循环
//   4 = DEAD: 全失败, dead insert, 弹栈
//
// 跟 ahead.cpp L888-985 偏离: 真 C++ 递归 → C 迭代显式栈, 1:1 移植转实用
// ahead.cpp 升级时 (v30.3) 需要适配本迭代版

static bool v30_search_state_plan(
    const V30Problem* p,
    char walls[V30_MAX_ROWS][V30_MAX_COLS],  // 初始 walls (推入初始帧后不再用)
    int delivered_mask,                       // 初始 delivered (同上)
    int used_bomb_mask,                       // 初始 used (同上)
    V30FullPlan* current)
{
    int box_count = p->box_count;
    int full_box_mask = (1 << box_count) - 1;

    // ===== 初始化: 推入初始帧 =====
    s_v30_search_sp = 0;  // 清栈 (sdbg 串行, 跨调用残留可能 sp != 0)
    s_v30_search_stack[0].delivered_mask = delivered_mask;
    s_v30_search_stack[0].used_bomb_mask = used_bomb_mask;
    memcpy(s_v30_search_stack[0].walls, walls, sizeof(s_v30_search_stack[0].walls));
    s_v30_search_stack[0].stage = 0;
    s_v30_search_stack[0].push_cursor = 0;
    s_v30_search_stack[0].bomb_cursor = 0;
    s_v30_search_stack[0].wall_cursor = 0;
    s_v30_search_sp = 1;

    // ===== 主循环 =====
    while (s_v30_search_sp > 0) {
        V30SearchFrame* f = &s_v30_search_stack[s_v30_search_sp - 1];

        // ===== stage 0: INIT =====
        if (f->stage == 0) {
            // base case (ahead.cpp L900-910 1:1)
            if (f->delivered_mask == full_box_mask) {
                current->ok = true;
                memcpy(current->final_walls, f->walls, sizeof(current->final_walls));
                current->delivered_mask = f->delivered_mask;
                current->used_bomb_mask = f->used_bomb_mask;
                v30_push_steps_to_plan(current->push_steps, current->push_step_count, &current->push_plan);
                return true;
            }
            // dead check (ahead.cpp L912-913 1:1)
            v30_make_state_key(f->walls, V30_MAX_ROWS, V30_MAX_COLS,
                               f->delivered_mask, f->used_bomb_mask,
                               s_v30_frame_key, sizeof(s_v30_frame_key));
            if (v30_dead_contains(s_v30_frame_key)) {
                s_v30_search_sp--;  // 弹栈, 继续
                continue;
            }
            // 算 unused_bombs (ahead.cpp L915 1:1, 跨帧共享)
            f->bomb_cursor = 0;  // 复用为 unused_bombs cursor
            // unused_bombs 在 stage 2 算, 这里只算 push_candidates
            // (因为推箱分支马上用, 炸墙分支在 stage 2 算)
            s_v30_unused_bombs_count = v30_bomb_ids_by_used_mask(p, f->used_bomb_mask, false,
                                                                 s_v30_unused_bombs, V30_MAX_BOMBS);
            // 算 push_candidates (ahead.cpp L917-924 1:1)
            s_v30_push_candidate_count = 0;
            for (int box_id = 0; box_id < box_count; ++box_id) {
                if (f->delivered_mask & (1 << box_id)) continue;
                V30StepPlan step = v30_search_solve_step(f->walls, p, f->delivered_mask, box_id,
                                                          s_v30_unused_bombs, s_v30_unused_bombs_count);
                if (step.dist != -1) {
                    s_v30_push_candidates[s_v30_push_candidate_count++] = step;
                }
            }
            // sort (ahead.cpp L925 1:1)
            for (int i = 0; i < s_v30_push_candidate_count; ++i) {
                for (int j = i + 1; j < s_v30_push_candidate_count; ++j) {
                    if (s_v30_push_candidates[j].dist < s_v30_push_candidates[i].dist ||
                        (s_v30_push_candidates[j].dist == s_v30_push_candidates[i].dist &&
                         s_v30_push_candidates[j].box < s_v30_push_candidates[i].box)) {
                        V30StepPlan tmp = s_v30_push_candidates[i];
                        s_v30_push_candidates[i] = s_v30_push_candidates[j];
                        s_v30_push_candidates[j] = tmp;
                    }
                }
            }
            f->push_cursor = 0;
            f->stage = 1;
            // fall through 到 stage 1
        }

        // ===== stage 1: PUSH 推箱循环 (ahead.cpp L927-943 1:1) =====
        if (f->stage == 1) {
            if (f->push_cursor < s_v30_push_candidate_count) {
                V30StepPlan step = s_v30_push_candidates[f->push_cursor];
                f->push_cursor++;
                v30_make_push_action_id(step.box, s_v30_action_id, sizeof(s_v30_action_id));
                if (current->push_step_count >= V30_MAX_BOXES) {
                    s_v30_search_sp--;
                    continue;
                }
                current->push_steps[current->push_step_count++] = step;
                v30_push_action_text(&step, s_v30_log, sizeof(s_v30_log));
                if (current->action_log_count < V30_MAX_BOXES + V30_MAX_BOMBS) {
                    strncpy(current->action_log[current->action_log_count], s_v30_log,
                            sizeof(current->action_log[0]) - 1);
                    current->action_log[current->action_log_count][sizeof(current->action_log[0]) - 1] = '\0';
                    current->action_log_count++;
                }
                if (current->action_id_count < V30_MAX_BOXES + V30_MAX_BOMBS) {
                    strncpy(current->action_ids[current->action_id_count], s_v30_action_id,
                            sizeof(current->action_ids[0]) - 1);
                    current->action_ids[current->action_id_count][sizeof(current->action_ids[0]) - 1] = '\0';
                    current->action_id_count++;
                }
                // 推箱不改变 walls (ahead.cpp L935 1:1), 推入新帧
                if (s_v30_search_sp >= V30_MAX_STACK_DEPTH) return false;  // 溢出保护
                s_v30_search_stack[s_v30_search_sp].delivered_mask = f->delivered_mask | (1 << step.box);
                s_v30_search_stack[s_v30_search_sp].used_bomb_mask = f->used_bomb_mask;
                memcpy(s_v30_search_stack[s_v30_search_sp].walls, f->walls, sizeof(f->walls));
                s_v30_search_stack[s_v30_search_sp].stage = 0;
                s_v30_search_stack[s_v30_search_sp].push_cursor = 0;
                s_v30_search_stack[s_v30_search_sp].bomb_cursor = 0;
                s_v30_search_stack[s_v30_search_sp].wall_cursor = 0;
                s_v30_search_sp++;
                continue;  // 进新帧 (栈顶是新帧 stage 0)
            }
            // 推箱走完, pop_back + stage 2
            f->stage = 2;
            // fall through
        }

        // ===== stage 2: BOMB_INIT 算 wall_set / walls_to_try (ahead.cpp L945-953 1:1) =====
        if (f->stage == 2) {
            s_v30_remaining_box_count = v30_remaining_box_ids(box_count, f->delivered_mask,
                                                               s_v30_remaining_boxes, V30_MAX_BOXES);
            f->bomb_cursor = 0;
            f->stage = 3;
            // fall through
        }

        // ===== stage 3: BOMBING 炸墙循环 (ahead.cpp L946-980 1:1) =====
        if (f->stage == 3) {
            // 注意: bomb_cursor 跨帧 = "已用 bomb 索引" 在 unused_bombs 数组里
            //       wall_cursor = walls_to_try 数组里
            // 简化: 维护 (bomb_id, wall_cursor) 状态
            // 这里用更清晰的方式: 重写为 while
            while (f->bomb_cursor < s_v30_unused_bombs_count) {
                int bomb_id = s_v30_unused_bombs[f->bomb_cursor];
                // 算 other_bombs (ahead.cpp L948 1:1)
                int other_bomb_count = 0;
                for (int bj = 0; bj < s_v30_unused_bombs_count; ++bj) {
                    if (bj != f->bomb_cursor) s_v30_other_bombs[other_bomb_count++] = s_v30_unused_bombs[bj];
                }
                v30_with_dynamic_obstacles(p, s_v30_remaining_boxes, s_v30_remaining_box_count,
                                            s_v30_other_bombs, other_bomb_count, s_v30_movement_grid);
                int wall_set_count = v30_pushable_walls_for_bomb(f->walls, V30_MAX_ROWS, V30_MAX_COLS,
                                                                  s_v30_movement_grid, p->bombs[bomb_id],
                                                                  s_v30_wall_set, V30_MAX_WALLS);
                // sort walls_to_try (ahead.cpp L953 1:1)
                int walls_to_try_count = 0;
                for (int i = 0; i < wall_set_count && i < V30_MAX_WALLS; ++i) {
                    s_v30_walls_to_try[walls_to_try_count++] = s_v30_wall_set[i];
                }
                for (int i = 0; i < walls_to_try_count; ++i) {
                    for (int j = i + 1; j < walls_to_try_count; ++j) {
                        point ar[V30_MAX_REMOVED];
                        int ar_count = v30_explosion_removed_walls(f->walls, V30_MAX_ROWS, V30_MAX_COLS,
                                                                    s_v30_walls_to_try[i], ar, V30_MAX_REMOVED);
                        point br[V30_MAX_REMOVED];
                        int br_count = v30_explosion_removed_walls(f->walls, V30_MAX_ROWS, V30_MAX_COLS,
                                                                    s_v30_walls_to_try[j], br, V30_MAX_REMOVED);
                        if (br_count > ar_count ||
                            (br_count == ar_count &&
                             (s_v30_walls_to_try[j].x < s_v30_walls_to_try[i].x ||
                              (s_v30_walls_to_try[j].x == s_v30_walls_to_try[i].x &&
                               s_v30_walls_to_try[j].y < s_v30_walls_to_try[i].y)))) {
                            point tmp = s_v30_walls_to_try[i];
                            s_v30_walls_to_try[i] = s_v30_walls_to_try[j];
                            s_v30_walls_to_try[j] = tmp;
                        }
                    }
                }
                // 内层 wall_cursor
                f->wall_cursor = 0;
                while (f->wall_cursor < walls_to_try_count) {
                    point wall = s_v30_walls_to_try[f->wall_cursor];
                    f->wall_cursor++;
                    point removed[V30_MAX_REMOVED];
                    int removed_count = v30_explosion_removed_walls(f->walls, V30_MAX_ROWS, V30_MAX_COLS,
                                                                    wall, removed, V30_MAX_REMOVED);
                    if (removed_count == 0) continue;
                    memset(&s_v30_bomb_action, 0, sizeof(s_v30_bomb_action));
                    s_v30_bomb_action.bomb_id = bomb_id;
                    s_v30_bomb_action.wall = wall;
                    for (int i = 0; i < removed_count && i < V30_MAX_REMOVED; ++i) {
                        s_v30_bomb_action.removed_walls[i] = removed[i];
                    }
                    s_v30_bomb_action.removed_count = removed_count;
                    v30_apply_explosion(f->walls, V30_MAX_ROWS, V30_MAX_COLS, wall, s_v30_next_walls);
                    v30_make_bomb_action_id(bomb_id, wall, s_v30_action_id, sizeof(s_v30_action_id));
                    if (current->bomb_count >= V30_MAX_BOMBS) {
                        s_v30_search_sp--;
                        // 弹栈, 回到 stage 3 继续 (注意: bomb_cursor 不能 ++ 否则死循环)
                        // 改用 break 跳出内层 + 弹栈后 stage 3 重入
                        // 简化: 直接返 false (5 决赛用不到 10 颗 bomb)
                        return false;
                    }
                    current->bombs[current->bomb_count++] = s_v30_bomb_action;
                    v30_bomb_action_text(&s_v30_bomb_action, p, s_v30_log, sizeof(s_v30_log));
                    if (current->action_log_count < V30_MAX_BOXES + V30_MAX_BOMBS) {
                        strncpy(current->action_log[current->action_log_count], s_v30_log,
                                sizeof(current->action_log[0]) - 1);
                        current->action_log[current->action_log_count][sizeof(current->action_log[0]) - 1] = '\0';
                        current->action_log_count++;
                    }
                    if (current->action_id_count < V30_MAX_BOXES + V30_MAX_BOMBS) {
                        strncpy(current->action_ids[current->action_id_count], s_v30_action_id,
                                sizeof(current->action_ids[0]) - 1);
                        current->action_ids[current->action_id_count][sizeof(current->action_ids[0]) - 1] = '\0';
                        current->action_id_count++;
                    }
                    // 推入新帧 (next_walls + used_bomb_mask | bomb_id)
                    if (s_v30_search_sp >= V30_MAX_STACK_DEPTH) return false;
                    s_v30_search_stack[s_v30_search_sp].delivered_mask = f->delivered_mask;
                    s_v30_search_stack[s_v30_search_sp].used_bomb_mask = f->used_bomb_mask | (1 << bomb_id);
                    memcpy(s_v30_search_stack[s_v30_search_sp].walls, s_v30_next_walls, sizeof(s_v30_next_walls));
                    s_v30_search_stack[s_v30_search_sp].stage = 0;
                    s_v30_search_stack[s_v30_search_sp].push_cursor = 0;
                    s_v30_search_stack[s_v30_search_sp].bomb_cursor = 0;
                    s_v30_search_stack[s_v30_search_sp].wall_cursor = 0;
                    s_v30_search_sp++;
                    // 跳到外层 while (进新帧 stage 0)
                    goto next_frame;
                }
                // 当前 bomb 走完, 下一个 bomb
                f->bomb_cursor++;
            }
            // 炸墙走完, stage 4
            f->stage = 4;
            // fall through
        }

        // ===== stage 4: DEAD =====
        if (f->stage == 4) {
            v30_dead_insert(s_v30_frame_key);
            s_v30_search_sp--;
            continue;
        }

        next_frame:;
    }  // while (s_v30_search_sp > 0)

    return false;  // 主循环退出, 没找到解
}
```

**注意**:
- `s_v30_unused_bombs_count`, `s_v30_push_candidate_count`, `s_v30_remaining_box_count`, `s_v30_action_id[64]`, `s_v30_log[128]`, `s_v30_other_bombs[V30_MAX_BOMBS]` — 这些都是新增 static 全局变量, 跨帧共享
- `s_v30_frame_key` 在 stage 0 计算后 stage 4 用, 跨 stage 共享 (同一帧内)
- `goto next_frame` 是 C 风格跳出多层循环, 不破坏结构 (跟 v30 现有代码风格一致)

---

## 6. 烧板验证清单

### 6.1 阶段 0 — 链接 + L200 验证

烧板, 不开 sdbg, 看启动:
- 期望: 不报 L200 断言, 进 msh 提示符
- ❌ 报 L200 → 还超 DTCM, 抓 size 算
- ✅ 进 msh → 阶段 0 通过

### 6.2 阶段 1 — 简单图算法验证 (必过)

```
msh > sdbg_v30_test 0    # map_box 1 箱 1 推
# 期望: [V30] plan ok: 1 push steps, 0 bombs
msh > sdbg_v30_test 1    # map_2 含 @
# 期望: [V30] plan ok: N push steps, M bombs
msh > sdbg_v30_test 2    # map_3
# 期望: [V30] plan ok: N push steps, M bombs
```

**关键看**:
- ✅ plan ok (找到解)
- ❌ HardFault (PC=0 / IACCVIOL) → 迭代版 bug, 修
- ❌ plan failed (没找到) → v30 算法 bug, 跟 v23 对比

### 6.3 阶段 2 — 决赛 5 箱图 (5 决赛)

```
msh > sdbg_v30_test 5    # map_5 5 决赛
msh > sdbg_v30_test 7    # map_7
msh > sdbg_v30_test 8    # map_8
```

**关键看**:
- ✅ plan ok (不爆, 真迭代版稳)
- ❌ HardFault → 仍爆, 升 V30_MAX_STACK_DEPTH 32→64
- ❌ 求解时间 > 5s → dead_states 剪枝不足, 调 V30_MAX_DEAD_STATES 64→32 (省 .bss 装更多 dead)

### 6.4 阶段 3 — V30 vs V23 推数对比 (算法对不对)

```
msh > sdbg_v30_test 2
# 记 v30 plan 推数
msh > sdbg_load 2
msh > sdbg_solve
# 记 v23 plan 推数
```

**关键看**:
- v30 推数 ≤ v23 推数 (v30 全局最优)
- v30 求解时间 < 5s (比赛接受)
- v30 求解路径合理 (推箱顺序, bomb 用法)

### 6.5 阶段 4 — 失败回退

如果烧板测试失败:
1. `git revert <新 commit hash>` 回滚
2. 抓 HardFault 现场 (PC / LR / CFSR / R0-R12 / thread) 报告
3. 分析是 16 项核对哪项漏

---

## 7. 16 项核对 (改前自评 + 改后自评)

### 7.1 4 项 ✓ (AGENTS.md §4)

[ ] 1. 决策块数值: V30SearchFrame 字段 (delivered_mask / used_bomb_mask / walls / stage / push_cursor / bomb_cursor / wall_cursor) 物理意义对得上 (跟真递归栈帧对齐)
[ ] 2. helper 选档: v30_search_solve_step / v30_make_state_key / v30_dead_contains / v30_dead_insert / v30_bomb_ids_by_used_mask / v30_remaining_box_ids / v30_with_dynamic_obstacles / v30_pushable_walls_for_bomb / v30_explosion_removed_walls / v30_apply_explosion / v30_make_push_action_id / v30_make_bomb_action_id / v30_push_action_text / v30_bomb_action_text / v30_push_steps_to_plan — **全部不动**
[ ] 3. global 残留: V30SearchFrame[32] 显式栈 + 共享 static 变量都是 BSS 0 初始化; 入口 s_v30_search_sp = 0 清栈; 跨帧共享变量在 stage 内重置 (push_cursor / bomb_cursor / wall_cursor / s_v30_push_candidate_count 等)
[ ] 4. 流程/结构 5 路对称: 真递归 → 5 stage 状态机; 5 个原始分支 (base case / dead check / 推箱循环 / 炸墙循环 / dead insert) → 5 stage (0/1/2/3/4) + while 循环; 流程对称

### 7.2 5 项 实质

[ ] 1. 改的目标: 修 5 决赛栈爆 + 1:1 移植转实用
[ ] 2. 目标在哪一步: semantic_solver_v30_port.cpp v30_search_state_plan 主体 (L1396-1587)
[ ] 3. 怎么验证: 烧板 8 张图 + v30 vs v23 推数对比
[ ] 4. 改的代码段跑得到: V30_SEARCH_ENABLED=1 → v30_solve_with_bombs → v30_search_state_plan (改后是迭代版) → v30_search_solve_step (不动)
[ ] 5. 充要条件 != 跑得到: 链接过 + 烧板验证 + 推数对比 (sdbg_v30_test 0..7 + sdbg_solve 对比)

### 7.3 5 项 编译过

[ ] 1. 新引用字段: V30SearchFrame 字段调整 (启用 #if 0 块 + 改字段, 加 stage + wall_cursor, 删 bomb_action + bomb_in_progress)
[ ] 2. 新引用函数: **不加新函数**, 用现有 helper
[ ] 3. 新引用类型: V30SearchFrame 已定义 (启用 #if 0), 不加新类型
[ ] 4. 没抄伪代码: 不是抄 ahead.cpp, 是工程化改写
[ ] 5. 静态字段/函数核对: V30SearchFrame 字段对齐 (delivered_mask / used_bomb_mask / walls / stage / push_cursor / bomb_cursor / wall_cursor) + 共享 static 变量 (s_v30_search_stack / s_v30_search_sp / s_v30_unused_bombs / s_v30_push_candidates / s_v30_remaining_boxes / s_v30_movement_grid / s_v30_wall_set / s_v30_walls_to_try / s_v30_next_walls / s_v30_bomb_action / s_v30_frame_key / s_v30_action_id / s_v30_log / s_v30_other_bombs / s_v30_unused_bombs_count / s_v30_push_candidate_count / s_v30_remaining_box_count) 全部对齐

### 7.4 2 新

[ ] 1. 静态 .bss 总大小 vs DTCM 431K: V30_MAX_DEAD_STATES 128→64 省 19.2K + V30SearchFrame[32] 8.96K + 共享 static 5K = 净 -5.24K; 新总 .bss 估 ~421K 余 10K 紧但够
[ ] 2. main 栈够递归: tshell 48K 装 sdbg 局部 0 + v30 迭代 1 层 < 1K + search_solve_step 5-6K + 子调用 1-2K = 6-7K, 富余 40K

---

## 8. 风险 + 回退

### 8.1 风险

| 风险 | 等级 | 缓解 |
|------|------|------|
| 改错 v30 算法逻辑 (搜不全 / 多搜) | 中 | 烧板 8 张图 + v30 vs v23 推数对比, 数字一致 → 算法对 |
| 5 决赛仍爆 | 低 | 改后 tshell 48K 富余 40K, 几乎不可能 |
| 改完 ahead.cpp 升级要适配 | 中 | 升级 ahead.cpp 时改迭代版同步 |
| V30SearchFrame 字段搞错 (漏 stage / cursor) | 中 | 5 stage 状态机对应 5 真递归分支, 严格 1:1 翻译 |
| 共享 static 变量跨帧串扰 | 中 | 每帧 stage 内重置 (push_cursor / bomb_cursor / wall_cursor / count 变量) |
| 改前 .bss 估错 (实际链接后超过 431K) | 中 | 改前 size 算 v30_port.o 当前 .bss, 改完再算 (如果 size 工具可用) |
| 改后烧板 L200 又报 | 中 | 改 .bss 后总静态 .bss 应该更小 (V30_MAX_DEAD_STATES 减), L200 不应再报 |

### 8.2 回退方案

如果改完烧板 HardFault / 推数不对 / 求不出解:
1. `git revert <新 fix commit hash>` 回滚
2. 1 docs commit (CHANGELOG 顶插 v30-iter-dfs-fix-rollback 里程碑)
3. 改回 v30.1 真递归版 (db8b7bd 之前)
4. 5 决赛真爆备选: 升 tshell 栈 48K→96K + V30_MAX_DEAD_STATES 128→64 (v30-sdbg-static-fix-2 思路)

### 8.3 替代方案 (用户拍板前可考虑)

| 方案 | 改法 | 工作量 | 风险 |
|------|------|--------|------|
| **A 改迭代** (本计划) | v30_search_state_plan 真递归 → while 显式栈 | 1.5 小时 | 中 |
| B 升 tshell 栈 | 48K → 96K + V30_MAX_DEAD_STATES 64 → 32 | 5 分钟 | 低 (但不治本) |
| C V30Graph 改 static | v30_search_solve_step 内部 V30Graph 改 BSS 共享 | 30 分钟 | 中 (省 ~3K/层) |
| D sdbg 在 main 线程跑 | sdbg_v30_test 用 rt_thread_create 走 main 线程 | 1 小时 | 中 |

**A 是根治**, 选 A.

---

## 9. 关联资源

- **AGENTS.md** (项目规则, 4 项 ✓ + 5 项实质 + 5 项编译过 + 2 新 = 16 项核对) — 必读
- **docs/competition-brief.md** (比赛说明) — 必读
- **docs/plans/COM8_2026_06_18.11.34.25.600.txt** (最近串口日志) — 参考
- **D:\Desktop\RTT1064V8\frommao_Project\route_plan_solver_ahead.cpp** L888-985 (1:1 移植参考)
- **D:\Desktop\RTT1064V8\frommao_Project\rount_plan_\最终方案.txt** (Phase 0/1/2a/2b 桥接炸弹 step 1-6)
- **CHANGELOG.md** (顶插新里程碑, Keep a Changelog 格式)
- **Project/CODE/semantic_solver_v30_port.cpp** (主改文件)
- **Project/CODE/solver_debug.cpp** (sdbg_v30_test 入口, 已修 static)

---

## 10. 用户拍板事项

新 session 改前**必须**先跟用户对齐:
1. 改的范围: 只改 v30_search_state_plan (其他 v30 求解器不动)
2. .bss 平衡: V30_MAX_DEAD_STATES 128→64 + V30_MAX_STACK_DEPTH 64→32 (2 处)
3. commit 风格: 1 fix commit (改算法) + 1 docs commit (CHANGELOG)
4. 测试: 烧板 8 张图 + v30 vs v23 推数对比

**新 session 不要直接动值, 先问用户, 用户口头授权才改**.
