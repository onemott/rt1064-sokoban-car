# Pending Recenter 安全全向连续合并 Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 在不改变碰撞距离参数、规划结果和交互动作语义的前提下，让安全的纯 `MOVE` 直接吸收 pending recenter 残差，减少独立回中心造成的停车与重新起步。

**Architecture:** 保留现有 pending 事务和独立 flush 作为权威兜底，只在 `execute_plan_step_by_step()` 已经完成 MOVE/PUSH 合并判定、margin 判定及 path guard 后，对纯 `MOVE` 做一次动作级准入。全向合并复用现有 `axis_lock=0` 的视觉浮点执行器，并通过保守的整数格双通道扫掠 guard 证明整段不会切墙角、活动箱角、TNT 角或越界；任何不确定场景立即退回原 flush 路径。

**Tech Stack:** C++11、RT-Thread、ARMCLANG/Keil MDK、现有 `SemanticSolver` / `move_to_grid_visual_guided_float()` / SDBG 日志链。

---

> **日期:** 2026-07-13
> **状态:** Proposed，未实施
> **基线 HEAD:** `27885df`
> **准确动作枚举:** `MOVE / PUSH / EXPLODE`；本文不使用 `explore` 这一不存在的动作名
> **原则:** 轻量、全面、安全、正确；不得影响任何无关已有功能，不得降低现有性能

## 0. 最终决策

采用“**纯 MOVE 条件合并 + 全向扫掠 guard + 原 flush 无条件兜底**”方案：

1. 当前 `next_dir == pending_recenter_dir` 的同轴同向合并继续保留。
2. 新增纯 `MOVE` 的同轴反向合并；它仍是一条轴向直线，不属于斜向切角。
3. 新增纯 `MOVE` 的正交全向合并，但只有双通道扫掠区全部为空时才允许。
4. `PUSH`、`EXPLODE`、MOVE→PUSH 物理合并段、观察终点、C reposition、任何新 margin 叠加场景均不做本轮全向合并。
5. guard 拒绝不是求解失败：先执行现有真实回中心 flush，再按原计划执行。
6. pending 只允许在运动成功、位姿同步成功、手动暂停流程成功后 commit；失败路径始终保留 pending。

本方案不恢复 Pure Pursuit，不增加新的轨迹系统，也不修改 `motion_model.c`。现有视觉浮点执行器已经能在 `axis_lock=0` 时根据 ABS 同时收敛两轴，执行层只需决定“是否跳过独立 flush”。

## 1. 硬约束与非目标

### 1.1 必须满足

| 约束 | 验收含义 |
|---|---|
| 轻量 | 只修改 `semantic_solver_port.cpp/.h`，不新增线程、动态分配、运动 API 或控制参数 |
| 全面 | 覆盖同向、反向、正交、交互动作、观察、新 margin、失败、Phase 3 与手动暂停 |
| 安全 | 任一全向段必须检查整个扫掠走廊；任何墙/活动箱/TNT/越界都拒绝 |
| 正确 | pending 不提前 clear；物理成功与逻辑 commit 保持一一对应 |
| 无关功能零影响 | Classic/Semantic/Bomb 规划、识别、ABS、手机协议、OpenART、运动/PID 不改 |
| 性能不下降 | 不进入 5ms ISR 或 20ms 位置环；每个候选 MOVE 仅做有限整数格扫描 |

### 1.2 明确不做

- 不修改 `OBSERVE_COLLISION_MARGIN_GRID`、`PUSH_NORMAL_COLLISION_MARGIN_GRID`、`REPOSITION_LEAVE_COLLISION_MARGIN_GRID`、`PUSH_DELIVER_COLLISION_MARGIN_GRID`。
- 不修改 PID、profile、`MAX_*`、LATERAL、KF、视觉阈值或任何 `f` 系数。
- 不改变 `raw_plan`、`optimizePathNodes()`、reshape、Hungarian、lookahead、Bomb 规划结果。
- 不改变现有 MOVE→PUSH `final_move_push_merge` 判定及 PUSH/EXPLODE 轴锁语义。
- 不对观察终点和带新 offset 的 MOVE 做旧 pending 到新 pending 的斜向直连。
- 本方案约束的是执行层**主动构造的 pending 全向合并轨迹**；现有视觉闭环为纠正小位姿误差产生的双轴微调保持原样，避免扩大到运动控制重构。
- Phase 3 在墙体已全部消失后直达 dock 的既有绝对返航保持原样；正常 pending absorb 与 failed-flush 阻断不变。
- 不生成或运行车上脚本、主机仿真；按项目规则使用 Keil 构建和用户实板验证。
- 不清理、不移动 `openartplus_map/`、`openartplus_class/`、`openartmini_number/` 的任何备用资产。

## 2. 当前行为与问题定位

当前 `prepare_pending_collision_margin_recenter_for_plan()` 的规则是：

```text
pending 有效
  且 pending.center == player
  且 next_dir 是单位轴方向
  且 next_dir == pending.recenter_dir
    -> merge_armed = true
否则
    -> flush_pending_collision_margin_recenter()
    -> execute_collision_margin_recenter() 真实移动到整数格心
    -> 清 pending
    -> 再执行下一 action
```

独立 flush 调用 `semantic_execute_visual_guided_float(center, axis_lock=0)`；底层 `move_to_position_internal()` 退出时会把 `joystick_vel.vx/vy/omega` 全部归零。因此“方向不一致”当前确实会产生一次完整停车，再重新起步。

问题不是麦轮不能做全向移动，而是当前事务没有区分以下三种安全等级：

| 关系 | 从真实偏移点到下一整数目标的轨迹 | 当前行为 | 可优化性 |
|---|---|---|---|
| `next_dir == recenter_dir` | 同轴，长度为 `N + margin` | 已合并 | 保留 |
| `next_dir == offset_dir` | 同轴，长度为 `N - margin` | 独立 flush | 可直接合并 |
| `next_dir` 与 residual 正交 | 斜向全向段 | 独立 flush | 仅扫掠区完全安全时合并 |

## 3. 权威不变量

实现前先固定以下不变量，任何代码结构都不得破坏：

1. `player` 始终表示求解器整数格状态；pending 表示相对该整数格心尚未吸收的物理浮点残差。
2. pending 的 signed offset 才是权威残差；`recenter_dir` 只能由 offset 反向派生，不能成为第二份独立真相。
3. `merge_armed` 只表示“允许下一真实运动尝试吸收”，不表示已经吸收。
4. `commit_pending_collision_margin_recenter_merge()` 只能出现在运动允许继续、pose sync 允许继续、手动暂停允许继续之后。
5. guard 失败只改变执行策略，不改变 action、规划路径、箱/TNT 状态或求解器 `player`。
6. flush 失败必须保留原 pending 并锁存 `flush_failed`；不得尝试全向合并或 Phase 3 吸收。
7. 本轮全向合并的终点必须是无新 offset 的纯 MOVE 整数格心。

## 4. 最小状态扩展

### 4.1 成员状态

在 `SemanticSolver` 现有 pending 成员旁新增：

```cpp
float pending_margin_recenter_row_offset_grid;
float pending_margin_recenter_col_offset_grid;
```

保留现有 `pending_margin_recenter_dir` 以降低 diff，但规定：

- `row/col_offset_grid` 是权威数据。
- `pending_margin_recenter_dir` 只在 defer 时由 offset 计算并原子写入。
- `clear_pending_collision_margin_recenter()` 同时清零两个 offset 和 dir。
- 任何代码不得单独改 dir 或 offset。

### 4.2 defer 签名

将：

```cpp
bool defer_collision_margin_recenter(point center_pos,
                                     point recenter_dir,
                                     const char* tag);
```

收敛为：

```cpp
bool defer_collision_margin_recenter(point center_pos,
                                     float row_offset_grid,
                                     float col_offset_grid,
                                     const char* tag);
```

函数内部完成：

```text
offset_dir = margin_offset_dir_from_grid(row_offset, col_offset)
要求 offset 仅一个轴非零
recenter_dir = -offset_dir
登记 center / exact offset / derived dir / tag
```

当前执行器在 `motion_succeeded` 后已经持有 `residual_row_grid/residual_col_grid`，无需新增计算链。

## 5. 动作级决策模型

### 5.1 文件内枚举

枚举放在 `semantic_solver_port.cpp` 文件内，避免扩大头文件接口：

```cpp
enum PendingRecenterTransition {
    PENDING_RECENTER_TRANSITION_FLUSH = 0,
    PENDING_RECENTER_TRANSITION_AXIS_SAME,
    PENDING_RECENTER_TRANSITION_AXIS_REVERSE,
    PENDING_RECENTER_TRANSITION_OMNI_MOVE
};
```

### 5.2 准入条件

只有同时满足以下条件，才进入连续合并分类：

```text
pending.valid
AND !pending.flush_failed
AND pending.center == player
AND action.type == MOVE
AND effective_action.type == MOVE
AND !merged_with_push
AND !target_is_pending_observation_point
AND !next_action_is_PUSH_or_EXPLODE
AND !move_reposition_applied
AND !push_target_margin_applied
AND !final_offset_applied
AND target_pos 与 player 同行或同列
AND Manhattan(player, target_pos) >= 1
AND residual 为单轴非零
AND residual_abs < 1 grid
```

任一条件不满足都返回 `FLUSH`。`residual_abs < 1 grid` 是几何边界，不是调参值；若用户未来把某个 margin 改到 1 格或以上，本机制自动保守退出。

### 5.3 分类

```text
offset_dir   = sign(pending offset)
recenter_dir = -offset_dir
move_dir     = normalize_axis_step(player, target_pos)

move_dir == recenter_dir -> AXIS_SAME
move_dir == offset_dir   -> AXIS_REVERSE
两者正交且 swept guard 通过 -> OMNI_MOVE
其余 -> FLUSH
```

同轴同向、同轴反向仍建议复查规划通道中的动态活动箱/TNT；检查失败同样回退 flush，不中止任务。

## 6. 全向扫掠 Guard

### 6.1 为什么不能只查端点

正交合并把原来的：

```text
偏移点 -> 整数格心 -> 下一 MOVE 目标
```

改成：

```text
偏移点 -----------------> 下一 MOVE 目标
```

只检查起点和终点会漏掉对角墙格、活动箱格和 TNT 格。车体中心线即使没有进入障碍格中心，也可能从两个占用格角点之间穿过。因此本方案不使用单线 raycast，而使用更保守的“双通道占用走廊”。

### 6.2 双通道定义

设：

```text
C = pending.center
M = MOVE 单位方向
O = residual offset 单位方向
N = Manhattan(C, target)
```

当 `M` 与 `O` 正交时，对 `k = 0..N` 检查：

```text
主通道 primary(k) = C + k * M
侧通道 side(k)    = C + O + k * M
```

两条通道覆盖全向斜线所在的整个一格宽带状区域。只有所有格都安全，才允许斜向直达。该规则可能拒绝部分理论上可走的贴边斜线，但不会把不安全路径误判为安全，符合比赛前安全优先原则。

任何未来新增的执行层主动全向合并入口也必须调用同一个 guard，不允许复制一份更宽松的角点判定；现有视觉控制器内部的闭环误差修正不属于新的高层轨迹入口。

### 6.3 Guard 实现骨架

新增 private helper：

```cpp
bool pending_recenter_composite_move_is_safe(point center_pos,
                                             point target_pos,
                                             float row_offset_grid,
                                             float col_offset_grid,
                                             const char** deny_reason,
                                             point* blocked_cell) const;
```

实现必须满足：

```cpp
// 伪代码，实施时沿用 point/int8_t 风格，不做动态分配。
offset_dir = margin_offset_dir_from_grid(row_offset_grid, col_offset_grid);
move_dir = normalize_axis_step(center_pos, target_pos);
distance = heuristic(center_pos, target_pos);

if residual 不是单轴、为 0、>= 1 grid:
    deny
if MOVE 不是同行/同列或 distance <= 0:
    deny

for k in [0, distance]:
    primary = center_pos + k * move_dir
    if primary != center_pos && collision_margin_cell_blocked(primary, none):
        deny("primary_blocked", primary)

    if orthogonal(offset_dir, move_dir):
        side = primary + offset_dir
        if collision_margin_cell_blocked(side, none):
            deny("side_blocked", side)

allow
```

复用现有 `collision_margin_cell_blocked()`：越界、墙、活动箱、TNT 均是 blocked；target 仍是物理空地，不作为障碍。纯 MOVE 没有 `allowed_occupied` 例外。

### 6.4 性能边界

- 只在存在 pending 且当前 action 是候选纯 MOVE 时调用。
- 只用 `point`、整数加法和有限循环，不申请堆内存，不调用 BFS/A*/sqrt。
- 最大扫描长度受 12×16 地图轴长限制。
- `collision_margin_cell_blocked()` 内箱/TNT 数量是比赛小常数。
- 不进入 motor ISR、PID ISR、5ms ramp 或 20ms 位置环。
- 成功合并还会少执行一次视觉引导 action 和一次停车/起步，运行总开销只减不增。

## 7. 调用时机重排

当前 `prepare_pending_collision_margin_recenter_for_plan()` 在循环前和 action 元数据计算前调用，无法知道这个 MOVE 是否：

- 被 `final_move_push_merge` 并入 PUSH；
- 应用 C reposition；
- 应用 D/push margin；
- 是观察末步 final offset；
- 被 path guard 取消某个 margin。

因此不能简单把“`action.type == MOVE`”塞进现有 prepare。正确顺序必须改为：

```text
1. plan reshape / optimize（原样）
2. final_move_push_merge 扫描（原样）
3. 进入 action
4. 计算 merged_with_push / effective_action / target_pos
5. 计算 C / D / final offset
6. 执行现有 margin path guard，得到最终 applied 状态
7. 判断 observation / immediate PUSH-or-EXPLODE
8. classify pending transition
9. 允许：只 arm；拒绝：真实 flush
10. 构造 move_str / profile / preview（原样）
11. 调现有 float visual executor
12. motion success -> player update -> pose sync -> state update -> manual pause
13. commit 旧 pending
14. 根据本 action 实际执行 offset defer 新 pending
```

循环前的 plan-level prepare 不再做方向判定。它只允许保留为 `flush_failed`/状态完整性守卫，或者直接删除，统一由每个 action 的完整上下文决定。

## 8. 运动层复用

纯 MOVE 继续调用：

```cpp
semantic_execute_visual_guided_float(vis_target_row,
                                     vis_target_col,
                                     0u,
                                     &move_result);
```

其中 `vis_target_row/col` 仍是原 MOVE 整数格心，不添加旧 pending offset。视觉引导会读取真实 ABS 起点：

```text
seg_delta_x = target_col - abs_col
seg_delta_y = target_row - abs_row
```

因此自然形成一次二维收敛。无需修改 `motion_model.c`，也不调用手动 `move_omnidirectional()`。

方向 profile 继续使用规划 MOVE 的主轴方向：本方案要求 pending offset `< 1 grid`，而 MOVE 距离 `>= 1 grid`，所以规划 MOVE 轴始终是名义合成向量的主轴。现有四向 PID/profile 选档、虚拟车头 180° 偏置和 `motion_speed_pid_dir_from_global_dxdy()` 调用形态保持不变。

## 9. 事务与失败语义

| 事件 | pending 处理 | 后续行为 |
|---|---|---|
| Guard allow | 只设置 `merge_armed` | 执行原 MOVE 浮点目标 |
| Guard deny | 不 clear | flush；成功后执行原 MOVE |
| Flush 失败 | 保留并置 `flush_failed` | 当前 plan 失败，禁止继续 |
| Composite motion 失败 | 保留 pending | 当前 action 失败 |
| Pose sync 失败 | 保留 pending | 当前 action 失败 |
| 手动暂停拒绝 | 保留 pending | 当前 action 失败 |
| MOVE 全流程成功 | commit 旧 pending | 再处理新 pending；本轮准入保证没有新 margin |
| solve 任意出口仍有 pending | 沿用 `solve_exit` flush | 失败保留并报警 |
| Phase 3 direct dock | 沿用正常 absorb | `flush_failed` 仍拒绝吸收 |

不得为“合并失败”新增自动重试斜向运动；安全退路只有现有 flush 和原计划。

## 10. 诊断日志

只增加 SDBG action-level 日志，不进入高频控制环：

```text
[MARGIN-MERGE] arm mode=axis_same tag=observe center=(r,c) target=(r,c)
[MARGIN-MERGE] arm mode=axis_reverse tag=reposition center=(r,c) target=(r,c)
[MARGIN-MERGE] arm mode=omni tag=observe center=(r,c) target=(r,c) offset=(r,c)
[MARGIN-OMNI-GUARD] deny reason=side_blocked cell=(r,c) fallback=flush
[MARGIN-OMNI-GUARD] allow lanes=2 distance=N
[MARGIN-MERGE] commit mode=omni reason=step_action
```

日志只用于 SDBG/串口验证，不新增 IPS、WiFi、OpenART 或手机协议字段。

## 11. 实施任务与原子提交

### Task 1: 精确记录 pending 残差，保持行为不变

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h:716-730,1196-1201`
- Modify: `Project/CODE/semantic_solver_port.cpp:1205-1367,14487-14517`

**Step 1:** 在类成员中新增 signed row/col residual，并更新 clear 初始化。

**Step 2:** 修改 defer 签名为接收 residual vector，内部派生 `recenter_dir`。

**Step 3:** 更新 `motion_succeeded` 后的 defer 调用，直接传现有 `residual_row_grid/residual_col_grid`。

**Step 4:** 确认本提交仍只允许当前 `next_dir == recenter_dir`，不得提前开放新模式。

**Step 5:** 执行：

```powershell
git diff --check
rg -n "pending_margin_recenter_(row|col)_offset_grid|defer_collision_margin_recenter" Project/CODE/semantic_solver_port.cpp Project/CODE/semantic_solver_port.h
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -r 'Project\MDK\RT106X.uvprojx' -o "$env:TEMP\pending-recenter-task1.log"
```

Expected: `git diff --check` 无输出；ARMCLANG `0 Error(s), 0 Warning(s)`。

**Step 6:** 完成四项 commit 核对后提交：

```text
refactor(solver): 记录 pending 碰撞残差向量
```

### Task 2: 把 pending 决策移动到完整 action 上下文

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp:13874-14064`
- Modify: `Project/CODE/semantic_solver_port.h:725-730`

**Step 1:** 将 plan-level/early action prepare 改为 action metadata 和所有 margin guard 完成后调用。

**Step 2:** 增加 file-local transition enum 和 classifier，但本提交只返回 `AXIS_SAME/FLUSH`。

**Step 3:** 保持 MOVE→PUSH、PUSH、EXPLODE、观察、C/D/final offset 的执行结构 byte-by-byte 不变。

**Step 4:** 执行 `git diff --check`、符号扫描、Keil 全量 Rebuild。

**Step 5:** 提交：

```text
refactor(solver): 后移 pending action 事务判定
```

### Task 3: 开放纯 MOVE 同轴反向合并

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp` classifier 与 SDBG 日志区域

**Step 1:** 在所有纯 MOVE 准入条件满足时识别 `move_dir == offset_dir`。

**Step 2:** 返回 `AXIS_REVERSE` 并只 arm，不修改目标坐标。

**Step 3:** 保持失败路径 pending retained；只在现有 commit 点清理。

**Step 4:** 执行静态检查和 Keil 全量 Rebuild。

**Step 5:** 提交：

```text
feat(solver): 合并纯 MOVE 同轴 pending 回正
```

### Task 4: 增加双通道扫掠 guard 与正交全向合并

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h:691-703`
- Modify: `Project/CODE/semantic_solver_port.cpp:581-702` 附近 guard helper
- Modify: `Project/CODE/semantic_solver_port.cpp` classifier 与 action 日志区域

**Step 1:** 实现无动态分配的 `pending_recenter_composite_move_is_safe()`。

**Step 2:** 对 primary/side 两条通道逐格调用现有 blocked helper。

**Step 3:** 只有正交且 guard allow 时返回 `OMNI_MOVE`；deny 必须进入原 flush，不得 abort plan。

**Step 4:** 确认纯 MOVE 仍以 `axis_lock=0` 调现有视觉浮点入口，`motion_model.c` 无 diff。

**Step 5:** 执行：

```powershell
git diff --check
git diff -- Project/CODE/motion_model.c Project/CODE/motion_model.h
rg -n "MARGIN-OMNI-GUARD|PENDING_RECENTER_TRANSITION_OMNI_MOVE" Project/CODE/semantic_solver_port.cpp Project/CODE/semantic_solver_port.h
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -r 'Project\MDK\RT106X.uvprojx' -o "$env:TEMP\pending-recenter-task4.log"
```

Expected: motion layer diff 为空；ARMCLANG `0 Error(s), 0 Warning(s)`。

**Step 6:** 提交：

```text
feat(solver): 安全合并纯 MOVE 全向 pending 回正
```

### Task 5: 文档、最终静态审计与实板交接

**Files:**
- Modify: `CHANGELOG.md:3`
- Modify: `docs/plans/2026-07-13-pending-recenter-safe-omni-merge.md`
- Create: `docs/实验日志/20260713/pending-recenter-safe-omni-board-check.md`（用户实板后填写）

**Step 1:** 将本方案状态更新为 Implemented，记录实际 commit、构建日志和 AXF hash。

**Step 2:** `CHANGELOG.md` 顶插行为、失败语义、性能边界与未改范围。

**Step 3:** 执行最终检查：

```powershell
git diff --check
rg -n "OBSERVE_COLLISION_MARGIN_GRID|PUSH_NORMAL_COLLISION_MARGIN_GRID|REPOSITION_LEAVE_COLLISION_MARGIN_GRID|PUSH_DELIVER_COLLISION_MARGIN_GRID" Project/CODE/semantic_solver_port.h
git diff 27885df..HEAD -- Project/CODE/motion_model.c Project/CODE/motion_model.h Project/CODE/speed_control.c openartplus_map phone-debugger
```

Expected: 四个 margin 宏数值与实施前一致；所有无关模块 diff 为空。

**Step 4:** 完成下方 T1-T12 实板矩阵后提交日志：

```text
docs: 归档 pending 安全全向合并验证
```

## 12. 实板验收矩阵

| ID | 场景 | 必须行为 | 关键日志 |
|---|---|---|---|
| T1 | pending 后下一纯 MOVE 与 recenter 同向 | 单次浮点 MOVE，无独立 flush | `mode=axis_same` |
| T2 | pending 后下一纯 MOVE 与 offset 同向 | 单次轴向 MOVE，无独立 flush | `mode=axis_reverse` |
| T3 | pending 后正交纯 MOVE，双通道全空 | 单次全向 MOVE | `guard allow` + `mode=omni` |
| T4 | side 通道有墙 | 拒绝全向，先 flush 再原 MOVE | `side_blocked` |
| T5 | side 通道有活动箱 | 拒绝全向，箱状态不变 | `side_blocked` |
| T6 | side 通道有 TNT | 拒绝全向，TNT 状态不变 | `side_blocked` |
| T7 | primary 通道越界/有墙 | 拒绝全向，不执行非法 MOVE | `primary_blocked` |
| T8 | 多格正交 MOVE，中途侧通道才被占用 | 全段拒绝，不只检查首尾 | blocked cell 为中间格 |
| T9 | MOVE→PUSH / PUSH / EXPLODE | 不进入全向 classifier | fallback reason=interaction |
| T10 | 观察 final offset / C reposition / 新 margin | 先处理旧 pending，不叠加斜向 residual | fallback reason=new_offset |
| T11 | composite motion/pose sync/manual pause 失败 | pending 保留，不 commit | 无 `commit mode=...` |
| T12 | Phase 3 正常 pending / failed flush | 正常 absorb；failed flush 拒绝返航 | 现有 Phase3 日志不变 |

完成 T1-T12 后，再回归 Classic / Semantic / Bomb 三种组合，至少覆盖 map 2/3/4。若 map 32/41 出现在批量报告中，保留原始证据并按既有规则分类为 `MAP_INVALID`。

## 13. 每个功能 commit 的四项核对

提交前必须显式逐项打勾：

- [ ] **决策块数值:** row/col residual、offset_dir、recenter_dir、move_dir 的物理意义与当前 G0/G1 坐标映射一致。
- [ ] **helper 选档正确:** 全向 MOVE 仍使用纯 MOVE 的非轴锁入口；四向 profile/PID 继续按规划主轴和虚拟车头 180° 偏置选档。
- [ ] **global/pending 残留:** arm 后失败不清；成功后只 commit 一次；flush/replace/solve exit/Phase3 无旧状态继承。
- [ ] **流程/结构对称:** MOVE/PUSH/EXPLODE、merged/fallback、dry-run/manual/normal 都保持统一外层结构；新增日志只在统一决策点输出。

口诀继续执行：改前不相关控制流 byte-by-byte 不动，改后不相关控制流也必须 byte-by-byte 不动。

## 14. 性能与无回归证明

### 14.1 运行时

- 新 guard 是 action 边界 O(path length) 整数扫描，不进入任何高频控制环。
- 不增加视觉请求频率；allow 场景由两次视觉 action 减为一次。
- 不增加停车；allow 场景少一次速度归零和 ramp 重启。
- deny 场景执行原 flush + 原 MOVE，控制路径与当前完全相同，仅多一次小地图扫描。
- 不增加动态内存，不增加线程同步，不改变 UART/WiFi/ABS 数据流。

### 14.2 行为边界

- 规划输出不变，只优化安全执行连续性。
- PUSH/EXPLODE 接触和轴锁不变。
- 观察点位与 margin 终点不变。
- 箱、TNT、目标 consumed/active 生命周期不变。
- Phase 3 pending absorb 与失败阻断不变。
- ODOM-only 编译分支不扩展；正式 `ODOM_ONLY_MOTION_ENABLED=0` 路径复用现有视觉浮点入口。

## 15. 回滚策略

按提交逆序回滚，不使用 reset：

1. 正交全向异常：revert Task 4，保留同轴反向收益。
2. 同轴反向异常：再 revert Task 3，回到当前同向行为。
3. 事务重排异常：revert Task 2 和 Task 1，完整回到 `27885df` pending 行为。

每个阶段都必须有独立 Keil 构建证据，因此不需要引入新的永久预编译开关或保留双实现分支。

## 16. 完成定义

只有同时满足以下条件才算完成：

- T1-T12 全部符合预期。
- Classic / Semantic / Bomb 基本回归通过。
- ARMCLANG 全量 Rebuild `0 Error(s), 0 Warning(s)`。
- 四个 collision margin 数值未改。
- `motion_model.*`、`speed_control.*`、OpenART、phone-debugger 无无关 diff。
- guard allow 时减少一次停车；guard deny 时严格执行原折线路径。
- 任一失败路径都没有提前清 pending。
- 实验日志、CHANGELOG、commit hash、构建 hash 已归档。
