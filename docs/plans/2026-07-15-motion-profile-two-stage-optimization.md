# Motion Profile 单段锁存、位置环解耦与清理实施计划

> **执行要求：** 后续实现 session 必须使用 `executing-plans` skill，逐任务执行，并在两个阶段门与一个视觉清理验证门停下等待用户证据。

> **Target update（2026-07-16）：** NORMAL/DUCT 不再使用两个 Keil target。所有构建均在
> `project_compile_switches.h` 手动选择参数组合后，全量构建同一个 `nor_sdram_zf_dtcm_v6`；
> 后一次构建会覆盖前一次 `Objects/RT106X.axf`，必须先记录前一次日志与 hash。

**目标：** 消除物理段中途速度换桶，再明确位置环和视觉 reset 的状态归属；不修改任何用户参数，不绕过统一运动执行器。

**架构：** 每次 `move_to_position_internal()` 调用定义一个物理段。阶段一在入口锁存 requested bucket、方向和
`g_profile_grid` cell，只修复速度 cell 中途切换；强制实板检查通过后，阶段二让 PD/deadband 跟随同一
segment bucket。视觉 reset 解耦、全局状态和死别名删除继续使用独立清理提交，确保每类变化可单独回退。

**技术栈：** C/C++、RT-Thread、ARMCLANG V6.24、Keil MDK、PowerShell、Git worktree、COM8/SDBG/PWA 实板证据。

---

## 执行契约

- Read `AGENTS.md`, `RTK.md`, `docs/competition-brief.md`, and
  `docs/plans/2026-07-15-motion-profile-segment-lock-design.md` before editing.
- 规划快照为 `829b6c9`，只用于说明调查基线。实现前必须重新读取 live `main` 和用户改动，不能把该 hash 当作强制实现基线。
- 在新的隔离 worktree 中实现，不复用文档 worktree。实现分支必须包含本设计与计划文档：
  - 若规划提交已 fast-forward 到 live `main`，从该 `main` 创建实现 worktree；
  - 若尚未合并，从规划分支最终 commit 创建实现 worktree；
  - 若 live `main` 已前进，则从新 `main` 建实现分支，并只 cherry-pick 两个规划文档 commit，随后重新核对所有行号和路径。
- 禁止从不含本计划文档的旧 `main` 直接开实现分支，避免执行 session 使用缺失或过期计划。
- 隔离 worktree 不会自动带入 live tree 的 uncommitted 用户改动。实现开始时必须逐项登记 tracked/untracked 改动；
  在第一次相关提交前把其准确内容带入实现分支并在 commit message 标注“含用户手动改动”，同时保持 live tree
  原样。若无法无损迁移或与计划文件冲突，停止并与用户确认，禁止 reset/checkout/clean/stash 覆盖。
- Re-read every live macro and `g_profile_grid` cell immediately before implementation and final sign-off.
- Do not modify any `g_profile_grid`, PID, deadband, taper, MAX, CORRECTION, BIAS, distance, PWA channel or other coefficient value.
- Do not add raw `rt_kprintf`, `printf` or UART debug output. Any new diagnostic and its formatting work must be inside `#if RTT_LOG_ENABLED` and use `LOG_I(...)`.
- Do not generate or run vehicle scripts, host motion simulations or ad-hoc firmware tests. Agent verification is source audit plus Keil builds; the user performs board tests.
- 阶段一未取得用户实板证据并明确通过前，不得进入阶段二；阶段二未通过前，不得执行行为相关清理。
- Do not push. Fast-forward merge to `main` only when explicitly requested after all required checkpoints.

### Task 1：复核 live 状态并创建实现 worktree

**Files:**
- Verify: `AGENTS.md`
- Verify: `Project/CODE/project_compile_switches.h`
- Verify: `Project/CODE/motion_model.h`
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/semantic_solver_port.cpp`
- Verify: `Project/CODE/serial_uart.c`
- Verify: `Project/USER/src/main.c`

**Step 1：检查 live 分支、worktree 和远端关系**

Run from the live repository:

```powershell
git status --porcelain=v2 --branch
git worktree list --porcelain
git rev-parse HEAD
git log -5 --oneline
```

Expected: report the exact branch/HEAD and preserve every user-owned uncommitted change. If a dirty file overlaps this plan, stop and reconcile it before creating a stale worktree; unrelated dirty files也必须按执行契约带入后续提交，不能因 worktree 隔离而漏掉。Do not reset, checkout or clean it.

**Step 2：重新读取所有 checkout-sensitive 值**

Run:

```powershell
rg -n "MOTION_PARAMETER_VARIANT|PWA_ENABLED|IPS200PRO_ALARM_ONLY_ENABLED|STRICT_INNER_PD_ENABLED|ODOM_ONLY_MOTION_ENABLED|RTT_LOG_ENABLED" Project/CODE Project/MDK/RT106X.uvprojx Project/MDK/RT106X.uvoptx
rg -n "g_profile_grid|POS_KP|POS_KD|POS_KD_SHORT|POS_DEADBAND_CM_|SHORT_BUCKET_EUCLID_MAX_GRID_SQ" Project/CODE/motion_model.c Project/CODE/motion_model.h
rg -n "effective_bucket|g_last_effective_bucket|g_is_long_push|pick_profile_cfg_grid|apply_direction_scale" Project/CODE Project/USER/src
```

Expected: capture current values and call sites in the task log. Do not reuse values from this plan if the live checkout differs.

**Step 3：建立回退锚点**

先按执行契约解析出包含规划文档的 `<implementation-base>`，再对该准确 commit 建本地 annotated tag：

```powershell
git tag -a -m "Before motion profile segment lock" baseline/pre-motion-profile-segment-lock-20260715 <implementation-base>
git rev-list -n 1 baseline/pre-motion-profile-segment-lock-20260715
git rev-parse <implementation-base>
```

Expected: both hashes match. If that tag already exists, verify it instead of moving it；若它指向另一基线，使用带递增后缀的新 tag 并记录，禁止强制移动旧锚点。

**Step 4：创建隔离实现 worktree**

使用 Step 3 已确认且完成 live recheck 的 `<implementation-base>`，再从 live 仓库根目录执行：

```powershell
git worktree add -b codex/motion-profile-segment-lock `
  D:\Desktop\RTT1064V8\rt1064-sokoban-car-motion-profile-lock <implementation-base>
```

Expected: 新 worktree 指向已核验基线、包含两份规划文档且状态 clean。若目标分支或目录已存在，先检查并复用/改名，禁止删除未知 worktree。

### Task 2：保存改前源码与构建基线

**Files:**
- Build: `Project/MDK/RT106X.uvprojx`
- Inspect: `Project/CODE/motion_model.c:2351-2398, 2766-3157`
- Inspect: `Project/CODE/motion_model.h:629-636, 751-763`

**Step 1：证明当前源码仍存在真实缺陷**

Run:

```powershell
rg -n -C 4 "effective_bucket|motion_profile_speed_limit\(profile_cfg" Project/CODE/motion_model.c
git blame -L 2773,2774 -- Project/CODE/motion_model.c
git blame -L 2891,2913 -- Project/CODE/motion_model.c
```

Expected: the loop derives `profile_cfg` from `effective_bucket`, while comments claim the speed profile is fixed.

同时记录验证能力边界：当前没有覆盖运动层的 host/unit test；SDBG 是 dry-run/内存回放，不执行物理运动，
所以只能证明求解与动作合并未回归，不能证明速度桶策略。

**Step 2: Select NORMAL and full rebuild the single v6 target**

先把 `project_compile_switches.h` 的 `MOTION_PARAMETER_VARIANT` 临时改为 NORMAL，再从
`Project/MDK` 运行：

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' `
  -r '.\RT106X.uvprojx' `
  -t 'nor_sdram_zf_dtcm_v6' `
  -j0 `
  -o "$env:TEMP\motion-profile-baseline-normal.log"
```

Wait for the log to finish. Expected final summary: `0 Error(s), 0 Warning(s)`.

**Step 3: Restore DUCT and rebuild the same v6 target**

把同一个头文件宏恢复为默认 DUCT，再运行：

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' `
  -r '.\RT106X.uvprojx' `
  -t 'nor_sdram_zf_dtcm_v6' `
  -j0 `
  -o "$env:TEMP\motion-profile-baseline-duct.log"
```

Expected final summary: `0 Error(s), 0 Warning(s)`.

**Step 4: Record baseline evidence**

在下一次构建覆盖输出前，分别记录两次 Program Size、map/AXF hash 和准确的 active 源码值。
Do not commit AXF/object artifacts.

### Task 3：阶段一，在物理段入口一次性选择 profile

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`
- Modify: `Project/CODE/motion_model.c:566-581, 2766-2913, 3148-3157`
- Modify comments: `Project/CODE/motion_model.h:339-357, 751-763`

**Step 1: Add a pure requested-bucket sanitizer**

Near the existing profile picker, add:

```c
static int motion_profile_bucket_sanitize(int bucket)
{
    if (bucket < MOTION_BUCKET_NORMAL || bucket > MOTION_BUCKET_SHORT) {
        return MOTION_BUCKET_NORMAL;
    }
    return bucket;
}
```

This helper changes no valid caller behavior.

**Step 2: Add the physical-segment selector**

Add a private helper that preserves an explicit SHORT request and converts a physically short NORMAL/LONG request to SHORT only once at segment entry:

```c
static int motion_profile_segment_bucket(int requested_bucket,
                                         float initial_dist_sq_cm)
{
    const float short_threshold_sq =
        (float)SHORT_BUCKET_EUCLID_MAX_GRID_SQ * GRID_X_UNIT * GRID_X_UNIT;
    const int bucket = motion_profile_bucket_sanitize(requested_bucket);

    if (bucket == MOTION_BUCKET_SHORT ||
        initial_dist_sq_cm <= short_threshold_sq) {
        return MOTION_BUCKET_SHORT;
    }
    return bucket;
}
```

Do not add a new threshold or coefficient. Keep the current square-grid assumption exactly as the existing implementation does.

**Step 3: Make the existing safe picker the only grid-cell entry**

Have `pick_profile_cfg_grid()` sanitize the bucket/direction and return
`&g_profile_grid[bucket][direction]` directly. Remove the one-line `apply_direction_scale()` wrapper after its last caller is gone.

Expected: PWA can still mutate the selected global cell because the motion layer stores a pointer, not a copied struct.

**Step 4: Declare private per-call segment state**

At the top of `move_to_position_internal()`, add defaults that are safe on early `goto` exits:

```c
int requested_profile_bucket = MOTION_BUCKET_NORMAL;
int segment_profile_bucket = MOTION_BUCKET_NORMAL;
int segment_profile_direction = MOTION_DIR_FORWARD_BACK;
const MotionProfileConfig *segment_profile_cfg = RT_NULL;
```

Do not add a new global.

**Step 5: Lock bucket, direction and cell after input validation**

Compute the initial squared physical distance once, use it for `total_dist_cm`, then initialize:

```c
requested_profile_bucket = motion_profile_bucket_sanitize(g_motion_profile_bucket);
segment_profile_bucket = motion_profile_segment_bucket(requested_profile_bucket,
                                                       initial_dist_sq_cm);
segment_profile_direction = motion_profile_direction_from_speed_pid();
segment_profile_cfg = pick_profile_cfg_grid(segment_profile_bucket,
                                            segment_profile_direction);
```

The boundary is one `move_to_position_internal()` call. Odom polyline legs therefore select separately, while one long visual segment cannot switch in its tail.

**Step 6：增加可完全编译剔除的策略追踪**

在 `project_compile_switches.h` 增加唯一真源，默认关闭：

```c
#ifdef MOTION_PROFILE_TRACE_ENABLED
#error "MOTION_PROFILE_TRACE_ENABLED 的唯一真源必须保留在 project_compile_switches.h"
#endif
#define MOTION_PROFILE_TRACE_ENABLED  (0)
#if (MOTION_PROFILE_TRACE_ENABLED != 0) && (MOTION_PROFILE_TRACE_ENABLED != 1)
#error "MOTION_PROFILE_TRACE_ENABLED 只支持 0 或 1"
#endif
```

只记录三个事件：段开始、第一次进入现有末端阈值、段结束。不得逐 20ms 输出。trace 专用计数、状态、
数值换算和 `LOG_I(...)` 必须一起位于：

```c
#if MOTION_PROFILE_TRACE_ENABLED && RTT_LOG_ENABLED
...
#endif
```

字段至少包括：`api`、`requested_bucket`、`segment_bucket`、`speed_bucket`、`control_bucket`、
`direction`、`total/remain_x100`、`limit_x100`、`kd_x1000`、`result`。阶段一首次进入末端区时应显示
`speed_bucket=segment_bucket`、`control_bucket=SHORT`；阶段二两者均为 `segment_bucket`。
诊断关闭时不得保留 trace 状态、格式化计算、字符串或运行时分支；不新增 PWA layout/协议字段。

**Step 7: Keep terminal behavior but remove it from speed selection**

Inside the 20ms loop, rename the local `effective_bucket` concept to `terminal_bucket` in comments/local code. Keep its current distance rule and keep these Stage 1 consumers only:

- arrival `stop_dist_cm`;
- non-STRICT `kd_use`;
- STRICT main-axis `kd_x_eff`;
- `g_last_effective_bucket` compatibility write for current visual post-check reset.

Replace the speed call with:

```c
profile_state.profile_speed_limit =
    motion_profile_speed_limit(segment_profile_cfg, traveled_cm, dist);
```

There must be no per-tick grid-cell lookup from terminal distance.

**Step 8: Correct only the directly affected comments**

Document:

- `g_motion_profile_bucket` is the caller request;
- segment bucket/direction are locked per physical call;
- terminal bucket remains temporarily for Stage 1 position-control compatibility;
- PWA updates to the locked cell remain live.

Do not rewrite unrelated historical comments yet.

### Task 4：验证并提交阶段一

**Files:**
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/motion_model.h`
- Build: `Project/MDK/RT106X.uvprojx`

**Step 1: Run the Stage 1 source assertions**

Run:

```powershell
rg -n -C 4 "segment_profile_bucket|segment_profile_direction|segment_profile_cfg" Project/CODE/motion_model.c
rg -n "motion_profile_speed_limit\(" Project/CODE/motion_model.c
rg -n "effective_bucket|terminal_bucket|g_last_effective_bucket" Project/CODE/motion_model.c Project/CODE/motion_model.h
rg -n "apply_direction_scale" Project/CODE/motion_model.c
```

Expected:

- the only movement-speed cfg is `segment_profile_cfg`;
- terminal state appears only in deadband/KD/compatibility ABS paths;
- `apply_direction_scale` has no match.

**Step 2: Verify log-off zero overhead structurally**

Run:

```powershell
rg -n -C 6 "MOTION_PROFILE_TRACE_ENABLED|\[MPROF\]" Project/CODE/project_compile_switches.h Project/CODE/motion_model.c
```

Expected: 所有 trace 专用内容均在双 gate 内。

**Step 3: Complete the project four-item checklist**

Record all four as checked before commit:

1. Decision values: requested/initial-distance truth table preserves SHORT and keeps long MOVE/PUSH semantics.
2. Helper selection: segment direction uses the existing virtual-heading-aware direction chain once per physical call.
3. Global residue: no new global; callers still reset their existing globals; locals cannot leak to the next segment.
4. Flow symmetry: visual, continuous, fail-open and odom legs all use the same internal selection path.

**Step 4: Build NORMAL and DUCT**

Repeat Task 2 Steps 2-3 with new Stage 1 log names. Expected for both: `0 Error(s), 0 Warning(s)`.

**Step 5: Compile the dormant STRICT branch**

Temporarily change only `STRICT_INNER_PD_ENABLED` from its live value to `1`, then use the header selector to build the same v6 target once as NORMAL and once as DUCT. Restore the exact live value with `apply_patch` and rebuild both selections once more.

Expected: both builds end with `0 Error(s), 0 Warning(s)` and the final source value matches the pre-task snapshot.

**Step 6: Compile the PWA contract**

当前规划快照中 PWA 与 alarm-only 互斥。临时成对设置 `PWA_ENABLED=1`、
`IPS200PRO_ALARM_ONLY_ENABLED=0`，构建 NORMAL；随后将两个宏逐项恢复为任务 1 的准确 live 值并重建。

Expected: both builds succeed; `parameter_wifi_adjustment.c` still writes the same six global cells and the locked pointer sees those RAM updates.

**Step 7：验证 trace ON/OFF 契约**

临时打开 `MOTION_PROFILE_TRACE_ENABLED=1` 与 `RTT_LOG_ENABLED=1` 构建 NORMAL 诊断固件；随后恢复两者原值，
重新构建正式 NORMAL。检查关闭态 map/AXF：

```powershell
rg -a "\[MPROF\]" Project/MDK/Objects/RT106X.axf Project/MDK/Listings/RT106X.map
```

Expected: 诊断构建成功；恢复后的源码值与任务 1 快照一致，关闭态命令无匹配。不能只凭源码 `#if` 推断零开销。

**Step 8: Run repository hygiene checks**

```powershell
git -c core.whitespace=cr-at-eol diff --check
git diff -- Project/CODE/project_compile_switches.h Project/CODE/motion_model.c Project/CODE/motion_model.h
git status --short
```

Expected: only intended Stage 1 files are modified and no temporary switch edit remains.

**Step 9: Commit Stage 1**

Use a temporary UTF-8 commit message file:

```text
fix(motion): 固定物理段速度档位

- 段入口按请求桶和实际初始距离锁存 profile cell
- 距离型 planner 继续读取实际 traveled/remain
- 保留现有末端 KD/deadband/ABS 行为
- 增加默认关闭且可完全编译剔除的策略追踪
- 不修改任何运动参数数值
```

Stage exactly the intended motion files and commit with `git commit -F <temp-file>`.

### Task 5：阶段一强制实板检查点

**Files:**
- Create after evidence exists: `docs/实验日志/20260715/g-profile-grid-phase1/stage1-board.md`

**Step 1：准备不改参数的诊断固件**

Use the committed Stage 1 source. 临时打开 `MOTION_PROFILE_TRACE_ENABLED` 与 RTT 日志生成诊断固件；需要波形时
按互斥约束成对打开 PWA/关闭 alarm-only。不得改 profile/PID/deadband/MAX/阈值；完成采集后恢复任务 1
记录的准确 live 值或用户明确指定的最终值。

**Step 2：用户执行物理测试矩阵**

The user flashes the board and captures COM8/PWA evidence for:

| 用例 | 入口 | 最低重复数 | 阶段一期望 |
|---|---|---:|---|
| 1 格 SHORT，前/后/左/右 | 位置环实验或正式动作 | 每向 3 次 | speed/control 均为 SHORT |
| 5 格 NORMAL，前/后/左/右 | 位置环实验或正式 MOVE | 每向 3 次 | speed 始终 NORMAL；末端 control 才为 SHORT |
| ≥2 格 LONG PUSH，纵向 | 真实求解器 PUSH/EXPLODE | 3 次 | 末 28.28cm 仍读取 LONG cell |
| ≥2 格 LONG PUSH，横向 | 真实求解器 PUSH/EXPLODE | 3 次 | 同上，方向列为 LATERAL |
| 同向 MOVE->PUSH 合并段 | 真实合并动作 | 3 次 | approach 与 push 属于同一 LONG 物理段 |
| visual fail-open/odom polyline | 实际启用该路径时 | 1 次烟测 | fallback 继承动作请求；每条 leg 单独锁方向 |
| DUCT 固件 + KEY2 武装涵道 | 5 格 NORMAL + 1 个 LONG PUSH | 各 1 次 | variant 日志为 DUCT，涵道全程开启，策略与 NORMAL 一致 |

LONG 测试必须来自真实 PUSH/EXPLODE，位置环实验只覆盖 SHORT/NORMAL。可先由用户用 SDBG dry-run 找到
`action=PUSH_BOX/PUSH_BOMB` 且 `move=U2/D2/L2/R2` 以上的候选段，再运行同图进行物理测试；SDBG 本身
不能证明桶策略。当前 `scripts/sdbg_capture.py` 仍依赖已下线的 `sdbg_last`，不得把它当终态权威，
求解终态使用 `sdbg_ai <实际 moves 数>`。

DUCT 用例必须先确认启动/参数日志显示 `variant=DUCT`（即 `MOTION_PARAMETER_VARIANT_NAME` 展开为 DUCT），再按 KEY2 武装涵道并在整次
动作中保持开启；只刷 DUCT 固件但未开涵道的物理结果不能代表 DUCT 工况。

**Step 3：记录阶段一验收证据**

Required observations:

- `[MPROF]` 段开始与首次末端事件显示 `speed_bucket == segment_bucket`，源码审查证明没有逐拍重选 cell。
- Long PUSH planner target never jumps toward the SHORT cell in the final 28.28cm；PWA/COM8 波形与事件日志一致。
- Long MOVE decelerates continuously; one-grid actions start and remain SHORT.
- No new timeout, stuck, reverse correction storm, wheel saturation or final ABS regression.
- 记录最大速度、末 28cm速度、进入死区时间、最大超调、误差过零/反向修正次数、轮速饱和和最终 ABS 残差。

**Step 4：决策门**

- PASS: commit the evidence note and continue to Task 6。LONG 纵/横末段无提速且无新增撞击/丢箱/timeout 才算通过。
- FAIL: stop. Fix or revert Stage 1 with a normal follow-up/revert commit; do not start Stage 2.
- NO DATA: keep the branch at the Stage 1 checkpoint and hand it back to the user. Do not infer success from source/build evidence.

### Task 6：阶段二，让位置环跟随 segment bucket

**Files:**
- Modify: `Project/CODE/motion_model.c:420-448, 2766-3102`
- Modify comments: `Project/CODE/motion_model.h:751-763`

**Step 1：增加读取 live RAM 的位置参数 selector**

```c
static float motion_position_deadband_for_bucket(int bucket)
{
    if (bucket == MOTION_BUCKET_SHORT) return g_pos_deadband_cm_short;
    if (bucket == MOTION_BUCKET_LONG) return g_pos_deadband_cm_long;
    return g_pos_deadband_cm_normal;
}

static float motion_position_kd_for_bucket(int bucket)
{
    return (bucket == MOTION_BUCKET_SHORT) ? g_pos_kd_short : g_pos_kd;
}
```

每个 20ms 外环重新调用 selector，禁止在段入口复制 KD/deadband 浮点值；PWA 写 RAM 后仍须在下一拍生效。

**Step 2：把位置控制消费者改为 segment bucket**

以下位置统一读取 `segment_profile_bucket`：

- early REACHED 的 deadband；
- 主循环 deadband；
- `STRICT_INNER_PD_ENABLED=0` 的 `kd_use`；
- `STRICT_INNER_PD_ENABLED=1` 的主轴 `kd_x_eff`。

STRICT 副轴必须保持当前 `g_pos_kd` + NORMAL deadband，不能顺手改成桶对称。阶段二暂时保留 terminal bucket，
但唯一允许的消费者只剩 `g_last_effective_bucket` 视觉复位兼容写入；这样本提交只改变位置控制律。

**Step 3：同步策略追踪语义**

阶段二的末端 trace 应显示 `speed_bucket == control_bucket == segment_bucket`。trace 只读 selector 本拍实际值，
不得缓存 KD/deadband，也不得引入新的调参面。

**Step 4：记录唯一显著行为变化**

注释只陈述选择关系，不写“增强/更优”：NORMAL/LONG 整段使用 `g_pos_kd`，SHORT 整段使用
`g_pos_kd_short`。提交前从 live 源码记录当前值，但不修改它们。

### Task 7：验证、提交并板测阶段二

**Files:**
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/motion_model.h`
- Create after evidence: `docs/实验日志/20260715/g-profile-grid-phase2/stage2-board.md`

**Step 1：源码断言**

```powershell
rg -n "segment_profile_bucket|motion_position_deadband_for_bucket|motion_position_kd_for_bucket" Project/CODE/motion_model.c
rg -n "effective_bucket|terminal_bucket|g_last_effective_bucket" Project/CODE/motion_model.c Project/CODE/motion_model.h
rg -n -C 8 "kd_x_eff|y_in_db" Project/CODE/motion_model.c
```

Expected: dynamic/terminal bucket 只剩视觉兼容状态；速度、到位 deadband、非 STRICT KD、STRICT 主轴 KD 均不再读取它。

**Step 2：构建矩阵**

依次构建并保存日志：NORMAL default、DUCT default、临时 STRICT=1 的 NORMAL 与 DUCT、恢复 STRICT 原值后的
NORMAL/DUCT。另按互斥约束临时设置 PWA=1/alarm-only=0 构建 NORMAL，证明 selector 仍读取相同 live RAM
变量，随后逐项恢复两个宏。
每次都必须等待日志出现 `0 Error(s), 0 Warning(s)`；最终宏值与任务 1 快照一致。

**Step 3：项目四项核对**

1. **决策块数值 ✓**：NORMAL/LONG/SHORT 只改变参数来源，不改任何数值。
2. **helper 选档 ✓**：STRICT 两种宏态的主轴使用同一个 sanitized segment bucket；副轴保持原逻辑。
3. **global 残留 ✓**：没有新增 global；旧 `g_last_effective_bucket` 仅为下一清理提交保留。
4. **流程/结构 5 路对称 ✓**：visual、continuous、fail-open、odom leg 都复用同一内核，没有新增旁路。

**Step 4：提交阶段二代码**

```text
refactor(motion): 固定物理段位置环策略

- 位置 KD 与 deadband 跟随段初锁存桶
- PWA 继续逐拍更新所选桶的 live RAM 参数
- 保留视觉 reset 兼容状态以隔离本次控制律变化
- 不修改任何控制参数数值
```

**Step 5：用户执行阶段一/阶段二 A/B**

重复 Task 5 的相同路线、固件和最低重复数，比较：最大超调、进入 deadband 时间、误差过零/反向修正次数、
末端震荡、轮速饱和、最终 ABS 残差和视觉复检次数。每次 A/B 使用相同地图、方向、载荷和参数快照；
PWA 只用于波形，不把串口开销下的绝对耗时与比赛静音固件直接比较。

**Step 6：阶段二决策门**

- PASS：任一关键方向不得在 3 次中有 2 次明显退化；提交证据后进入 Task 8。
- FAIL：只 `git revert` 阶段二提交，保留阶段一；不得临时增加 KD 插值、滞回或新参数补救。
- INCONCLUSIVE：停在阶段二 commit，等待更多用户板测，不执行清理。

### Task 8：解耦视觉 ABS reset 并删除末端桶状态

**Files:**
- Modify: `Project/CODE/motion_model.c:191-200, 899-1375, 2766-2930, 3398-3864`
- Modify: `Project/CODE/motion_model.h:751-763`

**Step 1：把 reset 绑定到明确的视觉成功事件**

给内部 `visual_guide_run_post_check()` 增加 `OpenmvAbsCommittedSnapshot *approved_snap` 输出参数：函数入口
清零；每次通过现有 freshness/jump/observer/cluster 检查的 `post_snap` 都复制进去；达到连续命中条件并返回
`VISUAL_GUIDE_REVIEW_REACHED` 时，它保存的就是实际完成稳定判定的最后一帧。stale retry 每次调用都重新清零，
调用方只使用最终返回 REACHED 的那次输出。

抽取不再主动读取 global latest 的 reset helper，并且只在已有的
`review_state == VISUAL_GUIDE_REVIEW_REACHED` 物理段后稳定复检分支调用：

```c
static void visual_guide_reset_pose_after_reached(
    const OpenmvAbsCommittedSnapshot *approved_snap)
{
    if (approved_snap && approved_snap->valid) {
        pose_observer_reset(approved_snap->abs_col * GRID_X_UNIT,
                            approved_snap->abs_row * GRID_Y_UNIT,
                            current_angle);
        LOG_I("[VIS_GUIDE] reached odom reset ABS=(%d,%d)cm seq=%u\n",
              (int)(approved_snap->abs_col * GRID_X_UNIT),
              (int)(approved_snap->abs_row * GRID_Y_UNIT),
              (unsigned int)approved_snap->seq);
    }
}
```

禁止在复检返回后重新调用 `openmv_abs_committed_snapshot_read()` 取得“更新”的帧，否则稳定判定与 reset
数据源再次脱节。
不得在 arrived-before-segment、forced/degraded pass、fail-open、timeout、cancel、stale 或 denied 分支调用。
不得新增未门控日志；现有 `LOG_I` 参数计算若 RTT log 关闭仍有成本，应一并放入已有 gate。

**Step 2：删除 terminal/effective 状态**

删除功能路径内 threshold/terminal bucket、`g_last_effective_bucket` 定义、extern、写入、读取和失真注释。
`SHORT_BUCKET_EUCLID_MAX_GRID_SQ` 仍用于段入口选择，不删除；`VIS_GUIDE_SHORT_DISTANCE_MAX_GRID` 仍用于
视觉缩放分类，不改名、不合并。

三事件 trace 的末端区判断允许继续存在，但其状态和 threshold 计算必须完全位于
`#if MOTION_PROFILE_TRACE_ENABLED && RTT_LOG_ENABLED` 内，命名为 trace-only 语义；正式 trace-off 固件中不得存在。

**Step 3：记录兼容边界**

默认 deadband 下，旧逻辑在 REACHED 时必为 SHORT，所以 reset 触发条件等价；但数据源刻意从
“返回后重读 latest”改为“复检实际批准的 snapshot”，应记录获准 seq 与 reset seq 一致。若 PWA 把
deadband 改到大于 28.28cm，旧逻辑可能跳过 reset，而新逻辑仍会在稳定 REACHED 时 reset。把两项边界
写入实验记录，不把它误报为全参数空间逐位等价。

**Step 4：静态、构建和定向验证**

```powershell
rg -n "effective_bucket|terminal_bucket|g_last_effective_bucket" Project/CODE/motion_model.c Project/CODE/motion_model.h
rg -n -C 10 "approved_snap|visual_guide_reset_pose_after_reached|VISUAL_GUIDE_REVIEW_REACHED" Project/CODE/motion_model.c
git -c core.whitespace=cr-at-eol diff --check
```

Expected: 第一条无功能状态匹配（双 gate 内允许 trace-only tail-zone 命名，但不得叫 terminal bucket）；
reset helper 只在稳定 REACHED 分支有一个调用点，且 helper 内无 latest snapshot read。通过头文件宏选择，
在同一个 v6 target 下分别构建 NORMAL、DUCT，并分别叠加临时 `STRICT_INNER_PD_ENABLED=1`。再临时设置
`MOTION_PROFILE_TRACE_ENABLED=1`、`RTT_LOG_ENABLED=1` 构建 NORMAL 视觉诊断固件，证明 trace-only
tail-zone 代码实际可编译，并保存该 AXF/hash 供下一步板测。随后逐项恢复两个日志宏的任务 1 原值，
在同一个 v6 target 下重新全量构建正式 NORMAL/DUCT；所有构建均须为 `0 Error(s), 0 Warning(s)`，
最终恢复默认 DUCT。

**Step 5：完成项目四项核对**

1. **决策块数值 ✓**：只把旧“REACHED 时必为 SHORT”事实改写成显式 REACHED 事件，不改坐标/阈值/增益。
2. **helper 选档 ✓**：reset helper 使用 post-check 返回的获准 snapshot，并沿用 row/col 到 x/y 的当前映射。
3. **global 残留 ✓**：`g_last_effective_bucket` 定义、extern、写入和读取全部删除，无跨段残留替代品。
4. **流程/结构 5 路对称 ✓**：仅稳定 REACHED 分支新增统一调用，其他 success/failure/degraded 分支结构不变。

**Step 6：提交视觉状态清理**

```text
refactor(motion): 解耦视觉到位复位与速度桶

- 稳定复检 REACHED 后使用同一获准 ABS snapshot reset
- 删除动态末端桶和 g_last_effective_bucket
- 保持失败、取消和降级分支原有语义
```

**Step 7：视觉清理验证门**

用户刷入 Step 4 的 trace+RTT-log NORMAL 候选固件做最小定向板测：成功 REACHED + valid approved snapshot 恰好 reset 一次，且
post-check 最终获准 seq 与 reset seq 相同；无效快照、失败、取消、预到位不 reset。

- PASS：提交 `docs/实验日志/20260715/g-profile-grid-phase2/visual-reset-cleanup-board.md`，再进入 Task 9。
- FAIL：`git revert` 仅 Task 8 候选 commit，保留阶段一/二，并归档失败日志。
- NO DATA：停在 Task 8 候选 commit，明确标记“视觉清理待板测”，不得继续死别名清理或宣称完成。

### Task 9：删除死别名并校正实现注释

**Files:**
- Modify: `Project/CODE/motion_model.c:191-200, 566-581, 2730-2736, 3013-3084`
- Modify: `Project/CODE/motion_model.h:339-357, 751-763`
- Modify: `Project/CODE/semantic_solver_port.cpp:44, 1159-1189, 14163-14266`
- Modify: `Project/USER/src/main.c:112, 238-266`
- Do not modify: `__sdbg_repro/**`

**Step 1：重新证明 `g_is_long_push` 在 active source 中只写不读**

```powershell
rg -n "g_is_long_push" Project/CODE Project/USER/src
```

逐条分类 definition/extern/assignment/comment；若实现时出现任何 live reader，停止本清理，不作猜测。

**Step 2：机械删除死别名**

仅删除 active source 的定义、extern、同步写和 reset 写；不触碰 `__sdbg_repro/**` 或历史实验归档。

**Step 3：收敛 helper 与注释**

- `pick_profile_cfg_grid()` 是唯一带边界保护的 grid cell 入口；`apply_direction_scale()` 无残留。
- 只改与 requested/segment bucket、一次性短距离选择、固定 profile direction、STRICT 主轴 KD 直接相关的注释。
- 删除历史硬编码 `v_max/KD` 说法，不把 NORMAL/DUCT 当前同值误写成永久相同。

**Step 4：验证与提交**

```powershell
rg -n "g_is_long_push|effective_bucket|g_last_effective_bucket|apply_direction_scale" Project/CODE Project/USER/src
git -c core.whitespace=cr-at-eol diff --check
```

Expected: active source 无匹配。NORMAL/DUCT 两次头文件选择下，同一个 v6 target 都为
`0 Error(s), 0 Warning(s)`。

提交前四项核对：决策块数值未动；profile helper 仍只接收原 bucket/direction；死 global 无残留；删除赋值前后
各 success/failure/fallback 分支的控制流、日志和 IPS 语句 byte-by-byte 保持原结构，不借清理重排代码。

```text
refactor(motion): 清理旧速度桶兼容状态

- 删除只写不读的 g_is_long_push
- 收敛 profile grid 安全访问入口
- 修正动态桶和历史参数失真注释
```

### Task 10：同步项目文档与实验凭据

**Files:**
- Modify: `Project/CODE/parameter_wifi_adjustment_README.txt:180-252, 295-302, 458-466`
- Modify: `AGENTS.md:5.0b and motion-profile notes`
- Modify: `CHANGELOG.md:top`
- Create/update: `docs/实验日志/20260715/g-profile-grid-phase1/README.md`
- Create/update: `docs/实验日志/20260715/g-profile-grid-phase2/README.md`

**Step 1：更新 PWA 契约**

说明 profile combo 仍在下一 20ms 外环更新已锁存 global cell 的 RAM 内容，但不能改变本段 bucket/direction
索引；阶段二后 KD/deadband 逐拍从 segment bucket 对应 RAM 变量读取。不得改协议、combo ID 或数值。

**Step 2：从 live 源码更新 AGENTS.md**

记录 requested/segment bucket 所有权、一个物理调用的锁存边界、距离 planner 仍使用实际
traveled/remain、PD/deadband 跟随 segment bucket、视觉稳定复检 reset 与 bucket 无关。所有“当前值”
在编辑前重新 `rg`，不能复制本计划快照。

**Step 3：顶插 CHANGELOG**

记录根因、两阶段行为、视觉/死状态清理、保留路径、构建矩阵和用户板测结论。历史条目不改；如果板测
尚未完成，只记录 pending 事实，不写“已稳定/已验证”。

**Step 4：归档证据**

每阶段 README/附件至少包含：base/source/commit hash、NORMAL/DUCT build log 与 AXF SHA256、宏和参数
快照、四项核对、COM8 原始日志、测试矩阵 CSV、前后 `list_memheap/list_thread`、SDBG 结果及其能力边界、
用户实板结论。大二进制产物不入 git，只记录路径与 hash。

**Step 5：提交文档**

```text
docs(motion): 记录物理段速度与位置环策略
```

`AGENTS.md` 和关键文档按仓库规则直接提交到实现分支，不留未提交文档改动。

### Task 11：最终核验与交接

**Files:**
- Verify all files changed since `baseline/pre-motion-profile-segment-lock-20260715`
- Build: `Project/MDK/RT106X.uvprojx`

**Step 1：审阅完整 diff 与提交序列**

```powershell
git diff --stat baseline/pre-motion-profile-segment-lock-20260715..HEAD
git diff baseline/pre-motion-profile-segment-lock-20260715..HEAD -- Project/CODE Project/USER/src AGENTS.md CHANGELOG.md docs
git log --oneline baseline/pre-motion-profile-segment-lock-20260715..HEAD
```

预期逻辑提交顺序：阶段一速度锁存、阶段一证据、阶段二位置环、阶段二证据、视觉状态清理、死别名清理、
最终文档。证据未取得时允许停在对应 checkpoint，但不得跳过后伪装成完成。

**Step 2：证明参数数值零改动**

重复 Task 1 的全部宏/profile/PID 搜索，并对 base..HEAD 做数值 diff 审查。除用户在实施期间另外提供的
手动改动外，Agent-owned commit 不得包含任何 profile、PID、deadband、taper、MAX、CORRECTION、BIAS、
阈值或 PWA channel 数值变化。

**Step 3：最终源码与零开销断言**

```powershell
rg -n "effective_bucket|g_last_effective_bucket|g_is_long_push|apply_direction_scale" Project/CODE Project/USER/src
rg -n "segment_profile_bucket|segment_profile_direction|segment_profile_cfg" Project/CODE/motion_model.c
rg -a "\[MPROF\]" Project/MDK/Objects/RT106X.axf Project/MDK/Listings/RT106X.map
git -c core.whitespace=cr-at-eol diff --check baseline/pre-motion-profile-segment-lock-20260715..HEAD
```

预期：旧状态在 active source 无匹配；segment lock 只存在于共享运动内核；正式 trace-off AXF/map 无匹配。

**Step 4：最终全量构建**

从恢复后的最终配置依次手动选择 NORMAL/DUCT，全量构建同一个 v6 target，等待两份日志
`0 Error(s), 0 Warning(s)`；每次覆盖前记录 Program Size、AXF hash 和宏快照，最终恢复默认 DUCT，
不能只报告 UV4 exit code。

**Step 5：最终用户回归门**

- SDBG：用户对当前 map_2/3/4 重新执行 `sdbg_solve`，用实际 moves 数调用 `sdbg_ai <moves>`，确认 0 active；
  Bomb 再选一个有效锚点。它只证明求解/动作合并未回归。
- 实车：Classic/Semantic/Bomb 三组合至少各一次，map_2/3/4 为基本回归，map_6/7/8 用于新问题；
  DUCT 先确认 variant 日志，再用 KEY2 武装并全程保持涵道，至少做 5 格 NORMAL 和一个 LONG PUSH 烟测。
- 未取得用户实板证据时，最终状态只能写“代码/构建完成，板测待完成”，不得宣称优化完成。

**Step 6：确认分支状态并交接**

```powershell
git status --porcelain=v2 --branch
git worktree list --porcelain
```

报告实现分支、HEAD、base、相对 live main 的 ahead/behind 和每个 checkpoint 状态。仅在用户明确要求后
fast-forward 合并到 `main`；未明确要求不得 merge，不得 push。

## 停止条件

出现任一情况时停止并报告，不猜测、不调参：

- live 用户改动与计划文件重叠且无法安全保留；
- 实现基线不含本计划，或 live main 已变化而行号/调用链未重新核对；
- 阶段一板测不能证明 LONG 末端提速已消失，或出现撞击、丢箱、timeout 等新回归；
- 阶段二到位稳定性退化或实板证据不足；
- visual reset 出现在非稳定 REACHED 分支，或成功分支没有有效 reset 证据；
- 原本 dead alias 在 live checkout 中出现读取者；
- NORMAL/DUCT/STRICT/PWA/trace 构建矩阵无法恢复到用户最终配置；
- 下一步需要 Agent 选择或修改任何调参系数；
- 试图整体 revert `af54667`，或通过保留两套运行时策略绕过回退纪律。
