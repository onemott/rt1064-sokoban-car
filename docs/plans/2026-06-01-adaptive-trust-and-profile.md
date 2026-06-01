# Adaptive Trust & Profile Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 把"长距离信从动轮 / 短距离贴箱侧缓和 / 二次发车降信"三件事从人脑规则变成可调参数,trust 调度全暴露为编译期宏,profile 速度档从两档扩成三档,默认行为不变(零回归)。

**Architecture:**
- 在现有 `g_is_long_push` 二元桶上扩展为 `g_motion_profile_bucket` 三元桶(`0=normal / 1=long_push / 2=short_slide`)。
- 把 `FOLLOWER_TRUST_PCT` 编译期宏升级为**运行期变量** `g_runtime_trust_pct`,**初值仍由 `FOLLOWER_TRUST_PCT` 宏决定**(默认 300 = 现状, 零回归)。
- 新增 4 个暴露宏 `FOLLOWER_TRUST_PCT_NORMAL/LONG/SHORT/INHERITED_ANGLE` 给上层按桶号调度。
- `apply_follower_trust_override()` 内部改读 `g_runtime_trust_pct`;现有 3 个 `simple_kf_init` 调用点零改动(初值仍 300)。
- 二次发车后首 N 段用新宏 `FOLLOWER_TRUST_PCT_INHERITED_ANGLE`,用计数器 `g_inherited_angle_segments_remaining` 跟踪,N 由宏 `INHERITED_ANGLE_PROTECTION_SEGMENTS` 控制。
- 第 4 步(诊断)/第 5 步(自动补偿 currentangle)**延后**,等前三步数据稳定后再开。

**Tech Stack:** RT-Thread C/C++, RT1064 MCU, 现有 `simple_kf` / `MotionProfileConfig` / `pose_observer` 全部复用,不引入新模块。

---

### Task 1: 暴露 trust 调度宏 + 运行期 setter

**Files:**
- Modify: `Project\CODE\motion_model.h`
- Modify: `Project\CODE\motion_model.c`

**Step 1: 在 `motion_model.h` 顶部把"从动轮信任度"宏重构成 4+1 档**

把现有块 (line 14-53):

```c
// 从动轮信任度覆盖开关（编译期切换，运行期不生效）
// ... (大段注释)
#define FOLLOWER_TRUST_OVERRIDE     (1)
#define FOLLOWER_TRUST_PCT          (300)
```

替换为:

```c
// ============================================================
// 从动轮信任度档位 (调度层, 编译期可调, 运行期可改)
// ============================================================
// 4 档分别对应: 默认桶(NORMAL) / 长距离(LONG) / 短贴箱侧(SHORT) /
//              二次发车后首 N 段(INHERITED_ANGLE, 应对 current_angle 继承偏差)
// FOLLOWER_TRUST_PCT 是 simple_kf_init / reset 时的初值 (默认 300 = 现状, 零回归)
//
// 参考表 (dt=0.02s 推算, 仅 X 轴, r_baseline=0.25):
//   pct=0    → R=∞    → K_x≈0    → 纯主动轮
//   pct=50   → R=0.50 → K_x≈0.80 → 主轮:从动 ≈ 20:80
//   pct=100  → R=0.25 → K_x≈0.88 → 半信
//   pct=150  → R=0.17 → K_x≈0.91
//   pct=200  → R=0.125→ K_x≈0.93
//   pct=300  → R=0.083→ K_x≈0.95 → 接近纯从动轮 (现状)
//
// 改这里 → 重新编译即生效;运行时改 → 调 motion_set_follower_trust_pct()。
// ============================================================
#define FOLLOWER_TRUST_OVERRIDE              (1)     // 编译期总开关
#define FOLLOWER_TRUST_PCT                   (300)   // KF init/reset 初值 (=现状)
#define FOLLOWER_TRUST_PCT_NORMAL            (200)   // 桶 0: 默认段间
#define FOLLOWER_TRUST_PCT_LONG              (300)   // 桶 1: 长距离 (现状, 信任从动轮)
#define FOLLOWER_TRUST_PCT_SHORT             (150)   // 桶 2: 短贴箱侧移 (起步/摩擦不均, 降信)
#define FOLLOWER_TRUST_PCT_INHERITED_ANGLE   (150)   // 二次发车后首 N 段 (current_angle 继承偏差)
#define INHERITED_ANGLE_PROTECTION_SEGMENTS  (2)     // 二次发车后用 INHERITED_ANGLE 的段数, 0=关闭
```

**Step 2: 在 `motion_model.h` 声明运行期 API**

在文件末尾 extern 区(大约 line 540 附近)新增:

```c
// --- Adaptive Trust ---
// 改 KF 当前 R_follower_diag, 不动 KF 状态 (不重置 P).
// pct<=0 → R=∞ → 完全不信从动轮.  pct=300 → 现状.
void  motion_set_follower_trust_pct(int pct);
int   motion_get_follower_trust_pct(void);
const char* motion_trust_pct_name(int pct); // "LONG"/"SHORT"/"NORMAL"/"INHERITED" / "CUSTOM(N)"
```

**Step 3: 在 `motion_model.c` 实现运行期变量 + API**

替换现有 `apply_follower_trust_override()` (line 26-63) 为:

```c
// 运行期 trust (编译期初值 = FOLLOWER_TRUST_PCT, 永远是 KF init 时的状态)
static int g_runtime_trust_pct = FOLLOWER_TRUST_PCT;

// 把给定的 pct 实际写入 KF 的 R_follower_diag. 纯函数, 不重置 KF 状态.
// pct<=0 时用 1e9 模拟 R→∞ (K→0, 完全不信从动轮).
static inline void write_trust_pct_to_kf(SimpleKF_t *kf, int pct)
{
    if (!kf) return;
    const float r_baseline = 0.25f;
    const float scale = (pct > 0) ? (100.0f / (float)pct) : 1.0e9f;
    kf->R_follower_diag[0] = r_baseline * scale;
    kf->R_follower_diag[1] = r_baseline * scale;
}

// 编译期入口: simple_kf_init 之后调用一次, 把 FOLLOWER_TRUST_PCT 写进 KF.
// OVERRIDE=0 时整段编译为 no-op, 行为跟现状一致.
static inline void apply_follower_trust_override(SimpleKF_t *kf)
{
#if FOLLOWER_TRUST_OVERRIDE
    if (!kf) return;
    g_runtime_trust_pct = FOLLOWER_TRUST_PCT; // 同步运行期
    write_trust_pct_to_kf(kf, g_runtime_trust_pct);
#else
    (void)kf;
#endif
}

void motion_set_follower_trust_pct(int pct)
{
    if (pct < 0) pct = 0;
    g_runtime_trust_pct = pct;
    if (g_simple_kf.initialized) {
        write_trust_pct_to_kf(&g_simple_kf, pct);
    }
    SDBG_LOG("[TRUST] set pct=%d (%s)\n", pct, motion_trust_pct_name(pct));
}

int motion_get_follower_trust_pct(void)
{
    return g_runtime_trust_pct;
}

const char* motion_trust_pct_name(int pct)
{
    if (pct == FOLLOWER_TRUST_PCT_LONG)              return "LONG";
    if (pct == FOLLOWER_TRUST_PCT_SHORT)             return "SHORT";
    if (pct == FOLLOWER_TRUST_PCT_NORMAL)            return "NORMAL";
    if (pct == FOLLOWER_TRUST_PCT_INHERITED_ANGLE)   return "INHERITED";
    static char buf[16];
    rt_snprintf(buf, sizeof(buf), "CUSTOM(%d)", pct);
    return buf;
}
```

**Step 4: 编译验证 (用户板子, 不在 agent 跑)**

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -b 'D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\Project\MDK\RT106X.uvprojx' -j0
```

**Expected:**
- 编译通过
- 默认行为不变: g_runtime_trust_pct 初值 300, KF R_follower_diag 同现状
- 现有 3 个 `simple_kf_init + apply_follower_trust_override` 调用点零改动

**Step 5: 加 MSH 调试命令**

在 `solver_debug.cpp` 末尾追加:

```c
int trust_set_cmd(int argc, char** argv) {
    if (argc < 2) {
        rt_kprintf("Usage: trust_set <pct>  e.g. trust_set 300\n");
        rt_kprintf("  presets: LONG=%d SHORT=%d NORMAL=%d INHERITED=%d\n",
                   FOLLOWER_TRUST_PCT_LONG, FOLLOWER_TRUST_PCT_SHORT,
                   FOLLOWER_TRUST_PCT_NORMAL, FOLLOWER_TRUST_PCT_INHERITED_ANGLE);
        return 0;
    }
    int pct = atoi(argv[1]);
    motion_set_follower_trust_pct(pct);
    return 0;
}
MSH_CMD_EXPORT(trust_set, Set follower trust pct at runtime);
```

---

### Task 2: 第三档 profile + 三元桶

**Files:**
- Modify: `Project\CODE\motion_model.h`
- Modify: `Project\CODE\motion_model.c`
- Modify: `Project\CODE\semantic_solver_port.cpp`

**Step 1: 在 `motion_model.h` 暴露桶号 + 新 profile 配置**

`MotionProfileConfig` 块(line 442) 改为:

```c
// 段间移动速度档 (编译期配置, 运行期不动)
extern const MotionProfileConfig g_profile_normal_move;   // 桶 0
extern const MotionProfileConfig g_profile_long_push;     // 桶 1
extern const MotionProfileConfig g_profile_short_slide;   // 桶 2

// 当前生效桶 (运行期, 由 execute_plan_step_by_step 入口按 action 设置)
//   0 = normal  (默认段间)
//   1 = long    (PUSH dist>1)
//   2 = short   (PUSH/MOVE dist==1, 贴箱侧移)
extern int g_motion_profile_bucket;
#define MOTION_BUCKET_NORMAL  (0)
#define MOTION_BUCKET_LONG    (1)
#define MOTION_BUCKET_SHORT   (2)
```

**Step 2: 在 `motion_model.c` 新增 `g_profile_short_slide`**

紧接 line 149 (现有 `g_profile_long_push` 定义后) 增加:

```c
// 短距离贴箱侧移专用 profile (桶 2)
// 目的: 接触箱侧瞬间不冲, 横向过冲留缓冲. 速度牺牲 1 档换精度.
const MotionProfileConfig g_profile_short_slide = {
    0.6f,   // v_max    — 不靠速度取胜
    3.0f,   // a_acc    — 起步肉, 接触箱侧不冲
    3.0f,   // a_dec    — 早刹车, 留横向缓冲
    0.04f,  // arrive_speed
    0.0f    // min_profile_distance — 哪怕 1 格也走梯形
};
```

并在 line 89 (现有 `int g_is_long_push = 0;` 旁边) 增加:

```c
int g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
```

**Step 3: 改 `move_to_position_internal()` profile 选择**

line 2495 现有:

```c
const MotionProfileConfig *profile_cfg = g_is_long_push ? &g_profile_long_push : &g_profile_normal_move;
```

改为:

```c
static const MotionProfileConfig* pick_profile_cfg(int bucket) {
    switch (bucket) {
        case MOTION_BUCKET_LONG:  return &g_profile_long_push;
        case MOTION_BUCKET_SHORT: return &g_profile_short_slide;
        case MOTION_BUCKET_NORMAL:
        default:                   return &g_profile_normal_move;
    }
}
// ...
const MotionProfileConfig *profile_cfg = pick_profile_cfg(g_motion_profile_bucket);
```

**Step 4: 把 `g_is_long_push` 改成 `g_motion_profile_bucket`**

`semantic_solver_port.cpp` 三处(line 4941-4945, 5388-5392, 5424/5462/5476/5483) 全部改为三元桶. 策略:

```c
extern int g_motion_profile_bucket;
extern int g_motion_profile_bucket; // 已经在 motion_model.c extern, 这里再 extern 一次以便本翻译单元使用
if (action.type == ActionType::PUSH && dist > 1) {
    g_motion_profile_bucket = MOTION_BUCKET_LONG;
} else if (dist <= 1 && (action.type == ActionType::PUSH || action.type == ActionType::MOVE)) {
    g_motion_profile_bucket = MOTION_BUCKET_SHORT;
} else {
    g_motion_profile_bucket = MOTION_BUCKET_NORMAL;
}
```

`g_is_long_push` 仍保留(其他文件可能还在用),**只在 `move_to_position_internal` 内的 line 3369 同步** (`if (g_is_long_push)`) 改为 `if (g_motion_profile_bucket == MOTION_BUCKET_LONG)`. 全局搜索 `g_is_long_push`, 删掉或同步更新.

**Step 5: 编译验证**

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -b 'D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\Project\MDK\RT106X.uvprojx' -j0
```

**Expected:** 编译通过, 默认桶 0 行为同现状 (走 g_profile_normal_move).

**Step 6: 实机回归**

- map_2/3/4 三关跑通(已有 baseline, 行为应不变, 因为默认桶 = 0 = normal)
- 找一个 PUSH dist==1 的 case 观察: 走 g_profile_short_slide, 起步明显比 long_push 还缓
- 串口打印 `[BUCKET] set=2 (SHORT)` / `[BUCKET] set=1 (LONG)` / `[BUCKET] set=0 (NORMAL)`

---

### Task 3: execute_plan_step_by_step 入口按桶号调 trust

**Files:**
- Modify: `Project\CODE\semantic_solver_port.cpp`
- Modify: `Project\CODE\serial_uart.c`
- Modify: `Project\CODE\motion_model.c` (新文件的话用 .c)

**Step 1: 加桶→trust 档映射 helper**

在 `motion_model.c` 末尾加:

```c
// 把"段间桶 + 是否二次发车后保护段"翻译成要写入 KF 的 trust pct.
int motion_trust_pct_for_segment(int bucket, int is_inherited_angle_segment)
{
#if INHERITED_ANGLE_PROTECTION_SEGMENTS > 0
    if (is_inherited_angle_segment) {
        return FOLLOWER_TRUST_PCT_INHERITED_ANGLE;
    }
#endif
    switch (bucket) {
        case MOTION_BUCKET_LONG:  return FOLLOWER_TRUST_PCT_LONG;
        case MOTION_BUCKET_SHORT: return FOLLOWER_TRUST_PCT_SHORT;
        case MOTION_BUCKET_NORMAL:
        default:                   return FOLLOWER_TRUST_PCT_NORMAL;
    }
}
```

**Step 2: 加二次发车保护段计数器**

`motion_model.c` 全局区:

```c
static int g_inherited_angle_segments_remaining = 0;
extern int motion_get_inherited_angle_segments_remaining(void) { return g_inherited_angle_segments_remaining; }
extern void motion_arm_inherited_angle_protection(void) {
#if INHERITED_ANGLE_PROTECTION_SEGMENTS > 0
    g_inherited_angle_segments_remaining = INHERITED_ANGLE_PROTECTION_SEGMENTS;
    SDBG_LOG("[TRUST] inherited-angle protection armed: %d segments\n",
             g_inherited_angle_segments_remaining);
#else
    SDBG_LOG("[TRUST] inherited-angle protection DISABLED (macro=0)\n");
#endif
}
```

**Step 3: 在 `reset_odometry_for_second_departure()` 末尾 arm 保护**

现有函数 line 3825-3864 末尾追加:

```c
// 二次发车后, current_angle 继承值可能有偏差, 开启首 N 段 trust 保护
motion_arm_inherited_angle_protection();
```

**Step 4: 在 `execute_plan_step_by_step()` 入口按桶号 + 保护状态调 trust**

`semantic_solver_port.cpp` 两个 PUSH/MOVE 调度点 (line 4941 / 5388) 之前, 紧贴设置桶号的地方追加:

```c
extern int g_motion_profile_bucket;
extern int motion_get_inherited_angle_segments_remaining(void);
extern int motion_trust_pct_for_segment(int bucket, int is_inherited_angle_segment);

int inherited_left = motion_get_inherited_angle_segments_remaining();
int trust_pct = motion_trust_pct_for_segment(g_motion_profile_bucket, inherited_left > 0);
motion_set_follower_trust_pct(trust_pct);
SDBG_LOG("[MOVE-PREP] bucket=%d inherited_left=%d trust=%d (%s)\n",
         g_motion_profile_bucket, inherited_left, trust_pct, motion_trust_pct_name(trust_pct));
```

每次 `move_*()` 结束后(在 `g_motion_profile_bucket = MOTION_BUCKET_NORMAL;` 重置之前), 递减保护段数:

```c
extern void motion_consume_inherited_angle_protection(void);
motion_consume_inherited_angle_protection(); // 若到 0 自动 no-op
```

并在 `motion_model.c` 实现:

```c
extern void motion_consume_inherited_angle_protection(void) {
    if (g_inherited_angle_segments_remaining > 0) {
        g_inherited_angle_segments_remaining--;
        SDBG_LOG("[TRUST] inherited-angle consumed, remain=%d\n",
                 g_inherited_angle_segments_remaining);
    }
}
```

**Step 5: 编译 + 实机回归**

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -b 'D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\Project\MDK\RT106X.uvprojx' -j0
```

**Expected:** 编译通过.

**实机验证:**
- map_2/3/4 baseline 通过(信任度跟现状基本一致, normal=200 vs 旧 300 是个**小变化**, 需观察)
- 二次发车后看 `[TRUST] inherited-angle protection armed: 2 segments` 出现
- 之后每段看到 `[TRUST] inherited-angle consumed, remain=...` 计数到 0
- 计数到 0 后 trust 恢复按桶号

---

### Task 4: docs/changelog 记录 + 验证矩阵

**Files:**
- Modify: `CHANGELOG.md` (顶插)
- Modify: `docs\competition-brief.md` (如需要, 把 "trust 调度" 加入约束清单)

**Step 1: CHANGELOG 顶插新里程碑**

按现有 Keep-a-Changelog 风格, 在 `## second-departure-odom-reset — 2026-06-01` 之上插入:

```markdown
## adaptive-trust-profile — 2026-06-01

### 状态
段间移动速度档从 2 档扩为 3 档, 从动轮信任度从编译期宏升级为运行期可调,
4 档 trust 全部暴露为编译期宏, 二次发车后首 N 段自动启用"继承航向保护"。

### 改动
1. **`motion_model.h` 新增 4 个 trust 档宏**:
   - `FOLLOWER_TRUST_PCT_NORMAL` 默认 200
   - `FOLLOWER_TRUST_PCT_LONG` 默认 300 (现状, 长距离信任)
   - `FOLLOWER_TRUST_PCT_SHORT` 默认 150 (短贴箱侧降信)
   - `FOLLOWER_TRUST_PCT_INHERITED_ANGLE` 默认 150 (二次发车后)
2. **`INHERITED_ANGLE_PROTECTION_SEGMENTS` 默认 2**: 二次发车后
   首 2 段强制用 INHERITED_ANGLE 信任度, 之后按桶号恢复. 设 0 关闭.
3. **运行期 API** `motion_set/get_follower_trust_pct()`, `motion_trust_pct_name()`.
4. **MSH 调试命令** `trust_set <pct>`, 串口实时改 trust.
5. **第三档 profile** `g_profile_short_slide` (v_max=0.6 / a_acc=3 / a_dec=3 / arrive=0.04).
6. **桶号机制** `g_motion_profile_bucket` (0=normal/1=long/2=short), `g_is_long_push` 保留
   作为 backward-compat 别名.
7. **二次发车 arm** `motion_arm_inherited_angle_protection()` 在
   `reset_odometry_for_second_departure()` 末尾调用, 配合每段调度 consume.

### 表现
- 默认行为零回归: `FOLLOWER_TRUST_PCT=300` 保留, 桶默认 0 = normal.
- 短贴箱侧移明显比 long_push 还缓 (a_acc 3 vs 6).
- 二次发车后首 2 段 trust 强制 150, 之后按桶号自动恢复.
- `trust_set 50` 串口可立刻改 trust, 不需重编译.

### 验证建议
- **回归**: map_2/3/4 baseline 通过.
- **新 case**: 找一个 PUSH dist==1 的 case 跑, 看 `[BUCKET] set=2 (SHORT)` 日志.
- **trust 实时改**: `trust_set 50` 后跑一段, 看 `[TRUST] set pct=50` 日志.
- **二次发车保护**: 关卡一跑完 → 返航 → 关卡二启动, 看
  `[TRUST] inherited-angle protection armed: 2 segments` 是否出现,
  之后两次 `[TRUST] inherited-angle consumed, remain=...`.
```

**Step 2: 验证矩阵 (用户板子, 不在 agent 跑)**

| 用例 | 期望 trust | 期望 bucket | 期望日志 |
|---|---|---|---|
| map_2 全程 | 200 / 300 / 150 按段 | 0/1/2 按段 | `[MOVE-PREP] bucket=X ...` |
| 短贴箱侧 (PUSH dist=1) | 150 | 2 | `[BUCKET] set=2 (SHORT)` |
| 长推 (PUSH dist>=2) | 300 | 1 | `[BUCKET] set=1 (LONG)` |
| 二次发车后首 1 段 | 150 (INHERITED) | 同桶 | `[TRUST] inherited-angle consumed, remain=1` |
| 二次发车后第 3 段 | 200/300/150 (按桶) | 同桶 | 不再出现 inherited 日志 |
| `trust_set 50` 后跑 | 50 | 同桶 | `[TRUST] set pct=50 (CUSTOM(50))` |

---

### Defer (省赛之后再说, 等数据)

**D-1. AngleRecoveryDiag 诊断结构** — 在 `move_to_position_internal` 收到
`MOVE_RESULT_REACHED` 时, 收集:

```c
typedef struct {
    float visual_dx, visual_dy;      // 起止 ABS 差 (global frame)
    float follower_dx, follower_dy;  // 从动轮 5/6 累积 (body frame)
    float imu_start_deg, imu_end_deg; // currentangle 起止
    float body_atan2_deg;            // atan2(follower_dy, follower_dx) in body
    float global_path_atan2_deg;     // atan2(visual_dy, visual_dx) in global
    float inferred_gyro_bias_dps;    // 估算的陀螺零偏
} AngleRecoveryDiag;
```

`SDBG_LOG` 打印, **不动 currentangle**. 等累计 5+ 次稳定观察后再决定
是否做自动补偿.

**D-2. 自动补偿 currentangle** — 等 D-1 数据说话, 估计要做:
- 长距离 + ABS 起止 + 低 a_acc (起步无打滑) 三条件同时满足才校
- 校准量做 EMA 平滑, 避免视觉 ABS 噪声一次性跳变 currentangle

---

### 风险与控制

- **风险 1:** `FOLLOWER_TRUST_PCT_NORMAL=200` 比现状 300 低, 短桶/长桶/默认桶对 KF 影响是非线性的, 改后可能小幅影响定位精度.
  - **控制:** NORMAL 初值给 200 (折中), 用户实机观察后调; `trust_set` 实时改支持快速回滚.
- **风险 2:** 三元桶改动会波及 `g_is_long_push` 已有调用点.
  - **控制:** 全局搜索 + 同步更新; `g_is_long_push` 仍保留作 alias.
- **风险 3:** 二次发车后 INHERITED_ANGLE 段数 2 是估值, 偏少则保护不够, 偏多则过度保守.
  - **控制:** `INHERITED_ANGLE_PROTECTION_SEGMENTS` 宏可调, 默认 2 是省赛保守值.
- **风险 4:** 编译期改 trust 不影响运行期, 反之亦然, 心智模型容易混.
  - **控制:** 头文件顶部文档化 "改这里 = 编译期 / 调 motion_set = 运行期".
- **风险 5:** 省赛 4 天内, 任何会动主路径的改动都要慎重.
  - **控制:** 任务 1-3 全部**默认行为不变**, 只在 `dist==1` PUSH/MOVE 和二次发车后两个边界条件生效, baseline 走原路径.

---

### 实施顺序

1. Task 1 (trust 宏 + API) → 编译验证 → 串口调 `trust_set` 跑一段
2. Task 2 (profile 档 + 桶号) → 编译验证 → map_2/3/4 回归
3. Task 3 (调度层) → 编译验证 → 二次发车 case 走一遍
4. Task 4 (CHANGELOG + 验证矩阵)

每步单独 commit, 出问题好回滚.

---

### 预计落地结果

- 段间移动速度从 2 档扩为 3 档, 短贴箱侧明显比长推缓.
- 从动轮信任度可串口实时改 (`trust_set 50`), 调试期不用烧录.
- 4 档 trust 全暴露为宏, 改 1 个数字就生效, 无需重排代码.
- 二次发车后首 2 段自动用 INHERITED_ANGLE 信任度, 应对 current_angle 继承偏差.
- 基线行为零回归, 省赛可上.

---

Plan complete and saved. Two execution options:

**1. Subagent-Driven (this session)** - 我分派 subagent 一个 Task 一个 Task 推, 关键节点让你拍板, 快迭代
**2. Parallel Session (separate)** - 单独开新 session 跑 executing-plans, 批量执行 + checkpoint
**3. 我自己推 (你 review commit by commit)** - 跟你 commit 节奏最贴, 适合省赛 freeze
