# 车体方向航向不变性与 Correction 物理选档实施计划

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 保证同一物理车体 FWD/BACK/LEFT/RIGHT 在 `theta`、`theta+180` 和任意 `theta+360*k` 下走相同方向档、偏置、correction 和控制初态，同时把 BODY correction 从 legacy 反号选档迁移为真实物理车体方向选档。

**Architecture:** 保留连续积分的 raw `current_angle` 供 IMU、HOLD 和 TURN 使用，新增只供二维坐标变换消费的 canonical frame heading；受本问题影响的 OMNI body-to-world 与正式 world-to-body 进入共享 planar API，solver 方向投影只共享 finite/canonical 航向入口并保留原 grid/virtual 公式。OMNI 仍通过 `move_to_position_continuous()` 复用正式运动链。第二批在麦轮 choke point 内显式建立 physical body 适配，并用一拍方向流水让控制除法与里程计乘法消费同一物理方向 selection。

**Tech Stack:** RT1064、RT-Thread、ARMCLANG V6.24、Keil MDK、C/C++、四主动轮麦轮运动学、IMU2-only 航向、PoseObserver。

---

## 0. 已确认约束与等价边界

1. 默认实板刷 `nor_sdram_zf_dtcm_v6_duct`，编译器传入 `MOTION_PARAMETER_VARIANT=1`；参数变体仍由固件编译期固定，KEY2 只控制涵道硬件。
2. 不修改任何 `*_CORRECTION`、`*_BIAS_DEG`、PID、profile、FF/CC、MAX、deadband、距离或涵道 PWM 数值。
3. 不全局 wrap `current_angle`。raw 航向继续连续积分，避免破坏 TURN/HOLD 和调试可观测性。
4. frame heading 与 shortest-error 的边界语义分开：
   - frame heading 保留 `-180` 与 `+180`，用于坐标矩阵；
   - PID shortest error 保留当前 `(-180,+180]` 行为。
5. 第一批的等价域是：raw heading 已在 `[-180,+180]`、相同 pose、相同控制器状态。该域内坐标变换必须沿用现有 `my_sin/my_cos` 和运算顺序。
6. raw heading 越界、首次航向未武装、旧 HOLD/PID 状态残留属于故障域；修复后必须改变，不能声称保持旧错误输出。
7. 第二批 correction 迁移必然改变轮目标幅值。当前 DUCT 下预期变化约为 FWD `+0.343%`、BACK `-0.342%`、LEFT `-2.715%`、RIGHT `+2.790%`；这是物理选档修复，不是参数调整。
8. Agent 不烧录、不运行车上脚本或仿真。构建、map、对象/反汇编和静态检查由 Agent 完成；实车矩阵由用户完成。

## 1. 目标不变量

```text
raw heading       = current_angle (continuous, IMU/PID/TURN only)
physical heading  = wrap_frame(raw), body/global geometry only
virtual heading   = wrap_frame(physical + board_offset), solver direction only
```

对于任意 body 向量 `b` 和整数 `k`：

```text
body_to_global(b, theta + 360*k) == body_to_global(b, theta)
global_to_body(body_to_global(b, theta), theta) == b
```

对于 `theta` 与 `theta+180`：

```text
世界目标向量互为相反数
最终 body 命令相同
g_speed_pid_direction 相同
bias selection 相同
correction selection 相同
四轮目标相同（相同控制器初态）
```

---

### Task 1: 归档当前基线并加入结构总开关

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`
- Create: `docs/实验日志/20260715/body-heading-correction-invariance/README.md`

**Step 1: 记录工作区和宏真值**

Run:

```powershell
git status --porcelain=v2 --branch
rg -n "MOTION_PARAMETER_VARIANT|IMU_GYRO_SOURCE|OMNI_DIRECTION_EXPERIMENT_ENABLED|BODY_STRAIGHT_BIAS_CORRECTION_ENABLED|DUCT_BODY_.*CORRECTION" Project/CODE Project/MDK/RT106X.uvprojx
```

Expected: 分支干净；最终源为 IMU2-only、BODY bias=1、OMNI=1；DUCT target 含 `MOTION_PARAMETER_VARIANT=1`。

**Step 2: 构建未修改 DUCT 基线**

Run:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -j0 -r 'Project\MDK\RT106X.uvprojx' -t 'nor_sdram_zf_dtcm_v6_duct' -o "$env:TEMP\body-heading-baseline-duct.log"
```

Expected: log 最终为 `0 Error(s), 0 Warning(s)`；记录 Program Size、AXF/map/`motion_model.o`/`speed_control.o` SHA-256。

**Step 3: 增加两个结构开关**

```c
#define MOTION_HEADING_FRAME_FIX_ENABLED          (1)
#define BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED (1)
```

要求：唯一真源位于 `project_compile_switches.h`。第一开关只控制第一批航向/OMNI修复；第二开关只控制 correction 物理选档与其流水。

**Step 4: 记录 OFF 契约**

在实验 README 中声明：两个新开关均为 0 时，现有坐标调用、BODY correction 语句、状态和调用顺序原样编译；不得依赖优化器消除新结构。

**Step 5: 验证并提交**

Run:

```powershell
git -c core.whitespace=cr-at-eol diff --check
git add Project/CODE/project_compile_switches.h docs/实验日志/20260715/body-heading-correction-invariance/README.md
git commit -F $env:TEMP\body-heading-task1-commit.txt
```

Commit: `chore(motion): 增加航向与物理 correction 结构开关`

---

### Task 2: 建立 canonical frame heading 与共享坐标变换

**Files:**
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/motion_model.c`
- Modify: `Project/USER/src/main.c`

**Step 1: 区分 frame wrap 与 PID shortest error**

在 `motion_model.c` 建立：

```c
float motion_heading_wrap_frame_deg(float angle_deg);
```

契约：

```text
NaN/Inf -> 原样返回，由调用方拒绝
[-180,+180] -> 直接原样返回，不执行 fmodf
>+180 / <-180 -> 以 360 度周期 wrap 到 frame 域
```

保留 `motion_angle_normalize_deg()` 现有 shortest-error 分支点，不与 frame helper 合并。

**Step 2: 建共享 frame trig 与 physical 正反变换**

先建立只负责 canonical heading 和同一组正余弦的内部 helper：

```c
int motion_frame_trig_make(float raw_heading_deg, float *sin_heading, float *cos_heading);
```

所有航向几何调用先经过该 helper，但不同坐标语义仍保留各自明确的矩阵，不能把
Solver grid/virtual 投影直接当成 physical global/body 投影。

```c
int motion_body_to_global_planar(float body_fwd, float body_left,
                                 float raw_heading_deg,
                                 float *global_x, float *global_y);
int motion_global_to_body_planar(float global_x, float global_y,
                                 float raw_heading_deg,
                                 float *body_fwd, float *body_left);
```

两者通过 `motion_frame_trig_make()` 取得 canonical frame heading，并沿用当前
`my_sin/my_cos`。非有限输入返回 0，并把调用方要求的输出初始化为 0；正常返回 1。

矩阵保持当前物理约定：

```text
global_x = fwd*sin(theta) + left*cos(theta)
global_y = fwd*cos(theta) - left*sin(theta)

fwd  = global_x*sin(theta) + global_y*cos(theta)
left = global_x*cos(theta) - global_y*sin(theta)
```

**Step 3: 按各自坐标契约替换三处航向调用**

1. `motion_project_dxdy_to_body()`：改为返回成功/失败；先 canonicalize physical
   `current_angle`，再派生 virtual heading=`physical+g_target_board_offset_deg`，但保留现有
   grid/virtual 公式与符号逐项不动：

   ```text
   v_fwd  = dy*sin(alpha_virtual) - dx*cos(alpha_virtual)
   v_left = dy*cos(alpha_virtual) + dx*sin(alpha_virtual)
   ```

   为保持健康域逐位等价，先只 canonicalize raw physical heading：raw 已在
   `[-180,+180]` 时原样返回，然后仍按旧顺序计算
   `alpha_virtual=physical+g_target_board_offset_deg`，并把这个 `0..360` 范围的 virtual
   角直接送入现有 `my_sin/my_cos`；不得对 virtual heading 再做 frame wrap。例如 raw=90
   时必须继续以 270 度进入旧三角路径，不能改成 -90 度。只有 raw physical 越界时，
   `physical=wrap_frame(raw)` 才有意改变 virtual 输入。

   它不能把 `(dx,dy)` 直接喂 physical `motion_global_to_body_planar()`。失败时输出归零，
   方向 helper 返回确定的 FORWARD 兜底；
   实际位置动作还必须由 pose heading 有限值守卫拒绝，不能带该兜底启动。
2. `global_to_robot_vel()`：改为返回成功/失败并调用 physical global-to-body helper；其
   legacy 正负号不改。位置环失败时设置确定的 ABORTED 结果、清零命令并退出；PWA 镜像
   失败时保持零输出；其他调用点逐个处理返回值。
3. OMNI body-to-world 目标：不再在 `main.c` 手写 `my_sin/my_cos`。

`move_to_position_internal()` 的入口与循环都增加 `pose->theta_deg` 有限值检查，防止
方向 helper 的确定兜底掩盖失效航向。

PoseObserver 的 `observer_integrate_xy()` 继续使用现有 `sinf/cosf`，第一批不扩大正常路径浮点变化。

**Step 4: 增加 OMNI 单快照准备与正式链包装 API**

在 `OMNI_DIRECTION_EXPERIMENT_ENABLED` 编译边界内增加：

```c
typedef struct {
    float start_x_cm;
    float start_y_cm;
    float target_x_cm;
    float target_y_cm;
    float raw_heading_deg;
    float frame_heading_deg;
} MotionBodyOffsetTrace;

int motion_body_offset_prepare(float body_fwd_cm,
                               float body_left_cm,
                               MotionBodyOffsetTrace *trace);
MoveResult move_by_body_offset_continuous(const MotionBodyOffsetTrace *trace);
```

`motion_body_offset_prepare()` 是唯一快照点：在一个临界区内复制 pose x/y 与 raw heading，
以 canonical frame heading 生成世界目标并填满 trace。随后 HOLD setpoint、日志和 move wrapper
都只消费该 trace；`move_by_body_offset_continuous()` 不得再次读取 pose/current_angle，只把
trace 中的目标原样交给 `move_to_position_continuous()`。不得新建第二套位置控制器。

prepare 发现 pose/raw/frame 非有限或无效时返回 0；main 进入统一 cleanup，不开启 HOLD、
不下发移动命令。

**Step 5: 静态验证健康域与周期域**

源码/人工矩阵覆盖：

```text
heading = -180,-135,-90,-45,0,45,90,135,180
body = FWD,BACK,LEFT,RIGHT,四个斜向
periodic = -720,-540,-360,-270,270,360,540,720
```

健康域要求运算顺序、方向档和参数调用点不变；周期域要求不再把 `-270/-360` 送入错误三角近似区。

**Step 6: 构建并提交**

Build DUCT，要求 `0 Error(s), 0 Warning(s)`。

Commit: `fix(motion): 统一航向坐标帧与车体位移变换`

---

### Task 3: 使 OMNI 航向与控制器初态成为显式事务

**Files:**
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/motion_model.c`
- Modify: `Project/CODE/speed_control.h`
- Modify: `Project/CODE/speed_control.c`
- Modify: `Project/USER/src/main.c`

**Step 1: OMNI 固件在 IMU ready 后武装航向**

在 IMU 初始化完成、全局中断开启前，仅当 `OMNI_DIRECTION_EXPERIMENT_ENABLED=1` 且当前
编译航向源 ready：

```text
current_angle_start_flag = 1
SysAnglePID_flag = 0
SysAnglePID_out = 0
```

新增 `motion_heading_source_ready()`，IMU1-only 检查 `g_imu1_alive`、IMU2-only 检查
`g_imu2_alive`、FUSION 接受任一存活源。若 source 未 ready，则保持未武装；OMNI KEY5
必须拒绝本次动作，不能把有限的默认 `0` 当成有效航向。

不修改全局 `flag=0` 的历史“回写默认航向”语义，避免影响正式 KEY5/校准调用点。

**Step 2: 为 HOLD PID 增加显式状态所有权**

仅在 `MOTION_HEADING_FRAME_FIX_ENABLED=1` 时，把 `SysAnglePID_Control()` 内的函数静态
HOLD/TURN PID 移为 `motion_model.c` 私有模块状态，保持首次 lazy init 行为并提供 reset API。
开关为 0 时，`#else` 必须完整保留现有函数内 static PID、初始化标志和控制流程，不能让
模块状态、reset 符号或布局进入 OFF 产物。

新增：

```c
int motion_angle_hold_capture_and_reset(float raw_heading_deg);
void motion_angle_hold_release_for_manual_rotation(void);
```

capture API 在短临界区内：

1. 重置 HOLD PID 的 Integral/Last_Error/Out；
2. `AngleSetpoint=raw_heading_deg`；
3. 模式设为 HOLD；
4. `SysAnglePID_out=0`；
5. `SysAnglePID_flag=1`。

release API 只清 `SysAnglePID_flag/SysAnglePID_out`，保持 raw 航向积分开启。

**Step 3: 增加仅静止可调用的四轮 PID 实验复位**

```c
int speed_pid_reset_direction_at_rest(int direction);
```

调用条件：四轮 Target 为 0、`last_body_vx/vy/omega` 为 0、四轮反馈均在现有 `WHEEL_PID_AUTOZERO_DEADBAND_PULSE` 内。临界区内二次确认后：

- 用所选方向当前参数重新 `PID_Incremental_Init()` 四轮；
- 清 `s_prev_speed_target`、`s_speed_applied_pwm`、autozero dwell、static-FF HOLD latch；
- 将已应用方向同步为本次 direction；
- 在同一临界区把 LF/RF/LB/RB 四路硬件 PWM 立即写 0，不能等下一拍才落地；
- 不清编码器累计位置，不开启全局 autozero，不影响正式段间 bumpless 路径。

条件不满足返回失败，OMNI 本次拒绝启动。

**Step 4: 重排 OMNI begin/end**

Begin 统一顺序：

```text
消费并清方向 latch
设置 bucket / g_speed_pid_direction
确认并复位静止轮速 PID
唯一一次 prepare：原子捕获 raw/frame heading 与 pose，并生成世界目标 trace
以 trace.raw_heading 重置并开启当前 HOLD
以同一 trace 记录诊断
wrapper 只消费 trace.target 并调用正式 move_to_position_continuous
```

End 统一顺序：

```text
停止 joystick/manual 命令
恢复 bucket 和方向 global
清 preview/cancel 状态
关闭 HOLD 输出并清 SysAnglePID_out
保持 current_angle_start_flag=1
```

**Step 5: 4 项提交核对**

- [ ] 决策块数值：BACK/FWD/LEFT/RIGHT 仍是 `(-1,0)/(+1,0)/(0,+1)/(0,-1)`。
- [ ] helper 选档：方向/profile 仍按物理方向，virtual board offset 不进入 correction/bias。
- [ ] global 残留：`g_depart_direction` 读后清零；HOLD/PID 实验状态在统一 cleanup 释放。
- [ ] 流程结构：四向共用一个 begin、一个 move wrapper、一个 cleanup，无分支内额外控制语句。

**Step 6: 构建并提交**

Build DUCT，要求 `0 Error(s), 0 Warning(s)`。

Commit: `fix(motion): 隔离四向实验航向与 PID 初态`

---

### Task 4: 将 BODY correction 迁移为物理车体方向选档

**Files:**
- Modify: `Project/CODE/motion_model.c`
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/USER/src/main.c`

**Step 1: 将物理 body 类型和方向 bit 扩为 correction/bias 共用基础设施**

把 `PhysicalBodyPlanarVelocity` 与 FWD/BACK/LEFT/RIGHT selection helper 放在：

```c
#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED || BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
```

BIAS tangent、shear 和 inverse-shear 状态仍只在 BIAS 开关内编译。同步修正
`motion_model.h/.c` 中“刻意保留历史非对称选档”等旧注释，使注释明确区分
新物理选档路径与结构开关关闭时保留的 legacy 路径。

**Step 2: 控制侧按 post-shear physical 分量选择 correction**

新路径：

```text
legacy command
-> physical=(-legacy)
-> optional physical shear
-> correction selection from post-shear physical signs
-> physical.fwd / physical FWD-or-BACK correction
-> physical.left / physical LEFT-or-RIGHT correction
-> wheel equations
```

旧路径在 `BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED=0` 时保留当前：

```c
vx = -vx / motion_body_fwd_correction(vx);
vy = -vy / motion_body_left_correction(vy);
```

**Step 3: 增加 correction 一拍 selection 流水**

使用独立、自然对齐的 `volatile uint32_t`：

```text
correction_pending_selection  = 本拍新轮目标的 post-shear physical 方向
correction_odometry_selection = 当前编码器帧应使用的方向
```

PIT 顺序保持：生成新轮目标并发布 pending；`update_position()` 消费旧 odometry selection；完成后晋升 pending。

若 selection 对某轴为 identity，而编码器仍有该轴运动，则回退到该轴实测 physical 符号，覆盖停车余速和外力拖动。

新增独立 `motion_body_correction_init()`，只负责把 correction pending/odometry selection
初始化为 identity。`main.c` 分别按两个开关调用 correction init 与 bias init，不能让
correction 流水依赖 `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED=1` 才完成初始化。

**Step 4: 里程计侧按同一 physical selection 乘 correction**

```text
wheel encoder
-> hardware sign restore / inverse mecanum
-> multiply correction selected from correction_odometry_selection
-> inverse shear selected from bias_odometry_selection
-> PoseObserver
```

不修改 correction 数值，不交换宏，不改变 inverse shear 顺序。

**Step 5: 同步 PWA 轮目标镜像和 direct-wheel 防御路径**

- PWA 纯计算 helper 复用 physical correction 计算，但不得发布 selection。
- direct-wheel API 分别按 BIAS/CORRECTION 开关发布各自 identity；其当前无活调用者，不宣称支持未来异步完整流水。
- `update_motion_state()` 的“即时轮目标 + pending selection”临界区条件改为
  `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED || BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED`，
  保证 bias 关闭、correction 开启时轮目标和 correction selection 仍不会被 PIT 撕开。
- 所有初始化、identity 发布和原子提交边界必须支持三种组合：
  `BIAS=1/CORRECTION=0`、`BIAS=0/CORRECTION=1`、`BIAS=1/CORRECTION=1`。

**Step 6: 4 项提交核对**

- [ ] 决策块数值：物理 FWD/BACK/LEFT/RIGHT 对应同名 correction。
- [ ] helper 选档：按 post-shear physical 分量，不读取 world dx/dy 或 virtual heading。
- [ ] global 残留：pending/odometry 初始化 identity，当前帧消费后才晋升。
- [ ] 流程结构：控制除法/PWA镜像/里程计乘法使用同一 selection 契约，OFF 分支保留旧语句。

**Step 7: 构建并提交**

Build DUCT，要求 `0 Error(s), 0 Warning(s)`。

Commit: `fix(motion): 按物理车体方向统一 correction 选档`

---

### Task 5: 完成 OFF 等价证明、构建矩阵和文档收口

**Files:**
- Modify: `CHANGELOG.md`
- Modify: `docs/实验日志/20260715/body-heading-correction-invariance/README.md`
- Review: `Project/CODE/project_compile_switches.h`
- Review: `Project/CODE/motion_model.h`

**Step 1: 两开关 OFF 等价构建**

临时把两个新开关都设为 0，重建 DUCT。要求：

- `0 Error(s), 0 Warning(s)`；
- `motion_model.o`、`speed_control.o` 相关 OFF 路径反汇编与基线一致；
- 无 frame wrapper、OMNI transaction 或 correction selection 热路径残留。

随后恢复两个开关为 1。

**Step 2: 最终构建矩阵**

1. `nor_sdram_zf_dtcm_v6_duct` + IMU2-only：最终产物。
2. `nor_sdram_zf_dtcm_v6` + IMU2-only：NORMAL 分支防腐化。
3. 临时 IMU1-only + DUCT。
4. 临时 FUSION + DUCT。
5. 临时 OMNI=0 + BODY bias=1 + DUCT：正式比赛路径。
6. 临时 BODY bias=0 + physical correction=1 + OMNI=0 + DUCT：证明 correction 流水不依赖 bias。

所有构建要求 `0 Error(s), 0 Warning(s)`；最终恢复 IMU2-only、OMNI=1、两个新开关=1，并再次全量重建 DUCT。

**Step 3: 日志门控与参数核对**

- 新日志只能用 `LOG_I`，不得新增 raw `rt_kprintf/printf/UART`。
- `RTT_LOG_ENABLED=0` 时日志专用字符串格式化和计算必须被编译剔除。
- 重新 `rg` 当前所有 DUCT correction/bias/PID/profile 数值，确认未被修改。

**Step 4: 更新 CHANGELOG 和实验记录**

记录：

- 根因与两批修复边界；
- frame/raw/virtual heading 责任；
- OMNI begin/end 状态事务；
- correction 旧/新四向映射；
- Program Size、对象/AXF SHA-256、构建矩阵；
- Agent 未烧录，待用户 DUCT 板测。

**Step 5: 最终静态检查**

Run:

```powershell
git -c core.whitespace=cr-at-eol diff --check main...HEAD
git status --short
git log --oneline --decorate main..HEAD
```

**Step 6: 最终实板验收矩阵交付用户**

固定 DUCT target，KEY2 武装涵道并保持：

| 场景 | 航向 | 动作 |
|---|---:|---|
| 上电基准 | 0 | FWD/BACK/LEFT/RIGHT |
| 首次 KEY5 前手动旋转 | 180 | 四方向 |
| 一次动作后手动旋转 | +180/-180 | 四方向 |
| TURN 后 | 180 | 四方向 |
| 负角跨界 | -180/-225/-270/-360 | 四方向 |

每组比较 raw heading、frame heading、AngleSetpoint、SysAnglePID_out、方向档、bias/correction selection、四轮 Target、主方向距离与正交漂移。

**Step 7: 提交文档收口**

Commit: `docs(motion): 记录航向不变性与 correction 修复验证`
