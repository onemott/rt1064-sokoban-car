# 涵道编译期双固件运动参数变体实施计划

> **Superseded:** target 创建/双产物步骤已由
> `2026-07-16-single-target-motion-variant-design.md` 取代。本计划保留为历史实施记录；
> 当前只构建原 `nor_sdram_zf_dtcm_v6`，由头文件宏手动选择 NORMAL/DUCT。

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 将完整 NORMAL/DUCT 动力学参数从 KEY2 运行时银行切换改为两个 ARMCLANG 固件的编译期固定变体，并逐项保持当前功能和参数数值。

**Architecture:** `MOTION_PARAMETER_VARIANT` 在预处理阶段选择唯一 active 初值；现有 v6 target 继续生成 NORMAL 固件，新增独立输出的 DUCT target。控制、里程计、PWA 和调参接口继续消费原 live globals，运动热路径不再读取涵道状态或 bank。

**Tech Stack:** C/C++、RT-Thread、ARMCLANG V6.24、Keil MDK XML、PowerShell、Git worktree。

---

### Task 1: 固定基线和参数矩阵

**Files:**
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/motion_model.h`
- Verify: `Project/CODE/speed_control.c`

**Steps:**

1. 记录 `6440874` 的 NORMAL live 与 DUCT defaults 全字段数值。
2. 记录 BODY correction、straight-bias 和当前编译开关。
3. 确认 worktree 干净且与 `main` 同基线。
4. 本任务只读，不提交。

### Task 2: 建立编译期变体唯一真源

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`
- Modify: `Project/CODE/motion_model.h`

**Steps:**

1. 增加 NORMAL/DUCT 常量、可由 Keil target 传入的 `MOTION_PARAMETER_VARIANT` 默认值和合法性检查。
2. 提供编译期变体名称与 active BODY/BIAS aliases。
3. 保持现有 NORMAL/DUCT 参数宏名称和值不变。
4. 用预处理扫描确认默认 target 选择 NORMAL。

### Task 3: 收敛 Motion 参数和 straight-bias

**Files:**
- Modify: `Project/CODE/motion_model.c`
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/USER/src/main.c`

**Steps:**

1. 将 profile、position、angle、ramp 初值改为编译期二选一，保持原 live symbol。
2. 删除 Motion runtime bank structs、snapshots 和 capture/apply/init/switch API。
3. 删除 `main()` 的 Motion bank 初始化调用。
4. BODY correction 改为只读取 active compile-time aliases。
5. straight-bias 恢复单组四项 tangent；删除 bank bit、bank 索引和 armed 查询，保留方向流水及精确逆。
6. KEY5 实验日志只显示编译期 variant，并将日志专用计算纳入 `RTT_LOG_ENABLED` 门控。
7. 定向扫描确认 `motion_model.o` 不再依赖 `duct_fan_is_armed()`。

### Task 4: 收敛 Speed 参数

**Files:**
- Modify: `Project/CODE/speed_control.c`
- Modify: `Project/CODE/speed_control.h`

**Steps:**

1. 将速度 PID、FF/CC、setpoint bias、static FF 和 HOLD 门限改为编译期二选一初值。
2. 删除 Speed runtime bank structs、snapshots 和 capture/apply/init/switch API。
3. 删除 `main()` 的 Speed bank 初始化调用。
4. 保持 `speed_pid_apply_direction()`、PWA 和所有 live consumers 不变。
5. 逐项比对 NORMAL/DUCT 100 个 float 与 `6440874` 一致。

### Task 5: 解耦 KEY2 与参数变体

**Files:**
- Modify: `Project/CODE/duct_fan_control.c`
- Modify: `Project/CODE/duct_fan_control.h`
- Modify: `Project/CODE/parameter_wifi_adjustment.c`
- Modify: `Project/CODE/parameter_wifi_adjustment_README.txt`

**Steps:**

1. 从 `duct_fan_set_armed()` 删除 Motion/Speed 参数搬运，保留硬件 arm/disarm、toggle/off 和原返回语义。
2. PWA 标题显示编译期 NORMAL/DUCT，而不是当前 armed 状态。
3. 文档明确 PWA 只编辑当前固件的 active RAM，KEY2 不切换参数。
4. 确认默认 `PWA_ENABLED=0` 不留下日志或显示专用开销。

### Task 6: 增加 DUCT ARMCLANG target

**Files:**
- Modify: `Project/MDK/RT106X.uvprojx`

**Steps:**

1. 保留 `nor_sdram_zf_dtcm_v6` 名称、Objects/Listings 和 `RT106X` 输出不变，作为 NORMAL。
2. 复制该 target 为 `nor_sdram_zf_dtcm_v6_duct`。
3. DUCT target 使用独立 Objects/Listings、输出名 `RT106X_DUCT`，并只增加 `MOTION_PARAMETER_VARIANT=1`。
4. 用 XML parser 验证工程；逐项比较两个 v6 target 除允许字段外完全一致。
5. 不修改 `.uvoptx`，避免提交用户 IDE 会话状态。

### Task 7: 文档和静态证明

**Files:**
- Modify: `CHANGELOG.md`
- Modify: `docs/plans/2026-07-14-duct-motion-parameter-banks-design.md`
- Modify: `docs/实验日志/20260714/body-straight-shear/README.md`

**Steps:**

1. 标记运行时 bank 设计已被编译期双固件取代。
2. 记录参数范围、产物路径、零选档开销边界和操作约定。
3. 执行四项核对：方向数值、helper 选档、global 残留、五路流程结构。
4. 扫描 runtime bank、DUCT selection bit 和 motion-to-armed 引用必须为零。

### Task 8: 构建和机器码验证

**Files:**
- Build: `Project/MDK/RT106X.uvprojx`

**Steps:**

1. 全量构建 NORMAL target，要求 `0 Error(s), 0 Warning(s)`。
2. 全量构建 DUCT target，要求 `0 Error(s), 0 Warning(s)`。
3. 分别归档 size、map、AXF hash 和关键 symbol/callgraph。
4. 比较 `apply_mecanum_kinematics`、`update_position`、`PID_thread_entry_1`、`update_motion_ramp` 的尺寸和调用拓扑。
5. 验证 NORMAL/DUCT 差异仅来自目标宏、参数数据和输出路径。
6. 按项目边界不烧录、不运行车上脚本或仿真。

### Task 9: 审查与提交

**Files:**
- Stage: 上述计划文件及实施文件；若实施期间出现用户手动改动，按 `AGENTS.md` 一并保留。

**Steps:**

1. 重新读取 live 参数和 git 状态，防止用户调参在长任务中被遗漏。
2. 运行 CRLF-aware `git diff --check`、XML parity 检查和独立源码审查。
3. 逐项勾选 commit 四项核对清单。
4. 分阶段提交设计文档与实现；不 push，除非用户另行要求。
