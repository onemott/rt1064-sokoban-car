# Driver Current ADC Switch Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 新增 `DRIVER_CURRENT_ADC_ENABLED` 编译期总开关，一处控制四路驱动电流 ADC 的初始化、周期采样和报警页显示。

**Architecture:** 开关唯一真源放在 `project_compile_switches.h`，默认 `1` 保持现有固件行为。`main()` 初始化调用和报警页状态服务中的 ADC 采样/两行输出分别使用同一 `#if`；关闭时 POS 行和既有报警布局继续运行，两个 ADC 标签保持初始化后的空白状态。

**Tech Stack:** i.MX RT1064、RT-Thread、逐飞 `zf_adc`、IPS200PRO、ARMCLANG/Keil MDK；实施与提交遵循 @Code、@git-essentials。

---

### Task 1: 定义项目级总开关

**Files:**
- Modify: `Project/CODE/project_compile_switches.h:21`

**Step 1: 增加唯一真源和合法值检查**

```c
#ifdef DRIVER_CURRENT_ADC_ENABLED
#error "DRIVER_CURRENT_ADC_ENABLED 已在 project_compile_switches.h 之前被定义。唯一真源必须保留在 Project/CODE/project_compile_switches.h。"
#endif
#define DRIVER_CURRENT_ADC_ENABLED  (1)

#if (DRIVER_CURRENT_ADC_ENABLED != 0) && (DRIVER_CURRENT_ADC_ENABLED != 1)
#error "DRIVER_CURRENT_ADC_ENABLED 只支持 0 或 1。"
#endif
```

注释明确：`0` 不初始化、不采样、不显示；`1` 保持现状。

**Step 2: 核对唯一真源**

Run:

```powershell
rg -n "DRIVER_CURRENT_ADC_ENABLED" Project/CODE Project/USER
```

Expected: 一个定义、一个合法值检查和后续两个消费者区域。

### Task 2: 包住初始化、采样和显示

**Files:**
- Modify: `Project/USER/src/main.c:852`
- Modify: `Project/CODE/display_demo.c:630-643`

**Step 1: 包住上电初始化**

```c
#if DRIVER_CURRENT_ADC_ENABLED
  i_loop_ctrl_init();
#endif
```

**Step 2: 包住显示线程 ADC 路径**

保留 `POS X/Y/Z` 刷新不变，仅对以下块增加同一开关：

```c
#if DRIVER_CURRENT_ADC_ENABLED
    i_loop_ctrl_sample_all();
    ips200pro_label_printf(... ADC LF/RF ...);
    ips200pro_label_printf(... ADC LB/RB ...);
#endif
```

关闭时标签创建和页面行坐标不变，不新增运行时状态，也不把空余行交给其他内容。

### Task 3: 双配置构建验证

**Files:**
- Temporarily modify: `Project/CODE/project_compile_switches.h`
- Verify: `Project/MDK/RT106X.uvprojx`

**Step 1: 默认 ON 全量构建**

Run:

```powershell
D:\UniSoftware\Keil_v5\UV4\UV4.exe -r Project\MDK\RT106X.uvprojx -o Project\MDK\build_driver_current_adc_on.log
```

Expected: `0 Error(s), 0 Warning(s)`。

**Step 2: 临时改为 OFF 并全量构建**

把唯一真源临时改成 `0`，使用独立日志重建。

Expected: `0 Error(s), 0 Warning(s)`，源码扫描确认 `i_loop_ctrl_init()`、`i_loop_ctrl_sample_all()` 和两条 ADC label 写入均位于关闭分支之外不可达。

**Step 3: 恢复默认 ON 并再次重建**

最终提交必须保持 `DRIVER_CURRENT_ADC_ENABLED (1)`，并以恢复后的 ON 构建作为最终 AXF。

### Task 4: 文档、核对与提交

**Files:**
- Modify: `CHANGELOG.md:3`

**Step 1: 顶插里程碑**

记录开关语义、默认值、OFF 行为、双配置构建结果与实板边界。

**Step 2: 执行提交前检查**

Run:

```powershell
git -c core.whitespace=cr-at-eol diff --check
git diff --stat
```

Expected: 改动仅限计划、项目开关、两个消费者和 CHANGELOG；未修改 ADC 参数、引脚映射、显示布局或运动控制。
