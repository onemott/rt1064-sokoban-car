# ADC Current Alarm Display Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 初始化四路驱动电流 ADC，在显示线程中周期读取原始值，并固定显示在 IPS200PRO 报警页底部两行。

**Architecture:** `main()` 在电机和编码器初始化后调用 `i_loop_ctrl_init()`，确保 ADC1 与 B21/B20/B19/B18 的复用配置在显示线程启动前完成。报警页显示线程沿用现有 50ms 周期，串行调用 `i_loop_ctrl_sample_all()` 的 8 次均值滤波读取；上方 12 行显示最新报警/识别历史，底部两行分别显示 LF/RF 与 LB/RB 的 12 位原始 ADC 值。

**Tech Stack:** i.MX RT1064、RT-Thread、逐飞 `zf_adc`、IPS200PRO、ARMCLANG/Keil MDK。

---

### Task 1: 接入 ADC 上电初始化

**Files:**
- Modify: `Project/USER/src/main.c:855`

**Step 1: 在现有硬件初始化链中加入 ADC 初始化**

在 `encoder_init()` 和 `Pid_Init()` 之后调用：

```c
i_loop_ctrl_init();
```

保持 `motor_control_init()`、`encoder_init()`、`Pid_Init()`、`duct_fan_init()` 和 `pit_init()` 的既有顺序不变。

**Step 2: 静态核对调用链**

Run:

```powershell
rg -n -C 4 "i_loop_ctrl_init" Project/USER/src/main.c Project/CODE/i_loop_ctrl.c
```

Expected: `main()` 中只有一次初始化调用，且 `i_loop_ctrl_init()` 仍逐路调用 `adc_init(..., ADC_12BIT)`。

### Task 2: 为报警页保留底部两行

**Files:**
- Modify: `Project/CODE/display_demo.c:9-78`
- Modify: `Project/CODE/display_demo.c:480-505`

**Step 1: 定义报警历史与 ADC 行布局**

在 `IPS200PRO_ALARM_ONLY_ENABLED=1` 下，将 14 行拆分为 12 行事件历史和 2 行 ADC：

```c
#define ALARM_DISPLAY_ADC_ROWS       2u
#define ALARM_DISPLAY_EVENT_ROWS     (BUZZER_ALARM_DISPLAY_ROWS - ALARM_DISPLAY_ADC_ROWS)
#define ALARM_DISPLAY_ADC_FRONT_ROW  ALARM_DISPLAY_EVENT_ROWS
#define ALARM_DISPLAY_ADC_REAR_ROW   (ALARM_DISPLAY_EVENT_ROWS + 1u)
```

增加编译期检查，确保总行数大于 ADC 占用行数。

**Step 2: 保留最新 12 条事件**

`alarm_display_render()` 在报警记录超过 12 条时，从 `snapshot->count - ALARM_DISPLAY_EVENT_ROWS` 开始显示，避免隐藏最新报警。只清空和更新前 12 个标签，不触碰最后两个 ADC 标签。

**Step 3: 静态核对布局边界**

Run:

```powershell
rg -n "ALARM_DISPLAY_(EVENT|ADC).*ROW|alarm_display_label_id" Project/CODE/display_demo.c
```

Expected: 报警历史索引为 0..11，ADC 索引为 12、13，均落在 `BUZZER_ALARM_DISPLAY_ROWS=14` 内。

### Task 3: 周期采样并刷新底部两行

**Files:**
- Modify: `Project/CODE/display_demo.c:508-555`
- Modify: `Project/CODE/display_demo.c:1132-1139`

**Step 1: 增加 ADC 显示服务函数**

服务函数仅在报警页标签创建成功后执行：

```c
i_loop_ctrl_sample_all();
ips200pro_label_printf(alarm_display_label_id[ALARM_DISPLAY_ADC_FRONT_ROW],
                       "ADC LF:%u RF:%u", ...);
ips200pro_label_printf(alarm_display_label_id[ALARM_DISPLAY_ADC_REAR_ROW],
                       "ADC LB:%u RB:%u", ...);
```

读取值通过 `i_loop_ctrl_get_raw_adc()` 获取，并统一转为 `unsigned int` 传给 `%u`。

**Step 2: 接入现有 50ms 显示循环**

在报警专用页面循环中先刷新 ADC，再执行 `alarm_display_service()`。采样保持在线程上下文，不进入 5ms PID 中断。

**Step 3: 核对文本尺寸**

四位 12 位 ADC 最大值为 4095；`ADC LF:4095 RF:4095` 与 `ADC LB:4095 RB:4095` 均能容纳在 220px、16 号字体标签中。

### Task 4: 验证与提交

**Files:**
- Verify: `Project/CODE/display_demo.c`
- Verify: `Project/CODE/i_loop_ctrl.c`
- Verify: `Project/USER/src/main.c`

**Step 1: 检查差异和 CRLF**

Run:

```powershell
git -c core.whitespace=cr-at-eol diff --check
git diff --stat
```

Expected: 无空白错误，改动仅限计划、初始化调用和报警页显示链。

**Step 2: Keil 全量重建**

Run:

```powershell
D:\UniSoftware\Keil_v5\UV4\UV4.exe -r Project\MDK\RT106X.uvprojx -o Project\MDK\build_adc_alarm_display.log
```

Expected: `RT106X.axf - 0 Error(s), 0 Warning(s)`。

**Step 3: 板上验证边界**

用户烧录后确认报警页底部两行持续更新，四路分别对应 LF=B21、RF=B20、LB=B19、RB=B18；断开或改变单路输入时，只有对应显示值发生明显变化。
