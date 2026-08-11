# 编码器硬件变体一键切换方案（1024 线方向编码器 ↔ 4096 线正交编码器）

> **状态**: **已实施**（2026-08-11）。当前选择 `QUAD_4096`：4096 物理线、
> QTIMER 4x 正交解码、16384 count/rev。M/T 切换边界按实际 count/rev 自动缩放为
> `T <= 12.8`、`12.8 < FUSE < 76.8`、`M >= 76.8 pulse/5ms`。

---

## 1. 目标

加一个**编译期主开关** `ENCODER_HARDWARE_VARIANT`，让用户"改一个宏"就能在两种编码器硬件间一键切换：

| 变体 | 取值 | 编码器 | 模式 | ENCODER_LINES |
|---|---|---|---|---|
| `ENCODER_HARDWARE_VARIANT_DIR_1024` | 0（默认，现役） | 1024 线方向编码器 | DIR（1x） | 1024 |
| `ENCODER_HARDWARE_VARIANT_QUAD_4096` | 1（新购） | 4096 线正交编码器 | QUAD（4x） | **16384**（4096 × 4） |

**硬约束**: 默认 `DIR_1024` 下行为与现状**完全一致（零影响）**。只加结构，不调任何运行参数。

> 为什么 QUAD_4096 是 16384 而不是 4096：`ENCODER_LINES` 语义是"编码器每转一圈计数器 CNTR 产生的计数个数"（转数换算除数，见 motion_model.c:1857/1867）。正交模式下 QTIMER 对 A/B 两相做 4 倍频解码，1 物理线 = 4 个计数。故 4096 物理线 × 4 = **16384**。

---

## 2. 已核实的背景

- `ENCODER_LINES` 全仓仅 `motion_model.c:1857`（regular_to_pulse）与 `1867`（pulse_to_regular）两处消费，作转数换算除数；改 16384 无其他耦合。
- 4 个消费 `ENCODER_MODE_QUAD` 的编译单元（speed_control.c、display_demo.c、wheel_speed_mt.c、motion_model.h）**均先 include `project_compile_switches.h` 再 include `zf_qtimer.h`**（已核对 include 顺序：motion_model.h:3 先于 zf_qtimer.h；My_all_headfile.h:4→14→35；wheel_speed_mt.c:5→8）。因此把 `ENCODER_MODE_QUAD` 放 `project_compile_switches.h` 后全项目可见、顺序无关。
- `project_compile_switches.h` 是**纯宏自包含头**（无任何 include），可被任意文件安全引用、无 include 环风险。

---

## 3. 关键隐患（必须一并修，否则一键切换失效）

`zf_qtimer.c` 是**实际设置 QTIMER 计数模式**的文件：
```c
#if ENCODER_MODE_QUAD
    QTMR_StartTimer(..., kQTMR_QuadCountMode);        // zf_qtimer.c:162
#else
    QTMR_StartTimer(..., kQTMR_PriSrcRiseEdgeSecDir);  // zf_qtimer.c:164
#endif
```
但它只 include seekfree/fsl 头（zf_iomuxc.h、zf_qtimer.h、zf_gpio.h、fsl_iomuxc.h），**永远从 `zf_qtimer.h` 的 `#ifndef ENCODER_MODE_QUAD #define (0)` 读到 0**。工程级 define（MDK 项目）里没有 `ENCODER_MODE_QUAD`，`common.h` 也不接 `project_compile_switches.h`。

**结论**：即使把 motion_model.h 的 `ENCODER_MODE_QUAD` 改成 1，也传不到 `zf_qtimer.c` → 实际 QTIMER 仍是 DIR 模式 → **QUAD 硬件路径目前是死的**。实施时必须在 `zf_qtimer.c` 里注入主开关，让 `#if ENCODER_MODE_QUAD` 真正生效。

---

## 4. 改动清单（4 个文件）

### 4.1 `Project/CODE/project_compile_switches.h`（唯一真源）

仿 `MOTION_PARAMETER_VARIANT` 的既有模式（project_compile_switches.h:11-37）：

```c
/* 编码器硬件变体总开关（一键切换）。
 *   DIR_1024  = 现役 1024线 方向编码器（DIR, 1x 解码）→ ENCODER_MODE_QUAD=0, ENCODER_LINES=1024
 *   QUAD_4096 = 新购 4096线 正交编码器（QUAD, 4x 解码）→ ENCODER_MODE_QUAD=1, ENCODER_LINES=16384
 * 只改这一个宏即可整仓切换；不允许由 Keil/compiler Define 覆盖。 */
#define ENCODER_HARDWARE_VARIANT_DIR_1024   (0)
#define ENCODER_HARDWARE_VARIANT_QUAD_4096  (1)

#define ENCODER_HARDWARE_VARIANT  ENCODER_HARDWARE_VARIANT_DIR_1024   // ← 用户改这一个

#if (ENCODER_HARDWARE_VARIANT != ENCODER_HARDWARE_VARIANT_DIR_1024) && \
    (ENCODER_HARDWARE_VARIANT != ENCODER_HARDWARE_VARIANT_QUAD_4096)
#error "ENCODER_HARDWARE_VARIANT 只支持 DIR_1024(0) 或 QUAD_4096(1)。"
#endif

#ifdef ENCODER_MODE_QUAD
#error "ENCODER_MODE_QUAD 的唯一真源必须保留在 project_compile_switches.h。"
#endif
#if ENCODER_HARDWARE_VARIANT == ENCODER_HARDWARE_VARIANT_QUAD_4096
#define ENCODER_MODE_QUAD  (1)
#else
#define ENCODER_MODE_QUAD  (0)
#endif
```

### 4.2 `Project/CODE/motion_model.h`

- **删除**本地冗余 `#ifndef ENCODER_MODE_QUAD #define ENCODER_MODE_QUAD (0) #endif`（motion_model.h:18-20，真源已移到 project_compile_switches.h；motion_model.h:3 一定先 include 它，故安全），并更新其上注释。
- **ENCODER_LINES** 改为由变体派生（motion_model.h:187-198），并更新注释：

```c
#if ENCODER_HARDWARE_VARIANT == ENCODER_HARDWARE_VARIANT_QUAD_4096
#define ENCODER_LINES       (16384.0f)   /* 4096 物理线 × 4x 正交解码 */
#else
#define ENCODER_LINES       (1024.0f)    /* 1024 线 × 1x */
#endif
```

### 4.3 `Libraries/seekfree_libraries/common/common.h`（关键修复）

公共底层头在 `fsl_common.h` 前接入项目唯一真源：
```c
#include "project_compile_switches.h"
```
`zf_qtimer.h` 本来就先 include `common.h`，因此编译 `zf_qtimer.c` 时，其本地
`#ifndef ENCODER_MODE_QUAD` 兜底不再覆盖项目值，`#if ENCODER_MODE_QUAD`
会真正选择 `kQTMR_QuadCountMode`。`project_compile_switches.h` 为纯宏自包含，无环风险。

### 4.4 不改的文件

- `speed_control.c`：已用 `ENCODER_MODE_QUAD` 选 `encoder_quad_init` / `encoder_dir_init`（speed_control.c:614-624），自动跟随。
- `display_demo.c`：Page13 编码器监控已用 `ENCODER_MODE_QUAD` 显示 "QUAD 4x"/"DIR"（display_demo.c:992-996），自动跟随。
- `wheel_speed_mt.c`：已用 `ENCODER_MODE_QUAD` 切换 B 相边沿同步捕获（wheel_speed_mt.c:34-55 等），自动跟随 → QUAD 下 M/T 变真同步。

---

## 5. 行为保持门禁（"不得影响现有行为"）

- 当前硬件选择 `QUAD_4096` → `ENCODER_MODE_QUAD=1`、`ENCODER_LINES=16384`；切回
  `DIR_1024` 时自动恢复 `ENCODER_MODE_QUAD=0`、`ENCODER_LINES=1024`。
- M/T 阈值由 DIR_1024 基准值乘 `ENCODER_COUNTS_PER_REV / 1024`，两种硬件保持同一物理切换速度。
- 本次参数数值调整由用户当场明确要求，提交按 `❗EXCEPTION❗` 标记；未代改 PID。

---

## 6. 验证

- **源码级**：`zf_qtimer.d` 已确认依赖 `project_compile_switches.h`；`zf_qtimer.o`
  反汇编确认 `QTMR_StartTimer` 的 counting mode 实参为 `4`，即 `kQTMR_QuadCountMode`。
- **构建**：ARMCLANG V6.24 全量 Rebuild `nor_sdram_zf_dtcm_v6`，
  `Code=564948, RO-data=45760, RW-data=1096, ZI-data=8926648`，0 error、0 warning；
  AXF SHA-256=`42386E6351A2D51C1C4D43AFD7153E6652485C591D892DE3C82F6E3DFECDC2A7`。
- **板级（用户执行，符合"agent 不跑车上脚本"约定）**：Keil `nor_sdram_zf_dtcm_v6` 全量编译 + 烧录 + 回归。
  1. 保持当前 `QUAD_4096` 全量编译，烧录后用 `wheel_speed_mt_status` 与 Page13 编码器监控验证；
  2. 若以后换回 1024 线方向编码器，再切 `DIR_1024` 并重新全量编译。

---

## 7. 风险与待办（实施时注意）

- **方向/符号不在本次代码范围**：切 QUAD 后四轮方向需用户板上逐轮实测。已知 speed_control.c:632-639 注释提示左右轮符号起源不同（左轮 +、右轮 -，涉及电机与编码器反相补偿）；QUAD 下 QTIMER 计数方向可能随 A/B 接线相位翻转，`wheel_speed_mt.c` 表内 `logical_sign`（当前全为 -1）可能需按轮微调——**这是板调事项，不属结构改动**。
- 修改了 vendored seekfree 的 `zf_qtimer.c`（仅加 1 行 include，有项目改动先例）。
- 若未来还想支持"4096 线编码器但 1x DIR"或"1024 线编码器但 QUAD"，可把变体枚举扩展成 (线数, 模式) 二元组；当前两档已覆盖用户场景，不扩。

---

## 8. 关联

- 本方案背景：`docs/plans/2026-07-14-mt-wheel-speed.md`（M/T 测速）、`wheel_speed_mt.c`（M/T 仅调试，QUAD 下转真同步）。
- 项目开关惯例：`project_compile_switches.h`（MOTION_PARAMETER_VARIANT、WHEEL_SPEED_MT_ENABLED 等唯一真源）。
- 若实施，记得更新 `CHANGELOG.md` 顶插一条 + `AGENTS.md §5.0` 加一小节。
