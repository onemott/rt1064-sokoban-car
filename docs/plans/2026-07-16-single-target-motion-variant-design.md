# 单 Target 手动选择运动参数变体设计

## 状态

Accepted。用户明确取消 NORMAL/DUCT 双 target，正式 ARMCLANG V6.24 构建只使用原有
`nor_sdram_zf_dtcm_v6`。NORMAL 与 DUCT 两套参数继续完整保留在
`Project/CODE/motion_parameter_defaults.h`，参数数值不变。

2026-07-16 后续更新：用户确认历史 `nor_sdram_zf_dtcm_v5` 也不再使用，Keil 工程最终只保留
`nor_sdram_zf_dtcm_v6` 一个 target。

本设计取代 `2026-07-14-duct-compile-time-motion-variants-design.md` 中“为 DUCT 复制独立
Keil target”的部分；编译期参数选择本身继续保留。

## 唯一选择入口

`Project/CODE/project_compile_switches.h` 直接定义：

```c
#define MOTION_PARAMETER_VARIANT  MOTION_PARAMETER_VARIANT_DUCT
```

默认仍为 DUCT。需要 NORMAL 时，用户只把右侧改成
`MOTION_PARAMETER_VARIANT_NORMAL`，然后重新全量构建同一个
`nor_sdram_zf_dtcm_v6` target。删除 `#ifndef` 和 Keil target 编译器 Define 覆盖路径，确保
参数变体只能由该头文件人工选择。

同一 target 始终输出 `Project/MDK/Objects/RT106X.axf` 和
`Project/MDK/Listings/`；后一次构建会覆盖前一次产物，因此烧录前必须核对源码宏和现有受门控
variant 标识。KEY2 仍只控制涵道硬件，不切换参数。

## Keil 工程边界

- 从 `RT106X.uvprojx` 删除 `nor_sdram_zf_dtcm_v6_duct` target；
- 从 `RT106X.uvoptx` 删除对应 IDE target 状态；
- 原 `nor_sdram_zf_dtcm_v6` 保持 current target、下载配置、输出路径和文件组不变；
- 从 `RT106X.uvprojx/.uvoptx` 删除未使用的历史 `nor_sdram_zf_dtcm_v5` target；
- 历史 `Objects_DUCT/`、`Listings_DUCT/` 目录及 ignore 规则保留，避免旧产物制造工作区噪声；
  它们不再由任何 target 生成。

历史实验日志中的 `_duct` target、AXF hash 和构建记录是当时证据，保留原文；当前架构文档和
操作说明改为单 target 手动宏流程。

## 验证

1. XML 解析确认 `uvprojx/uvoptx` 都只保留原 v6，且该 target 是唯一 current target。
2. 工程 XML 中 `_duct` target、DUCT 输出目录和编译器 `MOTION_PARAMETER_VARIANT=1` 零残留。
3. 将头文件宏设为 NORMAL，全量构建原 v6，要求 `0 Error(s), 0 Warning(s)`。
4. 恢复默认 DUCT，再全量构建同一原 v6，要求 `0 Error(s), 0 Warning(s)`。
5. 最终提交保持 DUCT，且完整参数矩阵和控制源码无数值变化。
