# PID Image 波形页 Spec

## Why
当前 `IPS200PRO` 的 `waveform` 组件在 PID 调参双页场景下持续出现显示异常，已经影响调参效率。需要改为更可控的 `image` 自绘方案，在保留第一页稳定变量页的前提下，为第二页提供可验证、可扩展的波形显示能力。

## What Changes
- 保持 `PID_TUNING` 第一页为现有稳定的变量页，不再引入波形控件。
- 将第二页改为 `image` 自绘波形页，先实现最小单通道波形显示。
- 为第二页定义受控绘制流程，包括初始化、清屏、边框绘制、采样映射和低频刷新。
- 明确后续扩展边界：本次不要求双通道、不要求复杂自动缩放、不要求继续使用 `waveform` 组件。

## Impact
- Affected specs: `PID_TUNING` 调参显示页、IPS200PRO 图像绘制路径
- Affected code: `Project/CODE/display_demo.c`、`Project/CODE/zf_device_ips200pro.c`、`Project/CODE/zf_device_ips200pro.h`

## ADDED Requirements
### Requirement: PID 第二页使用 Image 自绘波形
系统 SHALL 在 `PID_TUNING` 模式下保留第一页变量页，并将第二页实现为基于 `image` 的自绘波形页。

#### Scenario: 进入第二页
- **WHEN** 用户在 `PID_TUNING` 模式下按 `KEY3` 从第一页切换到第二页
- **THEN** 屏幕显示一个仅用于波形绘制的第二页
- **THEN** 第二页不依赖 `waveform` 组件
- **THEN** 第二页至少显示标题和一个图像绘制区域

#### Scenario: 单通道波形绘制
- **WHEN** 第二页处于活动状态且系统采集到新的 PID 反馈值
- **THEN** 系统使用 `image` 绘制接口将反馈值映射为单通道波形
- **THEN** 波形按从左到右的时序推进
- **THEN** 绘制失败或无数据时不得破坏第一页变量页和翻页逻辑

#### Scenario: 最小可控刷新
- **WHEN** 第二页首次进入或重新开始观测
- **THEN** 系统先清空图像绘图区，再绘制边框或基线
- **THEN** 系统以较低频率刷新，优先保证显示稳定
- **THEN** 不在同一周期内叠加不必要的文本刷新和多通道绘制

## MODIFIED Requirements
### Requirement: PID 调参第二页显示策略
系统 SHALL 将 `PID_TUNING` 第二页从“复用 `waveform` 组件的波形页”修改为“基于 `image` 的自绘波形页”，并继续保持 `KEY3` 在第一页与第二页之间循环切换。

#### Scenario: 翻页兼容
- **WHEN** 用户在 `PID_TUNING` 模式下连续按 `KEY3`
- **THEN** 页面仍在第一页变量页与第二页图像波形页之间循环切换
- **THEN** 第一页变量显示行为保持不变

## REMOVED Requirements
### Requirement: 第二页继续使用 Waveform 组件
**Reason**: 现有 `waveform` 组件在当前横屏 PID 调参场景下表现不稳定，已多次验证失败。
**Migration**: 第二页统一改为 `image` 自绘方案；若后续需要双通道或更复杂波形效果，应在 `image` 绘制方案上逐步扩展，而不是恢复 `waveform` 组件。
