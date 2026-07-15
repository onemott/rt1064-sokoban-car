# 原始 Keil 构建日志索引

以下文件均为 2026-07-15 使用 Keil ARMCLANG V6.24 对
`Project/MDK/RT106X.uvprojx` 执行全量 Rebuild 的原始输出。每份日志末尾均包含 Program
Size 与 `0 Error(s), 0 Warning(s)` 结论。入仓时仅移除了各日志 `Program Size` 行末的两个
空格，以通过仓库 whitespace gate；文本内容和数值未改。

| 文件 | 覆盖配置 |
|---|---|
| `body-heading-baseline-duct.log` | 未修改 `abddb62` DUCT 基线 |
| `body-heading-frame-final2-duct.log` | 第一批 canonical frame 修复节点 |
| `body-heading-task3-final.log` | 第一批 OMNI/HOLD/PID 事务完成节点 |
| `body-heading-final-duct.log` | 最终 DUCT、IMU2-only、OMNI=1、bias=1、correction=1 |
| `body-heading-final-normal.log` | 最终 NORMAL target |
| `body-heading-final-imu1.log` | 最终 DUCT、IMU1-only |
| `body-heading-final-fusion.log` | 最终 DUCT、双 IMU FUSION |
| `body-heading-final-omni0-bias1.log` | DUCT、OMNI=0、bias=1、correction=1 |
| `body-heading-final-omni0-bias0-corr1.log` | DUCT、OMNI=0、bias=0、correction=1 |
| `body-heading-task4-bias1-corr0.log` | DUCT、OMNI=1、bias=1、correction=0 |
| `body-heading-final-both-off.log` | 两个新结构开关同时关闭的 DUCT 等价构建 |

产物 SHA-256 与 OFF/基线逐字节对比结果见上级 [`README.md`](../README.md)。这些日志只证明
编译配置与构建结果；宏最终恢复状态以该分支当前源码为准，实车行为仍须完成 DUCT 板测矩阵。
