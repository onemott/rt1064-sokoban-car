# 任务记录

## 修复任务：修正默认运动模式为逐点逼近 (Point-to-Point)

- **问题描述**：在检查代码库时，发现 `motion_model.c` 中的全局变量 `current_motion_mode` 默认值被设置为 `MOTION_MODE_PURE_PURSUIT`（为了测试），导致默认行为不是原有的“逐点逼近”。
- **修复方案**：将 `motion_model.c` 中的 `current_motion_mode` 的初始值从 `MOTION_MODE_PURE_PURSUIT` 修改为 `MOTION_MODE_P2P`，以确保在不开启纯跟踪时，小车默认使用原有的逐点逼近控制逻辑。
- **状态**：已修复 (Done)
