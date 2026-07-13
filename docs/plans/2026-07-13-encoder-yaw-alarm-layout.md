# Encoder Yaw And Alarm Layout Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 实现四主动轮编码器航向 `current_position.z`，并把报警、紧凑识别、XYZ位姿和ADC按优先级排入IPS200PRO报警页。

**Architecture:** 在最新主线移植已验证的5ms位姿更新，使四轮速度帧同拍反解X/Y/omega。报警事件保留单一有界快照，但增加按事件类别的淘汰策略；显示线程把快照重新排版到固定14行标签，保证无控件重叠。

**Tech Stack:** i.MX RT1064、RT-Thread、ARMCLANG/Keil MDK、C、IPS200PRO软SPI控件协议

---

### Task 1: 固化用户修改与设计基线

**Files:**
- Preserve: `Project/CODE/motion_model.c`
- Create: `docs/plans/2026-07-13-encoder-yaw-alarm-layout-design.md`
- Create: `docs/plans/2026-07-13-encoder-yaw-alarm-layout.md`

**Steps:**
1. 校验主工作区与worktree的用户文件SHA-256一致。
2. 执行 `git diff --check`。
3. 提交用户修改与设计文档，commit message标明“含用户手动改动”。

### Task 2: 移植5ms位姿更新

**Files:**
- Modify: `Project/USER/src/isr.c`
- Modify: `Project/CODE/speed_control.c`
- Modify: `Project/CODE/motion_model.h`

**Steps:**
1. 将 `update_position()` 放到 PIT_CH0 编码器采样之后，以 `CONTROL_LOOP_DT` 调用。
2. 删除 PIT_CH2 位姿分支和定时器初始化。
3. 保持 `MOVE_OUTER_LOOP_DT_MS/S` 为20ms。

### Task 3: 实现编码器航向

**Files:**
- Modify: `Project/CODE/motion_model.c`

**Steps:**
1. 按四轮逆解公式计算 `omega`。
2. 用有效 `dt` 积分Z并归一化到 `[-180,180)`。
3. 保证TURN期间Z继续积分。
4. 在所有显式位姿/里程计复位路径把Z归零。
5. 扩展 `pos_status` 输出X/Y/Z。

### Task 4: 实现报警优先存储和紧凑布局

**Files:**
- Modify: `Project/CODE/buzzer.c`
- Modify: `Project/CODE/display_demo.c`

**Steps:**
1. 识别事件满载时只淘汰识别；报警优先淘汰识别。
2. 把固定状态行扩展为POS一行和ADC两行，动态区调整为11行。
3. 报警先渲染，识别按每行最多四个token紧凑排列。
4. 按报警/识别/POS/ADC设置颜色，固定标签坐标互不重叠。

### Task 5: 验证与提交

**Files:**
- Modify: `CHANGELOG.md`

**Steps:**
1. 静态验证四轮平移组合的omega为0、纯旋转组合的符号正确。
2. 扫描所有 `current_position.z` 生产者和复位点。
3. 验证14行坐标、报警优先淘汰和识别打包上限。
4. 运行 `git diff --check`。
5. 使用 `D:\UniSoftware\Keil_v5\UV4\UV4.exe` 全量Rebuild并记录结果与AXF哈希。
6. 完成项目四项核对后提交，不合并、不推送。
