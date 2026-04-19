# Vision VEC Center Alignment Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 修正视觉端 `dr/dc` 的连续偏差定义，使其严格表示“相对目标格中心”的误差，并在 MCU 端以轻量、低时延的方式对该测量做门控和滤波，供位姿观测器稳定使用。

**Architecture:** 视觉端负责输出语义正确、几何一致、尽量原始的连续偏差；MCU 端负责结合 `TGT/DT`、目标状态和视觉帧序号做合法性判断、轻量滤波和观测器接入。离散 `CAR:r,c` 继续保留“最近网格中心判格”，连续 `VEC:dr,dc` 改为与同一网格坐标系一致的中心误差。

**Tech Stack:** OpenART MicroPython, UART 串口协议, RT-Thread C, MCU 位姿观测器

---

### Task 1: 固化坐标定义与误差语义

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\openart地图识别端.py`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\焚诀.txt`

**Step 1: 统一连续网格坐标定义**

- 明确 `row = y`，`col = x`
- 明确网格中心坐标采用 `(row + 1, col + 1)` 体系，与 MCU 当前物理中心映射保持一致
- 明确 `dr = target_center_row - measured_center_row`
- 明确 `dc = target_center_col - measured_center_col`

**Step 2: 在视觉端代码旁写清注释**

- 注明离散 `CAR` 仍是最近格中心
- 注明连续 `VEC` 是相对目标格中心的连续误差
- 注明 `TGT=-1,-1` 时仅表示“相对当前稳定格中心”

**Step 3: 校对 MCU 端使用语义**

- 确认 `build_vision_measurement_from_vec()` 仍按“目标中心减误差”的方式解算
- 如果视觉端改为中心语义后，MCU 无需再增加补偿项

### Task 2: 修正视觉端连续偏差计算

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\openart地图识别端.py`

**Step 1: 保留离散判格逻辑**

- 继续使用 `find_grid_centers()` + 最近中心点得到 `car_final_row/car_final_col`
- 不改 3 帧稳定判格和 `CHECK/MATCH` 链路

**Step 2: 将连续坐标改为中心系**

- 去掉当前 `x -> row`、`y -> col` 的映射
- 改为 `row <- y`、`col <- x`
- 将连续坐标表示为“以格中心为整数落点”的中心系，而不是当前未补中心的边界系
- 优先采用与 `final_quad` 同源的几何关系；若首版改动控制在最小范围，可先基于当前 ROI 映射修正轴向与中心补偿

**Step 3: 重新生成 `err_row/err_col`**

- `target_row/target_col` 统一映射为目标格中心坐标
- `err_row = target_center_row - measured_center_row`
- `err_col = target_center_col - measured_center_col`

**Step 4: 增加调试输出但不改协议格式**

- 保持 `CAR:%d,%d;VEC:%.2f,%.2f;TGT:%d,%d;DT:%d`
- 仅在本地日志中加入必要诊断，便于核对改动前后的偏差量级

### Task 3: 为 MCU 端增加轻量门控与滤波

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`

**Step 1: 新增视觉测量预处理状态**

- 为 `dr/dc` 增加 MCU 侧轻量滤波状态缓存
- 目标切换时自动重置滤波状态
- 序号不连续、`TGT` 不匹配、`DT` 过大时不更新滤波器

**Step 2: 实现最小滤波器**

- 首选单步 EMA
- 初始建议：`alpha = 0.35 ~ 0.50`
- 只对连续有效帧更新
- 保留原始 `openmv_car_dr/openmv_car_dc`，滤波结果仅供观测器接入

**Step 3: 加入简单门控**

- 单帧跳变超过阈值时先拒收
- `TGT` 与当前控制目标不一致时拒收
- `DT` 超限时降低权重或拒收

### Task 4: 验证改动是否真正消除系统性偏差

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\焚诀.txt`
- Optional: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Vision_MCU_Interaction_Doc.md`

**Step 1: 静态中心点验证**

- 将小车停在目标格中心附近
- 对比改动前后 `dr/dc` 的稳态均值
- 目标：稳态偏差明显靠近 `0,0`

**Step 2: 目标切换验证**

- 连续下发不同 `TRACK/CHECK` 目标
- 确认滤波状态不会把上一个目标的残差带到新目标

**Step 3: 观测器接入验证**

- 观察 `build_vision_measurement_from_vec()` 输出的 `meas_x_cm/meas_y_cm`
- 确认视觉观测落点回到正确目标格中心附近
- 确认未引入明显附加时延

### Task 5: 保持回退安全

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\openart地图识别端.py`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`

**Step 1: 尽量不改串口协议**

- 不新增协议字段
- 不改变 `CAR/VEC/TGT/DT` 解析格式

**Step 2: 保留原有离散格稳定机制**

- 不影响 `CHECK/MATCH/MISMATCH`
- 不影响地图提交与 `committed` 状态机

**Step 3: 将滤波设计为可关闭**

- 滤波参数集中管理
- 必要时可临时关闭，便于 A/B 对比原始测量与滤波测量

### 实施顺序建议

1. 先改 `openart地图识别端.py` 的连续坐标定义，只解决“轴向 + 目标中心参考”问题
2. 用静态停车测试验证 `dr/dc` 是否回到接近 `0,0`
3. 再在 `motion_model.c` 增加轻量门控与 EMA
4. 最后更新文档和调试说明

### 风险与控制

- **风险 1：** 如果现场相机安装方向和当前推断仍有额外旋转，单纯换轴可能不够
  - **控制：** 改后先用单目标静态测试，只验证 `row=y`、`col=x`
- **风险 2：** 摄像头端若引入多帧平滑，会增加观测延迟
  - **控制：** 摄像头端只修几何定义，不做主滤波
- **风险 3：** MCU 端滤波若不在目标切换时清零，会产生跨目标拖尾
  - **控制：** 将 `TGT`/目标变化作为滤波状态重置条件

### 预计落地结果

- 小车静止在目标格中心附近时，`dr/dc` 的稳态偏差显著收敛到接近 `0`
- MCU 侧由 `dr/dc` 反算的 `meas_x_cm/meas_y_cm` 更接近真实中心位置
- 位姿观测器得到更可信、低抖动、低偏置的视觉测量
