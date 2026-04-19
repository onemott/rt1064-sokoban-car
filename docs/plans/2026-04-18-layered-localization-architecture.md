# Layered Localization Architecture Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 在不推翻现有可用链路的前提下，把当前“目标相关视觉校正”升级为正式的三层定位架构：里程层负责连续传播，观测层负责分类输入，状态层负责统一融合与发布唯一生效位姿。

**Architecture:** 当前代码已经具备三层架构的主体雏形：`update_position()` 负责编码器积分预测，`VisionPoseMeasurement` 负责包装视觉观测，`PoseObserver` 负责融合并通过 `motion_pose_get()` / `motion_pose_project_grid()` 向外发布位姿。此次升级不重写主链路，而是把“已有能力”制度化：一是把视觉输入区分为 `TrackMeasurement` 和 `GlobalMeasurement`，二是把观测器内部的类型、策略和接口显式化，三是把求解器同步从离散判断提升为状态机接口。

**Tech Stack:** RT-Thread C/C++, `Project/CODE/motion_model.c`, `Project/CODE/motion_model.h`, `Project/CODE/serial_uart.c`, `Project/CODE/semantic_solver_port.cpp`, OpenART/OpenMV UART protocol

---

## Current State Snapshot

- 里程层已经成立：`update_position()` 在观测器开启时以编码器反算的底盘速度调用 `pose_observer_predict()`，观测器关闭时才直接积分到 `current_position`。
- 观测层已经有双入口：`build_vision_measurement_from_vec()` 生成目标相关观测；`build_vision_measurement_from_abs()` / `build_vision_measurement_from_grid()` 生成全局观测。
- 状态层已经成立：`pose_observer_publish_locked()` 把 `g_pose_observer.pose_now` 发布到 `observer_pose`，并在观测器启用时覆盖 `current_position`。
- 求解器同步已经有三态：`SOLVER_POSE_SYNC_NO_CHANGE / SOFT_SYNC / DESYNC`，但仍是“离散决策点上的即时判断”，还不是完整的失配状态机。
- 当前最大缺口不是功能缺失，而是“语义、策略、接口命名仍偏实现态”，导致后续扩展时容易把相对观测、绝对观测、停车校准、求解器同步混在一起。

---

### Task 1: 固化三层架构语义与职责边界

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\焚诀.txt`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\docs\plans\2026-04-18-openart-global-measurement-implementation.md`

**Step 1: 写清三层定义**

- 在 `motion_model.h` 注释区和 `焚诀.txt` 中明确：
  - `里程层`：编码器/速度积分，仅负责连续传播，不直接定义最终生效位姿。
  - `观测层`：视觉/人工复位/全局校验，只负责提供外部观测，不直接控制上层。
  - `状态层`：`PoseObserver` 负责统一融合并发布唯一生效位姿。

**Step 2: 写清当前两类视觉观测**

- 明确：
  - `TrackMeasurement` = `CAR/VEC/TGT/DT`
  - `GlobalMeasurement` = `ABS:*` 或 `CHECK` 返回的全局格位
- 写清边界：
  - `VEC` 表示“相对当前任务目标还差多少”
  - `ABS` / `GRID` 表示“当前全局位置估计”

**Step 3: 写清唯一生效位姿接口**

- 在文档中明确新代码统一使用：
  - `motion_pose_get()`
  - `motion_pose_project_grid()`
- 不允许新逻辑绕过观测器，直接把视觉结果写成规划层真值。

**Step 4: 手工检查**

- 检查文档中是否已经能回答以下问题：
  - 编码器是不是主预测源？
  - 视觉是不是外部校正源？
  - `VEC` 是不是全局坐标？
  - 求解器读取的是不是统一发布位姿？

---

### Task 2: 把视觉测量类型从“数值分支”升级为“正式类型系统”

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`

**Step 1: 扩展测量类型与来源定义**

- 保留现有 `VisionMeasurementType`，但改成更明确的两级语义：
  - `measurement_type`
  - `source_type`
- 建议新增枚举：

```c
typedef enum {
    POSE_MEAS_NONE = 0,
    POSE_MEAS_TRACK_TARGET = 1,
    POSE_MEAS_GLOBAL = 2
} PoseMeasurementType;

typedef enum {
    POSE_SOURCE_NONE = 0,
    POSE_SOURCE_ODOM_PREDICT = 1,
    POSE_SOURCE_VISUAL_REL_TARGET = 2,
    POSE_SOURCE_VISUAL_ABS_GRID = 3,
    POSE_SOURCE_MANUAL_RESET = 4
} PoseSourceType;
```

**Step 2: 调整 `VisionPoseMeasurement` 结构**

- 在现有结构中显式增加或重命名字段：
  - `measurement_type`
  - `source_type`
  - `confidence`
  - `delay_ms`
  - 后续可扩展 `flags`
- 目标是避免把“观测类型”和“来源类型”塞进一个 `source_type` 数字里。

**Step 3: 修改三个 builder 的赋值语义**

- `build_vision_measurement_from_vec()`：
  - `measurement_type = POSE_MEAS_TRACK_TARGET`
  - `source_type = POSE_SOURCE_VISUAL_REL_TARGET`
- `build_vision_measurement_from_abs()`：
  - `measurement_type = POSE_MEAS_GLOBAL`
  - `source_type = POSE_SOURCE_VISUAL_ABS_GRID`
- `build_vision_measurement_from_grid()`：
  - `measurement_type = POSE_MEAS_GLOBAL`
  - `source_type = POSE_SOURCE_VISUAL_ABS_GRID`

**Step 4: 保持兼容实现**

- 本任务不改融合数学，不改串口协议，不改求解器。
- 只先把类型表达清楚，让后续策略改造不再依赖魔法数字。

**Step 5: 手工检查**

- 检查所有 builder 是否都能构造出“类型明确”的测量。
- 检查 `pose_observer_apply_vision()` 里是否还存在仅靠 `source_type == ...` 猜语义的代码。

---

### Task 3: 把观测器融合策略按类型制度化

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`

**Step 1: 抽出测量策略解析函数**

- 从 `pose_observer_apply_vision()` 中抽出类似函数：

```c
static void resolve_measurement_policy(const VisionPoseMeasurement *meas,
                                       float *max_correction_cm,
                                       uint16_t *effective_delay_ms,
                                       float *effective_confidence);
```

- 该函数按 `measurement_type + source_type` 决定：
  - 限幅阈值
  - 延迟模型
  - 最终置信度

**Step 2: 保持当前默认策略不变**

- `TrackMeasurement` 继续使用较小修正限幅，保持运动中纠偏稳健。
- `GlobalMeasurement` 继续使用较大修正限幅，用于停车校验、重定位、离散同步。
- 第一版不引入复杂卡尔曼权重，只把当前规则从硬编码改成显式策略。

**Step 3: 增加适用场景门控**

- 建议增加轻量门控函数，例如：
  - `pose_observer_can_apply_track_measurement(...)`
  - `pose_observer_can_apply_global_measurement(...)`
- 目标：
  - `TrackMeasurement` 在目标一致、帧龄合理、运动上下文成立时才允许应用
  - `GlobalMeasurement` 在数据新鲜时可用于校验、停车、失配处理

**Step 4: 为日志增加类型语义**

- 在融合成功或拒绝时打印：
  - 测量类型
  - 来源
  - 置信度
  - 延迟
  - 限幅前后残差
- 方便现场判断“是数据不对，还是策略拒绝了它”。

**Step 5: 手工检查**

- 检查移动中 `TrackMeasurement` 是否仍然工作。
- 检查 `verify_position_with_openmv()` / `calibrate_position_with_openart()` 是否仍可优先消费 `GlobalMeasurement`。
- 检查策略变化没有改变“编码器主预测、视觉做校正”的基本关系。

---

### Task 4: 把视觉入口按场景拆成显式 ingress，而不是分散在流程里

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\serial_uart.c`

**Step 1: 为两类视觉观测定义显式入口**

- 建议新增：

```c
int pose_observer_ingest_track_measurement(int target_row, int target_col, uint32_t now_tick_ms);
int pose_observer_ingest_global_measurement(uint32_t now_tick_ms, VisionPoseMeasurement *out_meas);
```

- 让 `try_apply_live_visual_update()`、`verify_position_with_openmv()`、`calibrate_position_with_openart()` 不再直接拼装零散细节。

**Step 2: 保留现有串口协议**

- `serial_uart.c` 继续解析：
  - `CAR/VEC/TGT/DT`
  - `ABS:*`
- 本任务不改文本协议，只把 MCU 端消费路径集中起来。

**Step 3: 梳理当前三个消费场景**

- 移动中纠偏：
  - 优先走 `TrackMeasurement`
- 停车校准：
  - 优先走 `GlobalMeasurement`
  - 无新鲜 ABS 时回退 `TrackMeasurement`
- 初始校验/重定位：
  - 优先走 `GlobalMeasurement`

**Step 4: 消除重复逻辑**

- 把以下重复判断集中复用：
  - 新帧去重
  - 帧龄判断
  - 置信度下限
  - 目标一致性
  - 更新 `s_last_live_global_seq` / `s_last_live_visual_seq`

**Step 5: 手工检查**

- 检查不同场景是否还需要了解串口全局变量细节。
- 检查后续若新增视觉帧类型，是否只需扩展 ingress 而不是改多处流程代码。

---

### Task 5: 把求解器同步升级为正式状态机接口

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\semantic_solver_port.cpp`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\semantic_solver_port.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\焚诀.txt`

**Step 1: 保留当前三态作为第一版核心**

- 当前已有：
  - `SOLVER_POSE_SYNC_NO_CHANGE`
  - `SOLVER_POSE_SYNC_SOFT_SYNC`
  - `SOLVER_POSE_SYNC_DESYNC`
- 第一版不改变阈值策略：
  - `0 格偏差` -> 继续执行
  - `1 格偏差` -> 允许同步
  - `>1 格偏差` -> 立即中止并重规划

**Step 2: 为后续状态机预留扩展**

- 把同步结果枚举和处理分支组织成更清晰接口，后续可扩展：
  - `SYNC_OK`
  - `SYNC_SOFT_SHIFT`
  - `SYNC_HARD_DESYNC`
  - `SYNC_WAIT_RELOCALIZE`

- 第一阶段可以只先完成命名和处理函数拆分，不必一次把所有状态都激活。

**Step 3: 增加“动作建议”而不下沉高频控制**

- 求解器状态机只负责离散动作建议，例如：
  - 继续
  - 更新 `player`
  - 中止当前计划
  - 等待重定位
- 明确禁止让求解器直接参与连续速度控制。

**Step 4: 日志中补齐上下文**

- 在 `SOFT_SYNC` / `DESYNC` 时输出：
  - 期望格
  - 实际格
  - 是否有新鲜 `GlobalMeasurement`
  - `abs age/conf/rx/applied`

**Step 5: 手工检查**

- 检查同步逻辑是否仍完全建立在 `motion_pose_project_grid()` 上。
- 检查求解器没有重新拿回高频连续位姿控制权。

---

### Task 6: 只做低风险验证，不做“临时见效”的激进调参

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\焚诀.txt`
- Optional: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\docs\plans\2026-04-18-layered-localization-architecture.md`

**Step 1: 先验证语义不回退**

- 检查以下三条是否仍成立：
  - 里程层仍是主预测源
  - 观测层仍是外部观测源
  - 状态层仍是唯一生效位姿发布口

**Step 2: 验证三类典型场景**

- 运动中接近目标：
  - `TrackMeasurement` 应持续纠偏
- 停车后校准：
  - `GlobalMeasurement` 应优先应用
- 求解器执行后偏格：
  - 只允许离散同步或中止，不允许求解器接管连续导航

**Step 3: 记录拒绝的改法**

- 明确不做：
  - 把 `VEC/TGT` 强行解释成全局任意时刻定位
  - 让求解器直接驱动高频连续控制
  - 为了短期看起来更稳而混淆相对观测与绝对观测

**Step 4: 形成实施顺序**

- 推荐顺序：
  1. 文档与类型系统
  2. 观测器策略显式化
  3. ingress 收口
  4. 求解器状态机化

---

## Recommended First Slice

如果这轮只做一件事，优先执行 **Task 2 + Task 3 的第一版**：

- 先把 `TrackMeasurement` / `GlobalMeasurement` 和 `source_type` 显式化。
- 再把 `pose_observer_apply_vision()` 的限幅、延迟、置信度逻辑抽成按类型解析的策略函数。

这样做的收益最大：

- 不破坏现有运动闭环。
- 立刻让“相对观测”和“绝对观测”在代码语义上分家。
- 给后续停车校准、全局重定位、求解器失配状态机留出稳定扩展点。

## Non-Goals For This Iteration

- 不重写 `update_position()` 主预测链路。
- 不把求解器改成连续导航器。
- 不为了短期效果去调大视觉权重掩盖语义问题。
- 不删除现有 `CAR/VEC/TGT/DT` 兼容链路。
