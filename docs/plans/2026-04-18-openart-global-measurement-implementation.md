# OpenART Global Measurement Full-Chain Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 在不破坏现有 `CAR/VEC/TGT/DT` 目标相关闭环的前提下，补齐“视觉端输出 + MCU端接收 + 观测器融合 + 求解器使用”的全链路两阶段方案，让系统同时具备 `TrackMeasurement` 与 `GlobalMeasurement` 两类视觉观测能力。

**Architecture:** 当前系统已经有一条成熟链路：视觉端输出离散格位 `CAR` 与目标相关连续偏差 `VEC+TGT`，MCU 端用它做目标收敛。此次方案不推翻旧链路，而是新增一条与之正交的 `GlobalMeasurement` 链路。第一阶段先让 OpenART 稳定输出全局连续观测并保持协议兼容；第二阶段再让 MCU 端在 `serial_uart.c`、`motion_model.c`、`semantic_solver_port.cpp` 中接收、分类、融合和使用这类观测。

**Tech Stack:** OpenMV MicroPython, UART 文本协议, `openart地图识别端.py`, `Project/CODE/serial_uart.c`, `Project/CODE/motion_model.c`, `Project/CODE/motion_model.h`, `Project/CODE/semantic_solver_port.cpp`

---

## 阶段划分

### 第一阶段：视觉端输出能力补齐

目标：
- 在 `openart地图识别端.py` 中新增 `GlobalMeasurement` 报文
- 保留现有 `CAR/VEC/TGT/DT` 不变
- 不要求 MCU 端立即消费新报文

阶段完成标准：
- 串口中能稳定看到 `ABS:*` 与 `CAR/VEC/TGT/DT` 并行输出
- 旧有 `TRACK/CHECK/CLEAR_TARGET/REMAP` 流程不受影响

### 第二阶段：MCU 端接收、融合与使用

目标：
- `serial_uart.c` 解析并缓存 `ABS:*`
- `motion_model.c` 将 `ABS:*` 作为 `GlobalMeasurement` 接入观测器
- `semantic_solver_port.cpp` 在合适场景下使用全局观测做离散同步与重定位辅助

阶段完成标准：
- MCU 端能区分 `TrackMeasurement` 与 `GlobalMeasurement`
- 观测器在移动中优先使用 `TrackMeasurement`，在重定位/校验/同步中可使用 `GlobalMeasurement`
- 求解器保持离散层职责，不下沉为高频连续导航层

---

## 第一阶段：视觉端

### Task 1: 固化协议与数据语义

**Files:**
- Modify: `openart地图识别端.py`
- Modify: `焚诀.txt`

**Step 1: 明确双报文并行策略**

保留现有目标相关观测报文：

```text
CAR:r,c;VEC:dr,dc;TGT:tr,tc;DT:ms
```

新增全局绝对观测报文：

```text
ABS:%.2f,%.2f;CAR:%d,%d;DT:%d;CONF:%.2f
```

语义定义：
- `CAR/VEC/TGT/DT`：`TrackMeasurement`
- `ABS:*`：`GlobalMeasurement`
- 两类报文可以同帧并行发送，但不能互相替代

**Step 2: 明确兼容边界**

要求：
- 不删除旧报文
- 不改变 `TRACK/CHECK/CLEAR_TARGET/REMAP` 现有控制协议
- 第一阶段 MCU 端即使完全忽略 `ABS:*`，旧链路也必须继续工作

**Step 3: 在文档中补充边界说明**

在 `焚诀.txt` 或同等说明文档中补充：
- `TrackMeasurement` 与 `GlobalMeasurement` 的区别
- 为什么 `VEC` 不是全局位置
- 为什么 `ABS:*` 是新增正交通道

**Step 4: 手工检查**

检查项：
- 文档是否明确区分两类观测
- 协议是否保持完全向后兼容

### Task 2: 抽取连续全局位置计算

**Files:**
- Modify: `openart地图识别端.py`

**Step 1: 抽出公共辅助函数**

建议新增：

```python
def measure_car_global_center(best_blob_cx, best_blob_cy, map_corners):
    center = point_to_center_grid_coords(best_blob_cx, best_blob_cy, map_corners)
    if not center:
        return None
    car_center_row, car_center_col = center
    return car_center_row, car_center_col
```

**Step 2: 明确离散与连续的关系**

要求：
- `car_final_row/car_final_col` 继续表示离散落格
- `car_center_row/car_center_col` 表示连续全局格中心坐标
- `VEC` 与 `ABS:*` 共享同一份连续测量结果

**Step 3: 保留旧 `VEC` 语义**

现有逻辑保持不变：

```python
target_center_row = target_row + 1.0
target_center_col = target_col + 1.0
err_row = target_center_row - car_center_row
err_col = target_center_col - car_center_col
```

**Step 4: 手工检查**

检查项：
- 连续位置只计算一次
- `VEC` 与 `ABS:*` 共用同一几何结果
- 异常分支不产生半有效状态

### Task 3: 增加全局观测置信度

**Files:**
- Modify: `openart地图识别端.py`

**Step 1: 新增轻量置信度函数**

建议新增：

```python
def estimate_global_measurement_confidence(car_blob_rect, map_corners, car_center_row, car_center_col):
    conf = 1.0
    if not car_blob_rect:
        return 0.0
    if not map_corners or len(map_corners) != 4:
        return 0.0
    if car_center_row < 0.5 or car_center_row > RawGrid_rows + 0.5:
        conf *= 0.5
    if car_center_col < 0.5 or car_center_col > RawGrid_cols + 0.5:
        conf *= 0.5
    return conf
```

**Step 2: 第一版只做保守规则**

只考虑：
- 小车 blob 是否存在
- `map_corners` 是否有效
- 连续位置是否落在合理范围

暂不引入复杂评分模型。

**Step 3: 增加日志**

新增 `ABS` 前缀日志，例如：

```python
log_event("ABS", "row=%.2f col=%.2f conf=%.2f car=(%d,%d)" % (...))
```

要求：
- 仅在变化时或低频输出
- 不导致刷屏

**Step 4: 手工检查**

检查项：
- 无效观测时不发送 `ABS:*`
- 置信度不会因单帧抖动剧烈跳变

### Task 4: 发送 `GlobalMeasurement` 报文

**Files:**
- Modify: `openart地图识别端.py`

**Step 1: 增加协议开关**

建议新增：

```python
ENABLE_ABS_MEASUREMENT = True
ABS_MEASUREMENT_MIN_CONFIDENCE = 0.30
```

**Step 2: 增加报文格式化函数**

建议新增：

```python
def build_abs_output(car_center_row, car_center_col, car_final_row, car_final_col, frame_dt_raw_ms, conf):
    return "ABS:%.2f,%.2f;CAR:%d,%d;DT:%d;CONF:%.2f\n" % (
        car_center_row, car_center_col,
        car_final_row, car_final_col,
        frame_dt_raw_ms, conf)
```

**Step 3: 在 `STATE_TRACKING` 中并行发送**

推荐顺序：

```python
if ENABLE_ABS_MEASUREMENT and abs_conf >= ABS_MEASUREMENT_MIN_CONFIDENCE:
    uart.write(abs_output_str)
uart.write(track_output_str)
```

要求：
- `ABS:*` 不依赖 `active_track_target`
- `ABS:*` 不依赖 `pending_check_target`
- `CAR/VEC/TGT/DT` 路径保持原样

**Step 4: 手工检查**

检查项：
- 有目标时：同帧同时看到 `ABS:*` 与 `CAR/VEC/TGT/DT`
- 无目标时：仍能输出 `ABS:*`
- `CHECK` 模式不受影响
- 关闭开关时旧链路完全不变

---

## 第二阶段：MCU 端

### Task 5: 在串口层接收 `GlobalMeasurement`

**Files:**
- Modify: `Project/CODE/serial_uart.c`
- Modify: `Project/CODE/serial_uart.h`（如需导出新状态）

**Step 1: 设计 MCU 侧报文解析格式**

新增解析目标：

```text
ABS:6.12,8.04;CAR:5,7;DT:83;CONF:0.92
```

需要解析出的字段：
- `abs_row_f`
- `abs_col_f`
- `abs_car_row`
- `abs_car_col`
- `abs_dt_ms`
- `abs_conf`

**Step 2: 增加全局变量或状态结构**

建议新增一组独立变量，不复用现有 `openmv_car_*`：

```c
float openmv_abs_row = 0.0f;
float openmv_abs_col = 0.0f;
int openmv_abs_car_row = -1;
int openmv_abs_car_col = -1;
int openmv_abs_dt_ms = 0;
float openmv_abs_conf = 0.0f;
volatile uint32_t openmv_abs_update_seq = 0;
volatile uint32_t openmv_abs_update_tick_ms = 0;
```

要求：
- 与现有 `CAR/VEC/TGT/DT` 状态彻底分离
- 不覆盖现有 `openmv_car_row/openmv_car_col/openmv_car_dr/openmv_car_dc`

**Step 3: 在 `openmv_feed_byte()` 中新增 `ABS:` 分支**

要求：
- 成功解析时更新 `openmv_abs_*`
- 失败时仅记录日志，不影响旧协议解析

**Step 4: 手工检查**

检查项：
- `ABS:*` 和 `CAR:*` 同时到来时互不覆盖
- 旧协议解析结果不变

### Task 6: 在运动模型中接入 `GlobalMeasurement`

**Files:**
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/CODE/motion_model.c`

**Step 1: 明确使用场景**

原则：
- 正在 `move_to_position()` 过程中，优先使用 `TrackMeasurement`
- `verify_position_with_openmv()`、停车校准、重定位、求解器同步场景，可以优先使用 `GlobalMeasurement`

**Step 2: 增加从 `ABS:*` 构造全局测量的函数**

建议新增：

```c
int build_vision_measurement_from_abs(VisionPoseMeasurement *meas,
                                      float abs_row, float abs_col,
                                      int dt_ms, float conf,
                                      uint32_t now_tick_ms);
```

换算规则：
- `meas_x_cm = abs_col * GRID_X_UNIT`
- `meas_y_cm = abs_row * GRID_Y_UNIT`
- `source_type = VISION_MEAS_TYPE_GLOBAL_GRID`
- `confidence = conf`

注意：
- `ABS:` 后两个浮点数按顺序表示 `abs_row, abs_col`
- 其语义仍然是“格中心坐标系下的连续 row/col”，并且第 0 行/列中心记为 `1.0`
- MCU 侧换算时要与现有 `build_vision_measurement_from_grid()` 保持一致
- 不允许引入坐标系偏移混乱

**Step 3: 增加全局观测读取入口**

建议新增内部函数：

```c
static int try_build_live_global_measurement(VisionPoseMeasurement *meas, uint32_t now_tick_ms);
```

作用：
- 检查 `openmv_abs_update_seq`
- 检查 `openmv_abs_update_tick_ms`
- 检查 `openmv_abs_conf`
- 构造可供观测器使用的 `GlobalMeasurement`

**Step 4: 将 `GlobalMeasurement` 接入非目标场景**

优先接入场景：
- `verify_position_with_openmv()`
- `calibrate_position_with_openart()`
- 将来的独立重定位入口

第一版不建议直接在 `move_to_position()` 主循环里让 `GlobalMeasurement` 抢占 `TrackMeasurement`。

**Step 5: 手工检查**

检查项：
- `TrackMeasurement` 仍然主导移动目标收敛
- `GlobalMeasurement` 不会在移动途中抢写目标相关观测
- 停车校准和位置校验能使用全局观测

### Task 7: 在求解器中使用离散级全局同步

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Step 1: 明确求解器职责**

保持原则：
- 求解器仍然是离散层
- 不接管高频连续导航
- 只关心“当前在哪个格”和“是否已失配到应当停下重规划”

**Step 2: 优先使用融合后位姿做投影**

沿用现有 `motion_pose_project_grid()` 路径，不新增第二套求解器定位源。

如果第二阶段 `GlobalMeasurement` 已成功并入观测器，则求解器天然通过融合后位姿间接受益。

**Step 3: 保持三态语义**

继续使用：
- `0格偏差`：继续执行
- `1格偏差`：软同步 `player`
- `>1格偏差`：判定计划失配，停下并重规划

**Step 4: 增加必要日志**

要求：
- 区分 `soft-sync` 和 `desync`
- 若未来需要，可在日志中补充“最近一次全局观测是否有效”

**Step 5: 手工检查**

检查项：
- 求解器不会被改成高频导航模块
- 同步语义仍然稳定

---

## 联调与验收

### Task 8: 视觉端与 MCU 端联调

**Files:**
- Verify: `openart地图识别端.py`
- Verify: `Project/CODE/serial_uart.c`
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `焚诀.txt`

**Step 1: 串口抓包验证**

期望同帧看到：

```text
ABS:6.12,8.04;CAR:5,7;DT:83;CONF:0.92
CAR:5,7;VEC:-0.12,-0.04;TGT:5,7;DT:83
```

**Step 2: 分场景验收**

分别验证：
- 无目标跟踪时：视觉端仍能发 `ABS:*`
- 有 `TRACK` 时：视觉端同时发 `ABS:*` 与 `CAR/VEC/TGT/DT`
- `CHECK` 时：`$MATCH$/$MISMATCH$` 逻辑不变
- `REMAP` 后：旧目标状态清空，不残留旧观测
- MCU 忽略 `ABS:*` 时：旧链路完全不变
- MCU 接入 `ABS:*` 后：停车校准/位置校验可读到全局观测

**Step 3: 文档更新**

在 `焚诀.txt` 中补充：
- 双测量链路定义
- 视觉端与 MCU 端各自职责
- 何时使用 `TrackMeasurement`
- 何时使用 `GlobalMeasurement`

**Step 4: 最终回归**

重点回归：
- 地图稳定提交逻辑未受影响
- 小车离散格识别未受影响
- 原有基于 `VEC` 的目标相关闭环未受影响
- 新增 `ABS:*` 不会导致旧串口解析混乱
