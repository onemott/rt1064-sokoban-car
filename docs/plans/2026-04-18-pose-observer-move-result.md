# Pose Observer Move Result Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 让位姿观测器在“底盘悬空但视觉位置不变”的场景下持续以视觉为真实全局位置基准工作，并让 `move_to_position()` / `move_to_grid()` / 上层求解链显式返回成功或失败状态。

**Architecture:** 保持“编码器做预测、视觉做纠偏”的现有观测器结构不变，只把移动闭环从“内部自行 break 的黑箱”改成“有结果枚举、有开关宏、有上层消费结果”的显式状态机。底层 `move_to_position()` 负责收敛判断、可选的超时/卡死退出、视觉保持判据和结果枚举；`move_to_grid()`、`move_by_string()`、`execute_plan_step_by_step()` 与离开发车区线程继续向上传递结果，不再隐式吞掉失败原因。

**Tech Stack:** RT-Thread C, C++, MCU 位姿观测器, OpenMV/UART 视觉跟踪协议

---

### Task 1: 固化目标行为与结果语义

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\焚诀.txt`

**Step 1: 定义移动结果枚举**

- 在 `motion_model.h` 新增统一结果枚举，例如：
  - `MOVE_RESULT_REACHED`
  - `MOVE_RESULT_VISUAL_LOCKED_NOT_REACHED`
  - `MOVE_RESULT_TIMEOUT`
  - `MOVE_RESULT_STUCK`
  - `MOVE_RESULT_ABORTED`
  - `MOVE_RESULT_INVALID_TARGET`
- 要求语义清晰：`REACHED` 表示当前生效位姿到点；`VISUAL_LOCKED_NOT_REACHED` 表示视觉持续锁住真实位置，底盘在动但位姿没有靠近目标。

**Step 2: 定义移动行为开关宏**

- 在 `motion_model.h` 为以下行为增加集中宏：
  - 是否启用总超时退出
  - 是否启用卡死退出
  - 是否启用“视觉锁定但未收敛”的判定
  - 视觉锁定判据窗口长度、最小视觉帧数、最小位置变化量阈值
- 默认值按“你当前的观察诉求”配置：
  - 先允许关闭超时和卡死退出
  - 开启“视觉锁定但未收敛”的失败判定

**Step 3: 写入行为定义文档**

- 在 `焚诀.txt` 明确写出：
  - 视觉位置是全局真实位置基准
  - 视觉不变时，`observer_pose/current_position` 不应随编码器长期漂移
  - 底盘可持续输出速度，但最终必须返回明确结果

### Task 2: 把 `move_to_position()` 改为显式结果状态机

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`

**Step 1: 修改函数签名**

- 将：

```c
void move_to_position(float target_x, float target_y);
```

- 改为：

```c
MoveResult move_to_position(float target_x, float target_y);
```

- 并同步更新头文件声明。

**Step 2: 保留现有控制主循环**

- 不改已有主干逻辑：
  - `try_apply_live_visual_update()`
  - `motion_pose_get()`
  - `err_x/err_y`
  - `global_to_robot_vel()`
  - `joystick_vel.vx/vy/omega`
- 避免一边改行为一边重写控制器，降低回归风险。

**Step 3: 将退出路径改成显式 result**

- 现在的 `break` 点全部改成设置 `MoveResult result` 后统一退出：
  - 到点收敛：`MOVE_RESULT_REACHED`
  - 总超时：`MOVE_RESULT_TIMEOUT`
  - 卡死：`MOVE_RESULT_STUCK`
  - 目标非法或前置条件不成立：`MOVE_RESULT_INVALID_TARGET`
- 循环结束后统一停车、`update_motion_state()`、设置 `s_visual_hold_mode = 1`，最后 `return result`。

**Step 4: 为“视觉锁住位置”增加新判据**

- 在 `move_to_position()` 内增加一组观测变量：
  - 最近一次被实际应用的视觉帧号 `visual_debug_get_last_applied_seq()`
  - 一个窗口内的 `pose->x_cm/y_cm` 变化量
  - 一个窗口内的 `openmv_car_row/col/dr/dc`
  - 到目标的误差是否持续大于 `POS_TOLERANCE`
- 判定思路：
  - 如果视觉应用帧在持续更新
  - 且视觉目标 `openmv_car_target_row/col` 与当前目标一致
  - 且在连续窗口里 `pose->x_cm/y_cm` 变化量很小
  - 且到目标误差始终明显不为 0
  - 则判定为 `MOVE_RESULT_VISUAL_LOCKED_NOT_REACHED`
- 这样可以满足“悬空时持续观察一段时间，然后自动稳定为失败状态”，而不是靠硬超时粗暴结束。

**Step 5: 让超时/卡死退出可屏蔽**

- 将以下逻辑包到宏开关下：
  - `current_tick - start_tick > ...`
  - `current_tick - last_move_tick > ...`
- 注意要求：
  - 不是删除逻辑，而是宏控制启用/禁用
  - 关闭时仍保留日志统计变量，方便后续重新打开

### Task 3: 让 `move_to_grid()` 和 `move_by_string()` 传递失败

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`

**Step 1: 修改 `move_to_grid()` 签名**

- 将：

```c
void move_to_grid(int row, int col);
```

- 改为：

```c
MoveResult move_to_grid(int row, int col);
```

- 直接返回 `move_to_position()` 的结果。

**Step 2: 修改 `move_by_string()` 签名**

- 将：

```c
void move_by_string(const char* cmd_str);
```

- 改为：

```c
MoveResult move_by_string(const char* cmd_str);
```

- 在内部逐段执行时：
  - 只要某次 `move_to_grid()` 非 `MOVE_RESULT_REACHED`
  - 立刻停止后续动作并上抛结果

**Step 3: 保持兼容日志**

- 当 `move_by_string()` 提前失败时，打印一次统一日志：
  - 当前段方向
  - 目标格
  - 失败结果枚举名

### Task 4: 改造求解器调用点，禁止吞掉底层失败

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\semantic_solver_port.cpp`

**Step 1: 在 `execute_plan_step_by_step()` 接入移动结果**

- 当前调用点：
  - `move_to_position(target_physical_x, target_physical_y);`
  - `move_by_string(move_str);`
- 改为：
  - 保存返回值
  - 非 `MOVE_RESULT_REACHED` 时，更新 `last_action_status`
  - 直接 `return false`

**Step 2: 区分“位姿不同步”和“移动失败”**

- 保留现有 `sync_solver_position_from_observer()` 逻辑
- 但先判断移动函数结果，再判断格点同步
- 这样日志可以区分：
  - 是运动阶段已经失败
  - 还是运动结束后投影格点与规划格点不同步

**Step 3: Phase0 手动调试接入失败原因**

- `Phase0` 首个观测点失败时：
  - `semantic_manual_state` 切到 `ERROR` 或单独的失败态
  - `rt_kprintf` 打出具体 `MoveResult`
- 避免当前只看到笼统的 `Pose desync`。

### Task 5: 改造离开发车区线程，避免启动阶段吞掉失败

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\serial_uart.c`

**Step 1: 接住离开发车区返回值**

- 当前代码：

```c
move_to_position(target_x, target_y);
move_stop();
```

- 改为：
  - 保存 `MoveResult`
  - 只有 `MOVE_RESULT_REACHED` 时按原流程继续 `REMAP + REQ:MAP`
  - 否则打印失败原因并决定是否仍允许人工继续

**Step 2: 保持现有发车区状态语义**

- 失败时不要误置：
  - `start_zone_offset_time_ms = 1`
- 否则系统会以为“已经完成离开发车区”，后续地图链路会被错误放行。

### Task 6: 增加结果字符串与调试显示

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\USER\src\main.c`

**Step 1: 新增结果转字符串函数**

- 在 `motion_model.c` 增加：

```c
const char* move_result_name(MoveResult result);
```

- 用于串口日志和屏幕调试显示。

**Step 2: 暴露最近一次移动结果**

- 新增一个只读调试变量或 getter：
  - `move_debug_get_last_result()`
- 让主循环屏幕可显示最近一次移动状态。

**Step 3: 在屏幕中加最小必要信息**

- 在 `main.c` 的调试区增加一行，例如：
  - `MOVE:REACHED`
  - `MOVE:VIS_LOCK_FAIL`
  - `MOVE:TIMEOUT`
- 不新增大段刷屏，避免影响现有信息密度。

### Task 7: 做最小验证闭环

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\焚诀.txt`
- Optional: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Vision_MCU_Interaction_Doc.md`

**Step 1: 正常落地移动验证**

- 场景：
  - 车辆放地
  - `KEY5` 离开发车区
  - `KEY4` 启动 Phase0
- 期望：
  - 第一个目标点可正常到达
  - 返回 `MOVE_RESULT_REACHED`
  - 手动调试停在 `PHASE0_READY`

**Step 2: 悬空视觉锁定验证**

- 场景：
  - `KEY5` 后拿到地图
  - 把车浮空
  - `KEY4` 启动 Phase0
- 期望：
  - 底盘持续输出运动命令
  - `RX/AP` 持续更新
  - `observer_pose/current_position` 不被编码器长期带走
  - 经过窗口判定后返回 `MOVE_RESULT_VISUAL_LOCKED_NOT_REACHED`

**Step 3: 回退验证**

- 重新打开超时/卡死宏
- 确认：
  - 老的安全退出链路仍可工作
  - 不会因为新结果枚举导致系统卡死在死循环中

### Task 8: 编译与联调收尾

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\semantic_solver_port.cpp`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\serial_uart.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\USER\src\main.c`

**Step 1: 解决所有签名变更编译错误**

- 重点检查：
  - C/C++ 交叉声明
  - 头文件签名一致性
  - 调用点返回值未处理警告

**Step 2: 检查调试输出是否足够但不过量**

- 保证能定位：
  - 当前目标格
  - 最近视觉应用帧
  - 最近一次 `MoveResult`
- 避免循环内频繁大日志导致串口堵塞。

**Step 3: 更新经验文档**

- 在 `焚诀.txt` 记录：
  - 新增宏
  - 新增结果枚举
  - 悬空验证方法
  - 如何通过 `RX/AP/MOVE` 判断视觉是否真正约束住观测器

### 实施顺序建议

1. 先定义 `MoveResult` 和宏，不改控制算法
2. 只改 `move_to_position()`，让它能返回明确结果
3. 再改 `move_to_grid()` / `move_by_string()`
4. 最后改 `semantic_solver_port.cpp` 与 `serial_uart.c` 调用点
5. 收尾时再补 `main.c` 调试显示与 `焚诀.txt`

### 风险与控制

- **风险 1：** 如果只关闭超时/卡死，不增加“视觉锁定失败”判据，悬空场景可能永久循环  
- **控制：** 新方案中必须先落地 `MOVE_RESULT_VISUAL_LOCKED_NOT_REACHED`

- **风险 2：** 如果 `AP` 不增长，系统仍可能退化为纯编码器推进  
- **控制：** 在失败日志中强制打印 `RX/AP/TGT`

- **风险 3：** 离开发车区线程若继续吞失败，会让后续地图与求解链路进入伪完成状态  
- **控制：** 将 `start_zone_offset_time_ms` 的置位严格绑定到 `MOVE_RESULT_REACHED`

- **风险 4：** 签名改动会波及 C/C++ 边界  
- **控制：** 先统一改头文件，再逐个修调用点，最后做一次全量编译

### 预计落地结果

- 悬空且视觉位置不变时，观测器主通道的 `POS X/Y` 不再被编码器长期错误推进
- `move_to_position()` 不再是“自己停了但上层不知道为什么”，而是明确返回成功或失败
- `Phase0` 与发车区平移链路能准确区分“真的到点”“视觉锁死未到点”“传统超时/卡死”

Plan complete and saved to `docs/plans/2026-04-18-pose-observer-move-result.md`. Two execution options:

**1. Subagent-Driven (this session)** - I dispatch fresh subagent per task, review between tasks, fast iteration

**2. Parallel Session (separate)** - Open new session with executing-plans, batch execution with checkpoints

**Which approach?**
