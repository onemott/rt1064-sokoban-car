# Motion Profile And Control Refactor Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 为“发车区出发到首点、以及后续格点移动”补上可解释的速度规划层，让小车具备可观察的缓起步、基于剩余距离的减速和更稳定的到点停车，同时保持现有位姿观测器、姿态保持和轮速内环结构不被一次性推翻。

**Architecture:** 保留现有三层控制骨架: `move_to_position_internal()` 做上层闭环、`SysAnglePID_Control()` 做姿态保持、`PID_thread_entry_1()` 做 5ms 轮速内环。新增一个轻量“段级运动规划层”，先只对单段直线/连续坐标移动生效: 根据剩余距离生成标量速度上限，再由位置环只负责方向和小误差修正。第一阶段优先做梯形速度规划和制动速度约束，不直接上全路径 S 曲线，避免高风险重构。

**Tech Stack:** RT-Thread C/C++, RT1064 MCU, 麦克纳姆底盘, 编码器轮速内环, IMU 姿态环, Pose Observer, OpenMV/UART 视觉定位

---

### Task 1: 预清理参数与单位语义

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`

**Step 1: 清理重复宏与注释漂移**

- 在 `motion_model.h` 删除重复的 `MAX_ACC_LINEAR` 宏定义，只保留一处权威定义。
- 把当前“经验说明”类注释改成“事实 + 单位 + 影响”的格式，避免后续再出现多个注释版本互相打架。
- 明确标出以下量的单位语义:
  - `current_position.x/y`
  - `GRID_X_UNIT / GRID_Y_UNIT`
  - `joystick_vel.vx/vy`
  - `MAX_ACC_LINEAR / MAX_ACC_ANGULAR`

**Step 2: 增加控制周期常量的单一真源**

- 在 `motion_model.h` 新增或整理下列周期常量，避免散落在中断和线程中:
  - `CONTROL_LOOP_DT` 继续作为 5ms 轮速环节拍
  - `ANGLE_LOOP_DT` 明确为 20ms
  - `MOVE_OUTER_LOOP_DT_MS` 明确为 `move_to_position_internal()` 的线程节拍
- 不改行为，只把周期定义集中起来，便于后续速度规划和日志统一引用。

**Step 3: 构建前确认清理不引入行为变化**

Run:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -b 'd:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\MDK\RT106X.uvprojx' -j0
```

Expected:
- 工程可编译
- 不新增宏重复定义或声明冲突

**Step 4: 记录一次基线现象**

- 在当前固件上记录三段基线观感:
  - 发车区横移起步是否突兀
  - 末端 10cm 内是否有肉眼可见减速
  - 到点时是否有“阈值式急停”
- 将观察结果写入本次实施记录，作为后续对比基线。

### Task 2: 引入段级运动规划数据结构

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`

**Step 1: 新增规划配置结构体**

- 在 `motion_model.h` 增加轻量配置结构，例如：

```c
typedef struct {
    float v_max;
    float a_acc;
    float a_dec;
    float arrive_speed;
    float min_profile_distance;
} MotionProfileConfig;
```

- 增加两套默认配置:
  - `g_profile_normal_move`
  - `g_profile_long_push`

**Step 2: 新增规划状态快照结构体**

- 在 `motion_model.h` 增加状态结构，例如：

```c
typedef struct {
    float start_x_cm;
    float start_y_cm;
    float total_dist_cm;
    float remain_dist_cm;
    float profile_speed_limit;
    uint8_t valid;
} MotionProfileState;
```

- 只保存当前单段运动需要的最小状态，不引入全局复杂轨迹对象。

**Step 3: 新增纯函数型速度上限计算器**

- 在 `motion_model.c` 新增一个静态 helper，例如：

```c
static float motion_profile_speed_limit(const MotionProfileConfig *cfg,
                                        float traveled_cm,
                                        float remain_cm);
```

- 该函数至少实现三件事:
  - 起步加速上限
  - 巡航速度上限
  - 制动距离约束 `v_stop = sqrt(2 * a_dec * remain)`

**Step 4: 先不接入主控制，只做可编译落地**

Run:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -b 'd:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\MDK\RT106X.uvprojx' -j0
```

Expected:
- 新结构体和 helper 已加入
- 主行为暂不变化

### Task 3: 将 `move_to_position_internal()` 改为“方向控制 + 速度规划”分责

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`

**Step 1: 在进入单段运动时初始化规划状态**

- 在 `move_to_position_internal()` 开始阶段记录:
  - 起点 `start_x/start_y`
  - 总路程 `total_dist`
  - 使用的 profile 配置
- 长推箱继续沿用 `g_is_long_push` 分流不同最大速度与减速度。

**Step 2: 将当前 `FF_DECEL` 逻辑替换为真实制动速度约束**

- 删除或废弃当前：

```c
float ff_speed = sqrtf(2.0f * FF_DECEL * dist);
```

- 改为:
  - 用 `motion_profile_speed_limit()` 输出本周期允许的标量速度上限
  - 不再让 `FF_DECEL = 0` 这种配置把整个减速行为短路掉

**Step 3: 让位置环只负责“方向”和“残余误差修正”**

- 保留 `err_x/err_y` 和 `global_to_robot_vel()` 主链。
- 但把速度生成改为两部分叠加:
  - 沿目标方向的主速度 `v_profile`
  - 小误差修正项 `v_trim = Kp * err + Kd * d_err`
- 最终速度幅值必须再受 `profile_speed_limit` 限制，而不是只受固定 `max_speed` 限制。

**Step 4: 保留到位阈值，但新增“低速到位”约束**

- 到位成功条件从“只看位置误差”改成“双条件”：
  - 位置误差小于 `POS_TOLERANCE`
  - 规划速度上限或当前命令速度已经足够低
- 目标是避免“高速穿进容差圈然后立即清零”的阈值式急停感。

**Step 5: 编译并检查关键路径**

Run:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -b 'd:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\MDK\RT106X.uvprojx' -j0
```

Expected:
- `move_to_position_internal()` 可编译
- 不新增未初始化变量或浮点函数声明问题

### Task 4: 保持姿态环和轮速内环不重构，只做边界整理

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\USER\src\isr.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\speed_control.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`

**Step 1: 用统一常量替换硬编码周期**

- 把 `isr.c` 中 `0.02`、`speed_control.c` 中隐式 5ms 依赖替换为统一宏或注释绑定。
- 不改变实际 PIT 周期配置，只提升可维护性。

**Step 2: 明确当前环路职责**

- 在代码注释中固定以下职责:
  - 位置外环: 只生成期望平移速度
  - 姿态环: 只生成 `omega` 补偿
  - 轮速内环: 只跟踪四轮 RPM
- 明确“速度规划”属于位置外环的上游，不属于轮速环。

**Step 3: 保持现有周期，不在第一阶段改频率**

- 第一阶段明确不修改:
  - 5ms 轮速内环
  - 20ms 姿态环
  - 约 20ms 的 `move_to_position_internal()` 节拍
- 只把它们文档化，避免一边改规划一边改周期导致定位困难。

### Task 5: 增加观测日志，验证速度曲线真的生效

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\USER\src\main.c`

**Step 1: 增加最小必要调试变量**

- 增加可选调试快照，至少包括:
  - `profile_speed_limit`
  - `remain_dist_cm`
  - `cmd_speed_mag`
  - `pose_speed_mag`
- 使用快照变量，避免屏幕显示时读到跨周期撕裂数据。

**Step 2: 屏幕或串口只展示“足够解释行为”的量**

- 优先显示:
  - 剩余距离
  - 当前速度命令
  - 规划速度上限
  - 到位判定状态
- 不要一次性塞过多底层变量，避免再次变成“看得到数据但看不出结论”。

**Step 3: 编译并确保显示逻辑不破坏主控制**

Run:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -b 'd:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\MDK\RT106X.uvprojx' -j0
```

Expected:
- 调试显示新增后仍能正常编译
- 不引入 `mini_vsnprintf` 已知不支持格式的回归

### Task 6: 先验证两段关键场景，再决定是否上 S 曲线

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\serial_uart.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\semantic_solver_port.cpp`

**Step 1: 验证发车区连续坐标横移**

- 场景:
  - `KEY5` 触发离开发车区
  - 观察起步是否比当前更柔和
  - 观察最后 10cm 内是否出现可见减速
- 记录结果:
  - 是否仍有突起步
  - 是否末端仍像硬刹
  - 是否有到点前抖动

**Step 2: 验证首个点位格点移动**

- 场景:
  - `KEY4` 启动 `Phase0`
  - 观察第一段 `move_by_string()` 直线段的加减速观感
  - 若路径有拐角，记录拐角前是否明显减速停顿

**Step 3: 判断是否需要第二阶段“拐角连续化”**

- 只有在以下条件同时成立时，才进入第二阶段:
  - 单段起步和末端减速已经满意
  - 仍然主要不满意的是拐角处停顿
- 第二阶段候选:
  - 相邻共线段合并
  - 拐角过渡速度
  - `Pure Pursuit` 或样条参考路径

### Task 7: 第二阶段预案，只在第一阶段达标后开启

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\semantic_solver_port.cpp`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.c`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`

**Step 1: 设计段间连续化接口**

- 为 `move_by_string()` 或 `execute_plan_step_by_step()` 预留“下一段方向预览”接口。
- 只传递最小信息:
  - 当前段目标
  - 下一段方向
  - 是否允许拐角保速

**Step 2: 仅在验证需要时实现**

- 如果第一阶段已经满足“可观察的缓起步、末端减速、稳定停车”，则本任务暂停，不做额外复杂化。
- 如果第一阶段仍存在“每段都停死”的体验问题，再进入连续路径策略。

**Step 3: 继续坚持小步验证**

- 每次只做一种连续化手段:
  - 先试共线段合并
  - 再试拐角减速
  - 最后才考虑切到 `Pure Pursuit`

### Task 8: 回归检查与参数收口

**Files:**
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\CODE\motion_model.h`
- Modify: `d:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\docs\plans\2026-04-19-motion-profile-and-control-refactor.md`

**Step 1: 只保留一套当前有效参数**

- 在 `motion_model.h` 收口并注释以下参数:
  - `v_max`
  - `a_acc`
  - `a_dec`
  - `POS_KP / POS_KD`
  - `POS_TOLERANCE`
- 删除阶段性试验留下的废参数和冲突注释。

**Step 2: 写入最终调参结论**

- 在本计划文档末尾追加实际结果:
  - 哪组参数最终采用
  - 主要改善了什么
  - 还剩什么问题未解决

**Step 3: 最终构建**

Run:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -b 'd:\Desktop\RTT1064V8\RTT1064V8_4-move-vision\Project\MDK\RT106X.uvprojx' -j0
```

Expected:
- 工程最终可编译
- 起步、末端减速和停车观感有明确改进
- 未破坏现有 Phase0 和发车区流程

---

## Implementation Notes (2026-04-19)

- 已完成 `motion_model.h` 的参数与周期整理：
  - 去掉了 `MAX_ACC_LINEAR` 的重复定义风险
  - 新增 `ANGLE_LOOP_DT`、`MOVE_OUTER_LOOP_DT_MS`、`MOVE_OUTER_LOOP_DT_S`
  - 明确了 `GRID_*` 为 cm、底盘速度命令为 m/s 语义
- 已完成段级速度规划数据结构落地：
  - `MotionProfileConfig`
  - `MotionProfileState`
  - `MotionProfileDebugSnapshot`
- 已在 `motion_model.c` 中新增速度上限计算器：
  - 基于已走距离的起步加速约束
  - 基于剩余距离的制动速度约束
  - 用虚拟起步距离避免 0 速起步卡住
- 已将 `move_to_position_internal()` 改为：
  - 用 profile 输出本周期速度上限
  - 用位置 PD 只做方向与残余误差修正
  - 用“位置容差 + 低速条件”联合判定到位
- 已保留原有 5ms 轮速内环和 20ms 姿态环，只替换硬编码周期为统一常量。
- 已增加调试观测口：
  - `motion_profile_debug_get()`
  - 主屏显示剩余距离、规划速度上限、命令速度和观测速度
- 已增加第二阶段接口预留：
  - `MoveSegmentPreview`
  - `move_set_segment_preview()`
  - `move_clear_segment_preview()`
  - 求解器执行层已在每段动作前写入下一段方向预览
- 当前 CLI 环境下 VS Code 诊断通过；Keil `UV4.exe` 命令行构建在本环境下返回进程错误码 `5999`，需要在本机 MDK 环境中做最终编译确认。
