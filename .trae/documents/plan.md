# 改造发车区出入动作（采用位置环与自定义距离）

## Current State Analysis (现状分析)
- 离开和返回发车区的平移运动目前使用的是基于时间的开环控制（如 `move_sideways` 和带坐标变换的 `move_omnidirectional`），这种控制方式容易受到电池电压、地面摩擦力等物理因素影响，导致动作不到位或产生累计误差。
- 系统运动控制库 `motion_model.c` 中已经实现了一套成熟闭环的位置控制逻辑（包含在 `move_to_grid` 函数内部），但目前与网格移动逻辑耦合，无法直接用于任意坐标点的移动。
- 在 `serial_uart.c` 的发车动作和 `semantic_solver_port.cpp` 的返回补偿中，依然使用的是硬编码的平移时间（如 `800ms`，速度 `0.5`），不便于直接自定义或调整实际移动的物理距离（cm）。

## Proposed Changes (改造方案)

### 1. 提取通用位置环控制函数 (`motion_model.c` & `motion_model.h`)
- **What**: 增加 `move_to_position(float target_x, float target_y)` 函数。
- **How**: 
  - 在 `motion_model.h` 中添加 `void move_to_position(float target_x, float target_y);` 的声明。
  - 在 `motion_model.c` 中，将 `move_to_grid` 函数内部的 `while(1)` 循环（包括超时检测、防卡死、PID计算以及调用 `global_to_robot_vel` 等核心逻辑）完整提取出来，放入新建的 `move_to_position` 函数中。
  - 重写 `move_to_grid(int row, int col)`，使其仅负责将网格行列转换为坐标 `target_x` 和 `target_y`，随后直接调用 `move_to_position`。

### 2. 自定义发车区平移距离变量 (`serial_uart.c`)
- **What**: 增加一个全局变量来控制移动距离。
- **How**: 在 `serial_uart.c` 顶部区域增加 `volatile float start_zone_distance_cm = 40.0f;` （默认设为40厘米，后续可根据实际场地修改）。

### 3. 改造离开发车区动作 (`serial_uart.c`)
- **What**: 将 `leave_start_zone_thread_entry` 中的开环时间平移改为闭环位置移动。
- **How**: 
  - 移除原有的 `move_speed`、`move_time_ms` 变量和 `move_sideways` 调用。
  - 根据 `SWITCH1` 状态决定横向位移量 `d_left`：向左发车为 `start_zone_distance_cm`，向右发车为 `-start_zone_distance_cm`。
  - 读取当前偏航角 `current_angle`，利用与底层 `global_to_robot_vel` 对应的逆坐标变换矩阵：
    `d_X = d_left * cos_a;`
    `d_Y = -d_left * sin_a;`
    计算出在全局坐标系下的目标点 `target_x = current_position.x + d_X` 和 `target_y = current_position.y + d_Y`。
  - 调用 `move_to_position(target_x, target_y)` 实现精准到位。
  - （保留 `start_zone_offset_time_ms = 1;` 赋值，确保兼容其他文件的状态检查逻辑）。

### 4. 改造返回发车区动作 (`semantic_solver_port.cpp`)
- **What**: 将关卡结束时的返回补偿动作改为闭环位置移动。
- **How**: 
  - 引入外部变量 `extern volatile float start_zone_distance_cm;` 和 `extern "C" void move_to_position(float target_x, float target_y);`。
  - 移除原有的 `move_omnidirectional` 及复杂的速度换算逻辑。
  - 根据 `start_zone_offset_direction` 的值决定返回时的反向位移量 `d_left`：原发车向左（1）则返回向右设为 `-start_zone_distance_cm`，原发车向右（2）则返回向左设为 `start_zone_distance_cm`。
  - 同样采用当前偏航角 `current_angle` 计算全局目标点 `target_x` 和 `target_y`。
  - 调用 `move_to_position(target_x, target_y)` 进行返回。

## Assumptions & Decisions (假设与决策)
- **坐标系转换正确性**：基于对 `global_to_robot_vel` 和底层轮式运动学模型的分析，采用上述的逆变换公式能够准确地将车身坐标系下的左右横移需求，转换到全局状态机（EKF/当前位置）认可的全局 `(X, Y)` 坐标上，使得 `move_to_position` 的 PID 控制能够产生正确的补偿。
- **向下兼容性**：虽然返回补偿不再使用时间变量，但保留了 `start_zone_offset_direction` 的状态机流转设计，确保与原有的流程无缝衔接。

## Verification Steps (验证步骤)
1. 编译并烧录代码，确保没有语法和链接错误。
2. 将小车置于发车区（无地图状态），拨动 `SWITCH1`，观察小车是否能平稳且精准地横移设定的距离（默认 40cm），然后进入请求建图状态。
3. 等待关卡解算并完成任务后，观察小车是否能在当前朝向下，精准横移相同的距离返回原始发车区位置。
4. 验证 `move_to_grid` 函数在寻路过程中的表现，确保提取 `move_to_position` 未影响正常的迷宫行走功能。