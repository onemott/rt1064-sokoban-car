# Tasks
- [x] Task 1: 定义位姿观测器的最小接口与数据边界
  - [x] SubTask 1.1: 在 `Project/CODE/motion_model.h` 中补充 `ObserverPose`、历史节点、视觉测量结构和基础访问接口声明。
  - [x] SubTask 1.2: 明确 `observer_pose`、`current_position`、`current_angle` 三者的职责边界，保证过渡期只有观测器写连续位姿镜像。
  - [x] SubTask 1.3: 为固定延迟 `VISUAL_DELAY_MS` 和可选真实 `delay_ms` 统一定义接入方式。

- [x] Task 2: 在 `motion_model.c` 中实现最小观测器核心
  - [x] SubTask 2.1: 实现初始化、reset、获取当前位姿、历史缓冲写入、历史索引查找和回放接口。
  - [x] SubTask 2.2: 基于现有编码器反解速度和 IMU 角度实现高频 `predict`，持续输出 `observer_pose`。
  - [x] SubTask 2.3: 实现视觉测量的延迟回查、历史节点校正和回放到当前时刻的逻辑。
  - [x] SubTask 2.4: 对视觉残差设置基础限幅或门控，避免单帧异常数据造成硬跳变。

- [x] Task 3: 安全改造现有运动控制层的位姿读取
  - [x] SubTask 3.1: 修改 `move_to_position`，使误差计算、到点判定和卡死检测读取 `observer_pose`，而不是裸 `current_position`。
  - [x] SubTask 3.2: 修改 `move_pure_pursuit`，使前视点定位、终点判定和卡死检测统一读取 `observer_pose`。
  - [x] SubTask 3.3: 保持原运动接口签名和目标点输入不变，不在运动过程中通过改目标点吸收误差。

- [x] Task 4: 安全改造视觉输入接口
  - [x] SubTask 4.1: 修改 `verify_position_with_openmv`，将视觉网格结果转为观测器测量输入，而不是直接重写 `current_position`。
  - [x] SubTask 4.2: 保留 `calibrate_position_with_openart` 的停车精校准用途，并在停稳后通过观测器 reset 实现强制对齐。
  - [x] SubTask 4.3: 在 `serial_uart.c` 中整理 `openmv_car_row/openmv_car_col/openmv_car_dr/openmv_car_dc/openmv_frame_dt_ms` 的来源和可用性，确保观测器可读取最新视觉测量。

- [ ] Task 5: 让规划层与观测器配合但不过度耦合
  - [x] SubTask 5.1: 保持 `semantic_solver_port.cpp` 继续输出固定目标点，不在运动中动态补偿目标点。
  - [x] SubTask 5.2: 在动作结束后的合适位置增加“按观测器投影结果同步离散网格位置”的接线点，减少规划状态与真实车体位置失配。
  - [ ] SubTask 5.3: 校验 Phase 0 前往首个箱子邻接点、确认模式、精校准这条链路与新观测器兼容。

- [ ] Task 6: 完成最小验证与回归检查
  - [x] SubTask 6.1: 检查 `motion_model.c`、`motion_model.h`、`serial_uart.c`、`semantic_solver_port.cpp` 的编译与诊断状态。
  - [ ] SubTask 6.2: 验证“无视觉时可连续预测”“有视觉时不再运动中硬重置”“停车精校准仍可强制对齐”三条关键链路。
  - [x] SubTask 6.3: 记录仍需实车验证的风险项，包括延迟估计误差、视觉异常帧和动作结束后的网格同步时机。

# Task Dependencies
- Task 2 depends on Task 1
- Task 3 depends on Task 2
- Task 4 depends on Task 2
- Task 5 depends on Task 3 and Task 4
- Task 6 depends on Task 3, Task 4, and Task 5
