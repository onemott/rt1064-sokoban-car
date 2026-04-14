# Phase 0 基于 OpenART 的位置校准 Spec

## 背景 (Why)
当小车从发车区离开时，由于机械误差或初始发车平移导致的位置偏移，其物理位置可能并不完全对齐理论网格中心。在游戏模式确认阶段（Phase 0，即前往第一个箱子时）对小车的物理位置和理论坐标进行一次校准，能够确保后续所有的移动动作更加精确。为了方便调试，校准完成后需提供可选的暂停机制，以便观察实际的物理对齐效果。

## 更改内容 (What Changes)
- **openart地图识别端.py**：
  1. 接收并解析 MCU 发送的目标坐标（通过已有的 `$CHECK$r,c\n` 指令）。
  2. 在追踪模式（`STATE_TRACKING`）下，基于接收到的目标坐标计算小车的亚网格浮点坐标并得出偏差向量（VEC）。
  3. 持续向 MCU 发送 `CAR:%d,%d;VEC:%.2f,%.2f\n`，将精确的坐标与偏差反馈给小车。
- **motion_model.c/h**：新增一个基于视觉的闭环校准函数 `calibrate_position_with_openart(int target_row, int target_col)`。
  1. 该函数**首先**通过串口向 OpenART 发送 `$CHECK$target_row,target_col\n` 指令，将目标箱子坐标告知视觉端。
  2. 然后进入循环，利用 `openmv_car_dr` 和 `openmv_car_dc` 进行 P 控制，精确驱动小车到达网格中心。
  3. 到达后重置 `current_position` 到理论物理坐标。
- **semantic_solver_port.cpp**：在 Phase 0 阶段，小车通过现有位置环移动到最近的箱子相邻网格后，调用新增的校准函数。**并在校准完成后加入一个受全局变量控制的可选死循环/暂停机制，以供调试。**

## 影响范围 (Impact)
- 影响模块：位置跟踪和 Phase 0 初始化逻辑、视觉与 MCU 的串口通信协议。
- 影响代码：
  - `openart地图识别端.py`
  - `Project/CODE/motion_model.c`
  - `Project/CODE/motion_model.h`
  - `Project/CODE/semantic_solver_port.cpp`

## 新增需求 (ADDED Requirements)
### 需求：目标坐标下发与偏差计算
MCU 必须主动向 OpenART 下发目标坐标。OpenART 脚本应当在接收到目标坐标后，于追踪模式下输出 `CAR:r,c;VEC:dr,dc`，其中 `dr` 和 `dc` 是相对于目标坐标（`pending_check_target`）的浮点偏差。

### 需求：基于视觉的闭环校准
MCU 应当等待并使用最新返回的 `dr` 和 `dc` 值，执行一个闭环的 P 控制动作，使小车物理中心完全对齐目标网格，并在完成后将内部的 `current_position` 坐标重置为理论的网格物理坐标，以消除累积误差。

### 需求：调试用的可选暂停机制
在 `semantic_solver_port.cpp` 中执行完第一次箱子闭环校准后，引入一个调试标识控制的死循环（例如 `while(g_phase0_pause)`），以阻止后续其他任务继续执行，方便开发者检查实际停车位置。
