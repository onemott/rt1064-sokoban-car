# Relative Tracking Removal and Phase 3 Pending Absorb Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use executing-plans to implement this plan task-by-task.

**Goal:** 删除未使用的相对跟踪全链，并让直接绝对返航吸收 pending，避免多余回中心动作。

**Architecture:** 全局 ABS 继续作为唯一正式视觉位姿通道；运动目标和 dock 均使用同一套 1 基浮点格坐标。相对目标协议从视觉端、MCU 和 APP 同步删除。Phase 3 通过显式 consume 接口解决 pending 所有权，不把普通 clear 冒充事务提交。

**Tech Stack:** OpenART MicroPython、RT1064 C/C++、RT-Thread、Android Kotlin/Compose。

---

### Task 1: 删除 OpenART 相对跟踪输出和命令

**Files:**
- Modify: `openartplus_map/main.py`
- Modify: `openartplus_map/main06.py`
- Modify: `openartplus_map/openart_map_recognize_main.py`

**Steps:**
1. 删除 active track/check 状态、相对 VEC 计算和独立 CAR 输出。
2. 删除 TRACK/CHECK/CLEAR_TARGET/DONE 命令解析和 MATCH/MISMATCH 回包。
3. 保留 ABS build、内嵌 CAR、CRC/SQ、地图与状态诊断。
4. 对三个可运行地图脚本运行 `python -m py_compile`。

### Task 2: 删除 MCU 相对跟踪实现

**Files:**
- Modify: `Project/CODE/serial_uart.c`
- Modify: `Project/CODE/serial_uart.h`
- Modify: `Project/CODE/motion_model.c`
- Modify: `Project/CODE/motion_model.h`
- Modify: `Project/USER/src/main.c`

**Steps:**
1. 删除独立 CAR/VEC parser、相对快照和 CHECK 响应状态。
2. 删除 target protocol、VEC measurement/filter、相对观测注入和死开关。
3. 简化 `move_to_position_internal`，仅保留 ABS/编码器正式链。
4. 删除 main 中相对目标开关和显示字段。
5. 用 `rg` 证明 ABS 内嵌 CAR 仍由 committed/debug snapshot 提供。

### Task 3: 删除手机 #CAR# 协议

**Files:**
- Modify: `Project/CODE/WIFI_SPI.c`
- Modify: `Project/CODE/WIFI_SPI.h`
- Modify: `phone-debugger/app/src/main/java/com/example/remote_wifi/WifiProtocolParser.kt`
- Modify: `phone-debugger/app/src/main/java/com/example/remote_wifi/MainActivity.kt`
- Modify: `phone-debugger/README.md`

**Steps:**
1. 删除车端 `wifi_spi_send_car`。
2. 删除 parser 的 `Car` event 和 MainActivity 分支。
3. 定位显示统一使用 `#POS#`。
4. 运行 `phone-debugger/gradlew :app:assembleDebug`。

### Task 4: Phase 3 吸收 pending

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`

**Steps:**
1. 新增显式 `consume_pending_collision_margin_recenter_for_absolute_return()`。
2. pending flush 已失败时拒绝吸收。
3. 直接返航分支调用 consume；BFS 分支仍 flush。
4. 保证 solve-exit 不会在 dock 后重新回旧中心。

### Task 5: 文档与提交

**Files:**
- Modify: `AGENTS.md`
- Modify: `docs/competition-brief.md`
- Modify: `CHANGELOG.md`

**Steps:**
1. 记录每关完成后墙体全部消失，Phase 3 可直接绝对返航。
2. 记录相对链移除和 ABS 唯一视觉位姿通道。
3. 运行 `git diff --check` 和旧符号扫描。
4. 完成四项新路径核对后提交当前分支全部改动。
