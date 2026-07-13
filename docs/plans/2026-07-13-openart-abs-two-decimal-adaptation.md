# OpenART ABS Two-Decimal Adaptation Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 让 RT1064 小车端完整接收并使用地图摄像头新输出的两位小数 ABS 坐标，同时兼容本次更新前正式 `main.py` 的一位小数精简帧并保持现有控制行为。

**Architecture:** 所有 `openartplus_map/` 可运行入口统一发送 `ABS:<row>,<col>;CRC:<XX>`，正式入口把坐标文本精度从 0.1 格提升到 0.01 格。MCU 继续用浮点解析、奇偶序列快照和浮点厘米换算消费坐标；离散格只作为本地派生状态，不回写或量化连续 ABS。

**Tech Stack:** OpenART MicroPython、RT1064/RT-Thread C、ARMCLANG V6.24、Keil MDK

---

## 设计结论

比较 `openartplus_map/main.py` 的用户改动后，与小车端有关的线上差异只有三处同源变化：坐标滤波从一位小数改为两位小数、ABS 正式帧从 `%.1f` 改为 `%.2f`、IDE ABS 日志同步显示两位小数。row/col 方向、1 基格心定义、12x16 边界和 CRC-8 覆盖主体均未改变。

采用“浮点兼容解析 + 不量化连续坐标”的方案：`sscanf("%f,%f")` 同时接受一位和两位小数，解析结果直接保存在 `float` 提交快照；`motion_model.c` 以 `abs_col * GRID_X_UNIT`、`abs_row * GRID_Y_UNIT` 转换为厘米。`openmv_abs_coordinate_to_grid()` 只生成并行的 0 基离散格，不改变连续 ABS，因此新增加的 0.01 格信息会进入观测器和视觉引导。

不采用严格两位小数语法，因为它会无收益地拒绝本次更新前正式 `main.py` 的一位小数精简帧，不利于现场回滚；也不增加协议版本字段，因为消息结构和坐标语义没有变化。备用脚本文件继续按项目规则保留，但其线上输出一并删除 `CAR/DT/CONF/SQ`，避免误运行时持续产生 MCU 必然拒绝的旧帧。正式 `main.py` 被后续脚本提交重新带回、但已无 MCU 发送方的 `TRACK/CHECK/CLEAR_TARGET/$DONE$` 与 `$MATCH$/$MISMATCH$` 回包也物理删除；视觉连续定位只保留 ABS。历史设计文档和 `__sdbg_repro/` 复现快照不参与当前运行，保留原始记录；`.gitignore` 明确排除的本机 `openartplus_map/untitled_1.py` 是已被正式实现取代的本地实验草稿，不属于版本化代码或部署资产，按本地备用资产规则原样保留。

### Task 1: 固化 MCU 协议契约

**Files:**
- Modify: `Project/CODE/serial_uart.c`
- Modify: `Project/CODE/serial_uart.h`

**Step 1:** 在解析器与快照结构旁注明正式两位小数输出、旧一位小数兼容、连续坐标不经过离散格量化。

**Step 2:** 静态追踪 `packet.abs_* -> openmv_abs_* -> OpenmvAbsCommittedSnapshot -> VisionPoseMeasurement`，确认全链均为 `float`。

**Step 3:** 核对离散格派生只写 `car_row/car_col`，不覆盖 `abs_row/abs_col`。

### Task 2: 保留并验证 OpenART 用户改动

**Files:**
- Modify: `openartplus_map/main.py`（用户已有改动，原样纳入）
- Modify: `openartplus_map/main06.py`
- Modify: `openartplus_map/main06 (2).py`
- Modify: `openartplus_map/openart_map_recognize_main.py`

**Step 1:** 保留用户新增的绿/蓝独立加权备用阈值、调试轮廓和 ABS 两位小数输出，不替用户修改任何阈值或权重。

**Step 2:** 统一四个脚本的 `build_abs_output()` 为 `ABS:%.2f,%.2f;CRC:XX`，删除只为旧 `DT/SQ` 字段保留的帧时延与函数参数；保留内部 `abs_conf` 低置信门和 MCU 本地离散格派生。

**Step 3:** 删除正式 `main.py` 中无发送方的相对目标命令、回包、全局状态和目标误差死计算；保留 TRACKING 模式的滑窗、离散格判定与稳定历史，并用 `tracking_mode` 明确模式语义。

**Step 4:** Run: `python -m py_compile openartplus_map/main.py openartplus_map/main06.py "openartplus_map/main06 (2).py" openartplus_map/openart_map_recognize_main.py`

Expected: 无输出，退出码 0。

**Step 5:** 使用 `git grep` 扫描版本化当前运行代码，确认 `CAR/DT/CONF/SQ` 旧扩展字段和 `TRACK/CHECK/CLEAR_TARGET/MATCH/MISMATCH` 相对链零残留；生成边界和内部坐标协议样例，确认 CRC 覆盖完整的两位小数 `ABS:` 主体。

### Task 3: 全链验证与提交

**Files:**
- Modify: `CHANGELOG.md`

**Step 1:** Run: `git diff --check`

Expected: 无空白错误。

**Step 2:** Run: `D:\UniSoftware\Keil_v5\UV4\UV4.exe -r Project\MDK\RT106X.uvprojx -o "$env:TEMP\rt1064-openart-abs-rebuild.log"`

Expected: `0 Error(s), 0 Warning(s)`。

**Step 3:** 读取构建结果后删除临时日志，不在仓库保存 Rebuild 日志。

**Step 4:** 完成项目 4 项核对，提交用户脚本改动、MCU 契约注释、计划与变更日志。

**板端留测:** COM8 确认连续 `ABS` 不出现 `bad_abs/crc_mismatch`，IPS/日志显示两位小数变化，并回归开局定位、视觉引导动作和 Phase 3 dock 返航。
