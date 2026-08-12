# 项目规范 (rt1064-sokoban-car)

## 日志规范（强制）

- **业务/调试日志一律用 `LOG_I(...)`，禁止裸 `rt_kprintf(...)`。**
  - `RTT_LOG_ENABLED` / `LOG_I` 唯一真源在 `Project/CODE/project_compile_switches.h`：
    - `RTT_LOG_ENABLED = 1` → `LOG_I(...)` 展开为 `rt_kprintf(...)`
    - `RTT_LOG_ENABLED = 0`（比赛静音，默认）→ `LOG_I(...)` 展开为 `((void)0)`，编译期零开销
  - `My_all_headfile.h` 只保留说明注释，不重复定义。
- **设计例外（允许直接 `rt_kprintf`，不得换成 `LOG_I`）**：
  1. FinSH / sdbg 命令回显（命令输出是交互功能，不随比赛静音消失）：`solver_debug.cpp` 全部、
     `semantic_solver_port.cpp` 的 `semantic_set_mode` / `semantic_solve` / `sdbg_*` 回显、`wheel_speed_mt.c` 的 `wheel_speed_mt_status`。
  2. 屏幕控制（`clear_screen()` 的 ANSI 光标序列）。
  3. `SDBG_PERF_ALWAYS=1` 时 `semantic_solver_port.cpp` 的 `PERF_LOG`（性能标记，比赛时也输出供复盘）。
  4. 注释与 `#if 0` 死代码内的旧引用（不要改）。
- **分层门控**：
  - `SDBG_ENABLED`（maps.h）→ 整条 sdbg 调试链路（solver_debug.cpp 全部命令）编译级开关。
  - `SDBG_VERBOSE`（maps.h）→ solver 高频追踪用 `SDBG_LOG`（= `SDBG_VERBOSE && LOG_I`）。
  - `RTT_LOG_ENABLED` → 其余业务/初始化/错误日志统一总开关。

## 其他约束

- 参数/编译宏唯一真源在 `project_compile_switches.h`，合并分支时参数一律以 main 工作区为准。
- Keil 构建要求 0 Error 0 Warning；正式固件 `SDBG_ENABLED=0`、`RTT_LOG_ENABLED=0`。
- **注释规范（强制）**：注释禁止写死数值，一律引用宏名/变量或给出计算方法（如"由
  `motion_parameter_defaults.h` 对应 `*_DEFAULT` 决定"、"换算见 `pulse_to_regular()`"）；
  调参/改宏后必须同步检查引用它的注释是否过时。数值唯一入口在各参数头文件。
