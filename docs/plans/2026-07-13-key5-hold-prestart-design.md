# KEY5 发车前 HOLD 预保持设计

## 目标

正式链路按下 KEY5 后，先完成现有 100ms 航向重置，再开启 HOLD 角度环并静止保持 500ms，最后才触发平移离开发车区。

## 设计

- 保留 `Project/USER/src/main.c` 正式 KEY5 分支中的 `current_angle_start_flag = 0`、`SysAnglePID_flag = 0` 和 `rt_thread_delay(100)`，维持现有航向重置语义。
- 在恢复角度积分、切到 `MOTION_ANGLE_PID_MODE_HOLD` 并开启 `SysAnglePID_flag` 后，调用毫秒语义明确的 `rt_thread_mdelay(START_ZONE_KEY5_HOLD_PREMOVE_MS)`。
- `START_ZONE_KEY5_HOLD_PREMOVE_MS` 放在 `Project/CODE/serial_uart.h` 的发车区配置中，按用户指定固定为 `500u`。
- 预保持结束后才继续现有的位姿观测器启用、手动状态切换和 `trigger_leave_start_zone()` 调用，不改发车线程内部流程。

## 边界

- 只修改 `POSITION_LOOP_EXPERIMENT_ENABLED == 0` 时的正式 KEY5 `#else` 分支。
- 不修改 `position_loop_experiment_run_sequence()`，位置环实验 KEY5 行为不变。
- 不修改 `trigger_leave_start_zone()`、`leave_start_zone_thread_entry()` 或自动二次发车入口，因此自动二次发车没有新增等待。
- 不修改 HOLD/TURN 控制律、PID 参数、发车方向、距离或速度配置。

## 验证

- 静态检查正式 KEY5 调用顺序为：100ms 重置 -> HOLD 开启 -> 500ms 预保持 -> `trigger_leave_start_zone()`。
- 确认新增常量只被正式 KEY5 分支引用一次。
- 运行 `git diff --check` 和 Keil ARMCLANG 全量构建。
- 板上验证由用户完成：按 KEY5 后观察约 500ms 静止 HOLD 纠偏，再开始平移。
