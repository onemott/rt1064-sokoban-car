# 静止 HOLD 静摩擦前馈滞回门

## 目标

仅在小车完全静止、角度环处于 HOLD 且角误差很小时，暂时关闭轮速静摩擦前馈，避免微小角误差让四轮反复叠加正负静摩擦 PWM。纯 TURN、平移中的 HOLD、减速尚未归零阶段保持原前馈链路。

## 结构

`motion_model.c` 统一判断当前是否为真正静止 HOLD：角度环启用、模式为 HOLD、`joystick_vel` 与 `manual_vel` 的三轴目标全为零、`last_body_v*` 三轴 ramp 值全为零。由于 `apply_ramp()` 到达目标时直接返回目标值，精确零判断不会引入额外速度阈值参数。

`speed_control.c` 每个 5ms 速度环周期只更新一次滞回状态：角误差不大于 `enter` 时关闭静摩擦前馈；关闭后只有角误差不小于 `exit` 才重新打开。若离开静止 HOLD，锁存立即清除。因此门控不改变 `SysAnglePID_out`、轮速 Target、速度 PID 状态或动态加速度前馈。

## 参数与验证

参数位于 `Project/CODE/speed_control.c`：

- `g_speed_static_ff_hold_enter_deg`
- `g_speed_static_ff_hold_exit_deg`

仅在 `exit > enter > 0` 时启用，默认均为 `0.0f`，保持现有行为。实板先观察静止 HOLD 的角误差峰峰值，再由用户设置阈值；建议初测 `enter=0.20 deg`、`exit=0.50 deg`。PWA 角度环布局 `ch6 flags` 的 bit2 表示门控已生效。验证静止不再正反跳变，同时确认平移首拍、运动中 HOLD 修正和纯 TURN 仍会叠加静摩擦前馈。
