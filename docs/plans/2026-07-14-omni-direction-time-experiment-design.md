# 四方向定时全向移动实验设计

> **已取代（2026-07-14）**：本设计的定时开环旁路不能充分代表正式任务运动。
> 后续设计见 `docs/plans/2026-07-14-four-direction-formal-motion-bias-design.md`。

## 目标

新增一个完全由预编译宏隔离的 KEY5 实验入口。开启后，KEY1/KEY3 或 SWITCH3
按当前发车语义选择 BACK/FWD/LEFT/RIGHT，KEY5 让小车按对应速度、时间和偏置角
做一次车体系全向移动；关闭后继续编译当前 POSITION_LOOP 实验/正式发车代码，不增加
运行时分支、数据或调用。

## 方案选择

实验复用 `move_omnidirectional()`。该 API 将车体系角度和速度写入现有
`joystick_vel`，后续仍经过 5ms ramp、麦轮运动学、四轮速度环和硬件方向补偿。
相比全局位置闭环，它能直接表达“速度 + 时间”；相比直写四轮目标，它不会绕过运动模型。

四个理想基准角沿用运动 API 语义：FWD=0 度、LEFT=+90 度、BACK=180 度、
RIGHT=-90 度。每个方向的实际命令角为“基准角 + 该方向 BIAS_DEG”，因此偏置为
0 时就是理想正向移动。正角遵循现有车体系角度约定，不另造第二套符号。

## 数据流

1. KEY1 写 `g_depart_direction=1`，KEY3 写 `2`；两者都未按时，KEY5 读取
   SWITCH3，HIGH 选择 LEFT，LOW 选择 RIGHT。
2. KEY5 先快照并清零 `g_depart_direction`，防止本次方向残留到下次实验或正式发车。
3. 四向对称决策块只负责选择方向名、基准角及该方向的 SPEED/DURATION/BIAS 宏。
4. 在中断保护下把 `AngleSetpoint` 锁存为当前 `current_angle`，设置 HOLD 模式并开启
   角度积分/角度环。偏置角不参与这个航向目标。
5. 调用 `move_omnidirectional(base+bias, speed, 0, duration)`，到时统一下发零速度。

## 编译边界与验证

总开关关闭时，实验宏以外的函数体和 KEY5 分派均被 `#if` 剔除；现有
`#if POSITION_LOOP_EXPERIMENT_ENABLED ... #else ... #endif` 块保持原文不动。
若两个 KEY5 实验总开关同时打开则编译报错，避免入口优先级不明确。

验证包含：四向宏/基准角静态核对、方向 latch 读后清零核对、关闭态 KEY5 原块文本
等价核对、`git diff --check`，以及总开关 0/1 两态 Keil ARMCLANG 全量构建。板上方向、
速度、持续时间和偏置效果由用户实车验证，Agent 不生成或运行车上脚本/仿真。
