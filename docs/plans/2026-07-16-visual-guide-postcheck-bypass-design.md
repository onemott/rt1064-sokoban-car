# 视觉引导段后复检旁路设计

## 目标

增加一个项目级结构性编译期开关。默认关闭段后 ABS 复检，使每个视觉引导加里程计物理段在里程计位置环返回 `MOVE_RESULT_REACHED` 后立即结束本次高层动作，求解器随后直接进入下一动作。

## 设计

唯一开关放在 `Project/CODE/project_compile_switches.h`：

- `VIS_GUIDE_POSTCHECK_ENABLED=0`：默认比赛行为。物理段到达后清理本次视觉动作状态并直接返回 `MOVE_RESULT_REACHED`，不建立段后 `ref_seq`，不等待新 ABS，不执行稳定窗口、离群检查或段尾短段 ABS 重置。
- `VIS_GUIDE_POSTCHECK_ENABLED=1`：完整保留现有段后复检代码和返回语义。

旁路插在 `move_to_grid_visual_guided_float()` 的物理段成功之后、读取 `post_ref_seq` 之前。这样段内目标生成、段前 ABS 有效性和年龄检查、视觉差值计算、`pose_observer_reset()`、位置环、超时及真实运动失败传播均不改变。旁路只删除“段已经由里程计判到后，再等新视觉帧复核”的阶段。

旁路返回前必须在关中断区内执行与正常完成路径一致的状态清理：清除无新 ABS 放宽 streak、重置 `s_visual_guide_action_state`、清除视觉段调试状态。这样下一动作一定按新目标重新建立 action，不继承上一段的 `used_segments`、起始时间或 stale 复检计数。

## 风险边界

默认旁路会失去“下一动作开始前已经收到上一段结束后的新 ABS”这一保证。下一动作的段前视觉代码保持不变，但它只要求已有 ABS 有效且年龄不超过现有阈值，不要求序号晚于上一段结束。因此相机帧率低时可能复用上一段末期帧。这是立即续段的明确取舍，不额外引入异步复检或旧帧复核。

## 验证

分别验证宏为 `0` 和 `1` 的预处理边界与 Keil ARMCLANG V6.24 全量构建。关闭态必须包含早退并编译删除段后调用；开启态必须编译删除早退并保留原 `visual_guide_run_post_check()` 链。板上行为由用户通过 COM8 验证。
