# Pending Recenter Failure Transaction Design

## Goal

补齐 A/B/D pending recenter 的异常退出清算，保证同向合并只有在承接运动成功后才清除 pending，并让 `solve()` 内任意提前返回都经过统一回中心处理。

## Alternatives

1. 在每个 `return` 前手工 flush。改点多且容易遗漏未来新增退出点。
2. 在析构函数中 flush。析构阶段隐式发起电机运动，时机不透明且可能与资源释放混杂。
3. 使用二阶段 pending 状态并用 `solve()` 包装统一清算。改动集中，成功路径不增加独立运动，失败路径具有单一出口。

采用方案 3。

## Design

- `prepare_pending_collision_margin_recenter_for_plan()` 同向时只设置 `merge_armed`，不再提前清除 pending。
- 浮点绝对目标运动返回允许继续后，调用 `commit_pending_collision_margin_recenter_merge()` 清除已被该运动吸收的旧 pending。
- 运动调用失败、结果拒绝或动作前退出时，pending 保持有效。
- 原 `solve()` 主体下沉为 `solve_impl()`；外层 `solve()` 在主体任意返回后统一 flush 尚未提交的 pending。
- 一次 flush 已经失败时记录 `flush_failed`，统一出口不重复发起同一回中心动作，只上报执行失败。
- Type D 送达后虚拟箱子消失；pending 只负责恢复车体逻辑中心，不处理已消失箱子的物理状态。
- Type C 不使用 pending：其转折 offset 由下一条绝对格点运动吸收，本次不改变该机制。

## Verification

- 核对 step-by-step 与休眠 Pure Pursuit 的 MOVE/PUSH 成功提交点。
- 核对转向失败、识别中止、运动失败、手动暂停失败均能落到 `solve()` 统一出口。
- 核对 explicit flush 失败不会被出口重复执行。
- 检查预处理块平衡、旧提前 clear 形状消失、`git diff --check` 和 Keil 工程构建。
