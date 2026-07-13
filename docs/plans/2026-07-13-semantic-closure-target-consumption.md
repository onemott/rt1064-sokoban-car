# 语义闭包与目标消费修复

## 现场现象

第二关识别结果为箱子 `J/G/J/H/B`、目标 `5/5/7/1/9`。按 `A<->0 ... J<->9` 计数后，只有 `B<->1`、`H<->7` 闭合；`F/G/J` 对应槽不闭合。旧代码仍把“全部对象已有 verified 标记”当成闭包，Phase 1 完整推送首箱后，Phase 2 只能为 4 个 active 箱子重建 2 条映射并中止。

## 根因

1. `semantic_has_unverified_objects()` 和 Phase 1 退出条件只检查 verified 标记，没有比较 10 个类别槽的箱子/目标计数。
2. `semantic_try_interleaved_progress()` 因此会在错误类别集合上执行原有的完整首箱推送。
3. 箱子完成时只写 `boxes[].active=false`；目标没有 consumed 状态。
4. `rebuild_verified_semantic_mapping()` 每次把局部 `target_used[]` 清零，已完成目标可能重新分配给剩余箱子。
5. 交错动作完成后会恢复动作前 mapping，导致已完成配对在下一次 rebuild 前短暂回到映射中。

## 修复不变量

- Phase 1 只有在所有 active 箱子和所有未消费目标均 verified、数量相等、10 个类别槽逐槽计数相等时才允许推箱或退出。
- 闭包不一致时，保留计数一致的类别；将所有冲突类别对应的 active 箱子和未消费目标重新置为待识别，自动继续观察。
- 闭包复核沿用 `SEMANTIC_OBSERVE_MAX_RETRIES` 的 3 轮上限；仍不一致时在 Phase 1 安全中止，绝不进入 Phase 2 或继续推箱。
- 有效闭包后，`semantic_try_interleaved_progress("phase1-id", ..., true)` 仍执行原有完整首箱路径，不改任务选择、路径规划和运动执行结构。
- 语义箱到达匹配目标时，在真实执行路径内原子完成 `box.active=false` 与 `target.consumed=true`；规划前瞻里的临时失活不写真实 consumed 状态。
- 映射重建、闭包计数、观察规划、碰撞余量判定、LCD/串口网格和 SDBG 回放均忽略 consumed 目标。
- 交错动作成功后立即重建当前 mapping；未执行动作时才恢复调用前 mapping。

## 板测观察点

- 错误识别场景应出现 `[OBS-CLOSURE] mismatch` 与 `reopen conflicts`，随后继续发出对应物体/数字识别请求；期间不得出现箱子 PUSH。
- 闭包成立后应保留原有 `[INTERLEAVE] ... action=focused-box`，并完整推送首箱。
- 首箱完成应出现 `[SEM-COMPLETE] ... consumed=1`；Phase 2 的 `mapping_count` 应等于剩余 `active_box_count`。
- 正常第二关需连续完成全部箱子，再进入 Phase 3；已完成目标不得再次显示或重新参与映射。
