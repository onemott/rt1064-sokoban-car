# Tasks

- [x] Task 1: 回退当前错误的“固定厘米步长”实现，恢复为基于网格误差与网格尺寸的段式映射。
  - [x] SubTask 1.1: 移除第2段固定 `15cm` 步长实现，改为“第1段满比例、第2段缩放比例”的底层公式。
  - [x] SubTask 1.2: 保留现有第1段行为不变，确保第1段仍按 `20cm/格` 生成位移目标。

- [x] Task 2: 增加后续段续跑准入判断。
  - [x] SubTask 2.1: 在视觉引导后置检查中缓存剩余网格误差与当前段号。
  - [x] SubTask 2.2: 新增后续段准入阈值参数，并在当前段结束未到位时判断是否允许进入下一段。
  - [x] SubTask 2.3: 对“不允许续跑”的情况输出明确状态与提示，不得误报为正常完成。

- [x] Task 3: 调整手动状态机，使等待后续段成为明确的暂停点。
  - [x] SubTask 3.1: 为“等待下一段续跑”定义清晰的暂停原因或状态提示。
  - [x] SubTask 3.2: 保证 `KEY3` 与 `KEY4` 在该暂停点都可继续当前视觉动作的下一段，而不是触发其他流程。
  - [x] SubTask 3.3: 保证下一段结束后重新执行到位判定，并按结果进入后续自然动作或人工接管。

- [x] Task 4: 实现可扩展的分段参数配置。
  - [x] SubTask 4.1: 将当前“固定厘米步长”实现回退为“按网格误差 × 网格尺寸 × 分段缩放系数”。
  - [x] SubTask 4.2: 设计并实现分段参数配置结构，至少支持第1段、第2段、第3段独立配置缩放系数。
  - [x] SubTask 4.3: 为超出已显式配置段号的后续段定义兜底策略，避免行为不确定。

- [x] Task 5: 完善串口和屏幕提示。
  - [x] SubTask 5.1: 允许续跑时显示“第N段完成，可续跑第N+1段”。
  - [x] SubTask 5.2: 禁止续跑时显示“偏差过大，禁止续跑”。
  - [x] SubTask 5.3: 提示中带上必要的剩余误差信息与当前段号，便于调试。

- [x] Task 6: 验证行为与参数可调性。
  - [x] SubTask 6.1: 验证 `VIS_GUIDE_SEGMENTS_PER_ACTION=2` 时，第1段结束后不会自动直接跑第2段。
  - [x] SubTask 6.2: 验证小误差场景下，按 `KEY3` 或 `KEY4` 能进入第2段。
  - [x] SubTask 6.3: 验证大误差场景下，下一段被禁止且提示正确。
  - [x] SubTask 6.4: 验证第2段缩放系数修改后，底层生成的物理位移目标随之变化。
  - [x] SubTask 6.5: 验证第3段及更多段使用各自配置或兜底配置，行为稳定可预期。

## Validation Notes
- 本轮仅完成静态验证：基于代码路径、状态机分支、参数引用关系与 IDE diagnostics 进行核查。
- 本轮未包含实机/动态回归；若后续需要闭环确认稳定性，应另行执行现场验证。

- [x] Task 7: 将单帧 post-check 改为“等待新帧 + 稳定窗口 + 多帧复检”。
  - [x] SubTask 7.1: 新增 post-check 相关参数，包括等待新帧时长、稳定窗口、命中次数和最大采样数。
  - [x] SubTask 7.2: 在段结束时记录停车前的 ABS 参考帧，只允许使用更新后的新帧参与复检。
  - [x] SubTask 7.3: 实现稳定窗口内多帧复检逻辑，按复检结果输出到位、可续跑或禁止续跑结论。

- [x] Task 8: 调整“禁止续跑/ERROR”语义，避免过早误判。
  - [x] SubTask 8.1: 仅在稳定复检完成后才允许进入“禁止续跑”分支。
  - [x] SubTask 8.2: 将“策略禁止续跑”和“真实运动失败”在提示与状态语义上区分清楚。

- [x] Task 9: 完善 HINT 行显示格式。
  - [x] SubTask 9.1: 修复 `HINT` 行中 `dr/dc` 的格式化，确保显示真实数值而不是 `%f`。
  - [x] SubTask 9.2: 让 `HINT` 行能够区分“等待稳定复检”“可续跑”“禁止续跑”等状态。

- [x] Task 10: 验证新增复检与显示逻辑。
  - [x] SubTask 10.1: 验证停车后不会立刻用旧 ABS 帧做最终结论。
  - [x] SubTask 10.2: 验证接近目标时，经稳定窗口后能够判到位或进入合理续跑，而不是直接偏大拒绝。
  - [x] SubTask 10.3: 验证明显偏大时，稳定复检后仍会进入禁止续跑。
  - [x] SubTask 10.4: 验证 `HINT` 行中 `dr/dc` 显示正确、可读。

# Task Dependencies
- Task 2 depends on Task 1
- Task 3 depends on Task 2
- Task 4 depends on Task 1
- Task 5 depends on Task 3
- Task 5 depends on Task 4
- Task 6 depends on Task 1
- Task 6 depends on Task 2
- Task 6 depends on Task 3
- Task 6 depends on Task 4
- Task 6 depends on Task 5
- Task 8 depends on Task 7
- Task 9 depends on Task 8
- Task 10 depends on Task 7
- Task 10 depends on Task 8
- Task 10 depends on Task 9
