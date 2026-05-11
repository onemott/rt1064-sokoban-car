# Tasks

- [ ] Task 1: 梳理并定义视觉引导点位类型的最小模型。
  - [ ] SubTask 1.1: 明确至少两类点位语义：经过点与精确点。
  - [ ] SubTask 1.2: 盘点当前求解器/返航链路中的典型点位，确定哪些默认归为经过点、哪些必须归为精确点。
  - [ ] SubTask 1.3: 设计最小侵入的类型传递方式，保证旧路径在未显式标注时仍能保守运行。

- [ ] Task 2: 为视觉引导执行层增加“经过点连续通过”分支。
  - [ ] SubTask 2.1: 在 `motion_model` 中为经过点定义较轻量的到点/通过判据，避免默认完整停稳到位流程。
  - [ ] SubTask 2.2: 保留对明显偏差、陈旧 ABS、异常观测的防护，避免为了连续感而放弃安全边界。
  - [ ] SubTask 2.3: 保证经过点通过后能够平顺衔接到下一个目标，而不是再次人为引入明显段间停顿。

- [ ] Task 3: 为关键点增加“最终确认 + 小幅微调”分支。
  - [ ] SubTask 3.1: 在精确点场景下保留现有稳定视觉确认语义。
  - [ ] SubTask 3.2: 设计一次最小必要的最终微调入口，用于处理“已很接近但仍差一点”的场景。
  - [ ] SubTask 3.3: 约束关键点失败语义，确保返航 dock、推箱/交互前定位等动作不会被经过点语义误放行。

- [ ] Task 4: 将点位类型接入求解器与返航链路。
  - [ ] SubTask 4.1: 普通路径中间点默认按经过点执行。
  - [ ] SubTask 4.2: 返航 dock 目标、推箱/交互前的关键定位点按精确点执行。
  - [ ] SubTask 4.3: 确认类型切换不会破坏现有手动调试、日志和状态流转。

- [ ] Task 5: 重构日志与调试提示。
  - [ ] SubTask 5.1: 输出当前点位类型，以及采用的是“连续通过”还是“最终确认/微调”路径。
  - [ ] SubTask 5.2: 区分“经过点通过成功”“精确点确认成功”“关键点确认失败”等结论。
  - [ ] SubTask 5.3: 为后续实机调参保留必要的误差、命中、微调触发信息。

- [ ] Task 6: 验证该分层策略的行为边界。
  - [ ] SubTask 6.1: 验证普通经过点在小误差场景下减少明显停顿，且仍能安全衔接后续目标。
  - [ ] SubTask 6.2: 验证普通经过点在偏差过大时不会被误放行为成功通过。
  - [ ] SubTask 6.3: 验证返航 dock 和其他关键点仍保留严格确认，不会因“连续通过”策略误判到位。
  - [ ] SubTask 6.4: 验证新分层不破坏现有 post-check、STALE_ABS、防抖与日志诊断能力。

# Task Dependencies
- Task 2 depends on Task 1
- Task 3 depends on Task 1
- Task 4 depends on Task 1
- Task 4 depends on Task 2
- Task 4 depends on Task 3
- Task 5 depends on Task 2
- Task 5 depends on Task 3
- Task 5 depends on Task 4
- Task 6 depends on Task 2
- Task 6 depends on Task 3
- Task 6 depends on Task 4
- Task 6 depends on Task 5
