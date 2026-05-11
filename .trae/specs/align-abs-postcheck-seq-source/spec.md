# 视觉后检同源序列统一 Spec

## Why
当前视觉引导 post-check 使用 `openmv_abs_update_seq` 作为参考序列，却用 `openmv_abs_debug_snapshot_read()` 返回的 `openmv_abs_debug_seq` 判断“是否为新帧”，存在跨源比较问题。该问题会导致日志与控制语义不一致，并让“是否拿到新 ABS”的判定缺乏长期稳定性。

## What Changes
- 将视觉引导 post-check 的“参考帧”和“后续新帧”统一到同一个已提交 ABS 快照源。
- 明确 `seq` 仅用于同源“新帧”判定，`tick_ms` 仅用于 freshness 过滤，不再单独承担“新帧”语义。
- 保留 debug ABS 快照链用于原始串口诊断、解析失败统计和超时辅助日志，不再参与控制分支的新帧判定。
- 为后检超时/拒绝场景补充同源快照与 debug 快照的分离日志，便于现场定位“没发新帧”“解析失败”“帧陈旧”等原因。

## Impact
- Affected specs: 视觉引导后检, ABS 接收与快照读取, 调试日志语义
- Affected code: `Project/CODE/motion_model.c`, `Project/CODE/serial_uart.c`, `Project/CODE/serial_uart.h`

## ADDED Requirements
### Requirement: 视觉后检必须使用同源已提交 ABS 快照判定新帧
系统 SHALL 在视觉引导 post-check 中使用同一个“已成功解析并提交到控制链路”的 ABS 快照源，同时生成参考帧与后续样本帧，并仅在两者 `seq` 同源递增时认定为新帧。

#### Scenario: 段结束后等待新的已提交 ABS
- **WHEN** 某一段视觉引导运动完成并进入 post-check
- **THEN** 系统先记录当前已提交 ABS 快照的参考 `seq`
- **AND** 后续仅接受来自同一快照源且 `seq` 大于参考 `seq` 的样本参与复检

#### Scenario: debug 快照序列领先于控制快照序列
- **WHEN** debug ABS 快照因为额外存档或解析失败导致其 `seq` 数值领先
- **THEN** 系统不得仅因 debug `seq` 更大就将该样本认定为 post-check 所需的新帧

### Requirement: tick_ms 仅作为新鲜度过滤条件
系统 SHALL 将 `tick_ms` 用作样本是否陈旧的过滤条件，而不是“是否为新帧”的唯一或主要判据。

#### Scenario: 收到同源新帧但时间戳过旧
- **WHEN** 某样本的 `seq` 相对参考帧是新的
- **AND** 该样本的 `tick_ms` 已超过 freshness 阈值
- **THEN** 系统拒绝该样本参与 post-check
- **AND** 拒绝原因应标记为陈旧帧，而不是无新帧

#### Scenario: 同一 tick 内收到多个有效样本
- **WHEN** 多个有效样本落在相同或近似的 `tick_ms`
- **THEN** 系统仍以同源 `seq` 递增关系判定样本是否为新帧
- **AND** 不得因 `tick_ms` 未变化而误判没有新帧

### Requirement: debug ABS 快照只用于诊断
系统 SHALL 允许保留 debug ABS 快照用于原始串口行、解析状态与失败计数的诊断，但 debug 快照不再驱动视觉引导 post-check 的控制判定。

#### Scenario: post-check 超时
- **WHEN** post-check 在等待窗口内未取得满足条件的新样本
- **THEN** 系统输出控制快照侧的参考 `seq`、最后有效样本状态
- **AND** 可附加输出 debug 快照侧的原始信息和解析统计
- **AND** 日志必须明确区分“控制快照无新帧”和“debug 侧有数据但未形成可用控制样本”

## MODIFIED Requirements
### Requirement: 视觉引导 post-check 等待更新后的新 ABS 帧
系统 SHALL 在段结束后等待“更新后的新 ABS 帧”，其中“新”被定义为来自同一已提交 ABS 快照源、且 `seq` 相对参考帧递增的样本；不得再使用不同序列来源之间的数值大小关系进行判断。

#### Scenario: 进入稳定复检
- **WHEN** 当前视觉段完成并开始稳定窗口复检
- **THEN** post-check 只处理同源 committed ABS 样本
- **AND** 若无满足条件的新样本，则结果应为“未取得控制链新帧”，而不是隐式依赖 debug 序列推进

## REMOVED Requirements
### Requirement: 使用 debug ABS 序列辅助控制新帧判定
**Reason**: debug 序列与 committed ABS 序列不属于同一语义域，跨源比较会引入误判和日志歧义。
**Migration**: 将控制判据统一迁移到 committed ABS 快照链；debug 链仅保留诊断职责。
