# ABS 内部策略收敛设计

## 目标

在线协议已经收敛为 `ABS:<row>,<col>;CRC:<crc8>`。本次继续收敛 MCU 内部模型，删除不再携带信息的逐帧 `DT/CONF` 字段和动态兼容壳，同时保持现有视觉回放时序、残差修正强度和所有安全门行为不变。

## 当前事实

- UART8 对每个合法 ABS 固定写入 `dt_ms=0` 和 `conf=0.95`。
- `dt_ms=0` 经 `resolve_visual_delay_ms()` 固定变成 `VISUAL_DELAY_MS=50`。
- `conf=0.95` 经上下限夹紧后仍为 `0.95`，再用于视觉残差修正。
- 正式 OpenART 不再发送 `DT/CONF`，低置信状态由 `ADIAG:CONF_LOW` 在提交前拦截。

因此，`dt_ms/conf` 字段、动态时延 bias 和数值置信门不再表达运行期差异；但固定 50 ms 历史回放和 0.95 残差增益仍会改变位姿结果，不能在没有板端 A/B 的情况下直接取消。

## 决策

采用行为保持型收敛：

1. 删除 UART、提交快照、运动层快照和视觉测量中的 `dt_ms/conf` 字段。
2. 删除 `resolve_visual_delay_ms()`、运行期 bias、min/max 时延夹紧和 `visual_delay_bias` shell 命令。
3. 将固定回放时延直接定义为 `ABS_FIXED_REPLAY_DELAY_MS=50`，在观测器选取历史节点时直接使用。
4. 删除恒真的数值置信门和置信度上下限策略；保留一个内部 `ABS_FIXED_CORRECTION_GAIN=0.95f`，只用于保持现有残差数学行为。
5. 保留 OpenART 侧真实低置信判断、`ADIAG` 门、CRC、有限数/边界检查、stale、奇偶序列快照和单次最大修正限制。
6. 诊断界面不再显示伪造的逐帧“权重”，改为显示固定回放策略和 ABS 新鲜度。

## 不变量

- 同一串 ABS、里程计和角度输入下，观测器使用相同历史时刻和相同 0.95 残差修正，位姿输出不变。
- OpenART UART 输出不变。
- Classic、Semantic、Bomb、图片观察精校准、Phase 3 返航及手机协议不增加新分支。
- 不修改任何运动、PID、视觉阈值或方向补偿数值。

## 后续板测决策

真正删除 `ABS_FIXED_CORRECTION_GAIN`、把可信 ABS 改为全量残差修正，会使单次修正比当前增强约 5.26%。该步骤不纳入本次行为保持型提交，待 map_2/3/4、图片观察点精校准和 dock 返航 A/B 通过后再独立评估。
