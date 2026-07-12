# OpenART 地图端精简协议全链对齐设计

## 目标

以 `openartplus_map/main.py` 当前正式输出为唯一协议真相，把地图摄像头到 RT1064 的 UART8 位姿链收敛为最小、安全、无兼容分叉的实现，同时保留所有地图握手、故障诊断、运动控制和显示功能。

## 方案选择

不保留新旧双协议解析。双协议会让 `CAR/DT/CONF/SQ` 的字段解析、缺字段降级日志和历史分支继续占用代码与测试面。也不重写运动层快照和观测器数据模型，因为控制层仍需要离散格、测量时延和权重语义；把这些内部语义一并删除会扩大回归面，却不能减少线上字节。

采用“严格新线协议 + MCU 本地派生”：线协议只承载摄像头唯一拥有的连续绝对坐标和完整性校验；MCU 从坐标推导离散格，并沿用现有默认时延和默认权重。这样线上字段与 `main.py` 完全一致，运动层接口和性能门控保持稳定。

## 协议与数据流

OpenART 正式位姿帧：

```text
ABS:<row_1based>,<col_1based>;CRC:<crc8_hex>\n
```

CRC-8 覆盖 `ABS:<row>,<col>` 主体，不包含 `;CRC:`。MCU 只接受该精确结构：CRC 必须存在且恰为两位十六进制；主体不得包含附加字段；CRC 后不得有尾随内容；坐标必须为有限数并位于 12x16 地图可观测边界 `[0.5, 12.5] x [0.5, 16.5]`。完整合法帧才解除 overrun/stale 状态并提交奇偶序列保护的快照。

MCU 提交后本地生成：

- 0 基离散格：采用与 OpenART 原离散化一致的 `coordinate - 0.5` 截断并按 12x16 边界夹紧。
- 视觉时延：线上不再提供 `DT`，保留既有 `VISUAL_DELAY_MS` 默认策略。
- 观测权重：线上不再提供 `CONF`，保留既有 `OPENMV_ABS_CONF_FALLBACK_DEFAULT`。

摄像头仍在每次 ABS 前更新 `ADIAG`。MCU 在 `ADIAG:CONF_LOW` 期间解析但不提交 ABS，保留最后可信快照；摄像头恢复后先发 `ADIAG:NONE`，再由同一提交路径接纳新 ABS。这样不恢复 `CONF` 线上字段，也不会把旧链会拒绝的低置信观测伪装成默认高权重观测。

## 保留边界

以下链路不是冗余，完整保留：`MODE:*` 启动模式确认、`REQ:MAP/OK:MAP/ACK:NOMAP` 地图握手、`$REMAP$/$REMAP_ACK$` 重扫确认、`MAP:*` 地图载荷、`CSTAT/ADIAG/$ABSBREAK$` 视觉故障诊断、UART8 中断接收与 overrun 恢复、运行期 ABS stale 报警、WiFi/IPS 异步显示、Classic/Semantic/Bomb 统一执行器。

`TRACK/CHECK/$CHECK$/CLEAR_TARGET/$DONE$/$MATCH$/$MISMATCH$` 没有 MCU 发送方或消费者，且正式定位已经只依赖 ABS，因此从 `main.py` 删除。其他 OpenART 备用脚本不是正式入口，按仓库资产保留规则不修改。

同样删除两类空发：OpenART 异常分支的 `ERR:` 没有 MCU 处理器，保留 IDE `print` 并由既有 ABS stale/ABSBREAK 统一触发车端安全诊断；MCU 通用 `ACK` 没有正式脚本接收器，删除后不改变地图稳定门或请求停止条件。`ACK:NOMAP`、`OK:MAP` 和 `$REMAP_ACK$` 是真实状态机握手，继续保留。

## 验证

- `python -m py_compile openartplus_map/main.py`
- 扫描正式入口与 MCU，确认旧位姿字段和相对协议不再处于运行路径
- `git diff --check`
- Keil ARMCLANG V6.24 全量 Rebuild，要求 `0 Error(s), 0 Warning(s)`
- 板端留测：正常地图握手、连续 ABS、坏 CRC 拒绝、断流 CSTAT/ADIAG/ABSBREAK、正常动作与返航

## 2026-07-13 后续收敛

上一阶段为控制协议切换回归面，暂时保留了运动层原有 `dt_ms/conf` 数据模型。当前正式协议已经稳定为 `ABS+CRC`，且 MCU 内部的 `dt_ms` 永远为 0、`conf` 永远为 0.95，因此后续提交进一步删除这些逐帧字段、动态时延 bias、数值置信门和对应诊断壳。

固定 50 ms 历史回放和 0.95 残差修正仍按原顺序、原数值直接应用，数学行为不变；CRC、ADIAG、stale、边界检查、奇偶序列快照及单次最大修正限制继续保留。详细边界见 `docs/plans/2026-07-13-abs-internal-policy-cleanup-design.md`。
