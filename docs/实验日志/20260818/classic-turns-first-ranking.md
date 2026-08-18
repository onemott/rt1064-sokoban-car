# Classic 转折优先路径排序验证

日期：2026-08-18

## 目标

按用户确认的目标，将 Classic 路线选择改为：先减少车辆转折，再在转折数相同的
情况下减少车辆移动距离。该目标允许路径与上一版不同，但仍要求所有地图可完成，
不改变执行器、运动控制和 bomb 执行链。

## 实现

- `ClassicCompletionRank`、`ClassicRouteHorizonRank`、`ClassicProgressPrefixRank`
  均改为转折优先、距离其次。
- `ClassicPairingRank` 和 `ClassicSequenceRank` 增加车辆转折字段，task-span
  也使用同一排序规则，避免不同 Classic 分支采用相反目标。
- progress-prefix 的“是否优于 baseline”比较同时使用 baseline 转折和总距离；
  不再只用距离作为前缀接受门槛。
- 仍然使用字典序比较，没有把距离和转折简单相加；Hungarian 原始配对成本和
  bomb/delta 可行性保持旧的 `score_classic_box_route()` 语义。

## 构建与下载

- Target：`nor_sdram_zf_dtcm_v6`
- ARMCLANG V6.24：`0 Error(s), 0 Warning(s)`；
  `Code=623500 RO-data=40388 RW-data=1632 ZI-data=14301412`
- 下载确认：`Erase Done`、`Programming Done`、`Application running`、
  `Flash Load finished`。

## 串口回归

- COM12，115200 baud；Classic；固定 registry index `4..18`，不重抽样。
- 15/15 张图均 `Solve ended. Complete: YES`，没有 resource exhausted、失败或
  replay 截断。

| index | map | total ms | moves |
| ---: | --- | ---: | ---: |
| 4 | map_27 | 1395 | 37 |
| 5 | map_30 | 2711 | 43 |
| 6 | map_31 | 3762 | 48 |
| 7 | map_32 | 1898 | 45 |
| 8 | map_33 | 1714 | 39 |
| 9 | map_34 | 2499 | 40 |
| 10 | map_35 | 3280 | 47 |
| 11 | map_36 | 3052 | 40 |
| 12 | map_37 | 3478 | 41 |
| 13 | map_38 | 3180 | 33 |
| 14 | map_39 | 2918 | 31 |
| 15 | map_40 | 1445 | 36 |
| 16 | map_41 | 872 | 32 |
| 17 | map_42 | 2192 | 42 |
| 18 | map_43 | 1305 | 90 |
| **合计** | **15 张** | **35701** | — |

相对上一版通用排序（总耗时约 `38707 ms`）降低约 `7.8%`。map_41 的 moves 从
29 增至 32，是当前唯一出现增加的重点样本；它仍为 `Complete: YES`，没有安全
错误或搜索失败。

## Commit 前四项核对

- [x] 决策块数值：转折、距离、箱体惩罚分别保持各自物理/规划含义。
- [x] helper 选档正确：未改运动 profile/direction helper，路径 helper 输入仍为
  当前 Classic 状态。
- [x] global 残留：新增转折字段随候选局部结构传递，不跨轮次残留。
- [x] 流程/结构 5 路对称：联合、bounded、prefix、task-span、fallback 统一排序，
  不新增执行器或控制流分支。

