# Path Planning map_47-map_51 Verification - 2026-08-09

## Outcome

用户修正后的 `map_47` 至 `map_51` 已在 RT1064 板端全部求解完成。固定随机非回归样本
`map_3` 同时通过，且全程保留 `SDBG_ENABLED=1`，因此 `sdbg_*` 命令在最终固件中可用。

| Map | Solved | Active | 规划距离 | 最终求解耗时 | Replay 违规 |
|---|---|---:|---:|---:|---:|
| `map_3` | YES | 0 | 51 | 241 ms | 0 |
| `map_47` | YES | 0 | 98 | 400 ms | 0 |
| `map_48` | YES | 0 | 129 | 583 ms | 0 |
| `map_49` | YES | 0 | 122 | 697 ms | 0 |
| `map_50` | YES | 0 | 115 | 582 ms | 0 |
| `map_51` | YES | 0 | 93 | 419 ms | 0 |

`map_47-map_51` 固定总规划距离为 `557`。六图均为 0 car/box overlap、0 wall deletion、
0 multi-box push、0 discontinuous vehicle frame、0 split same-direction push run 和
0 replay invariant violation。

## Corrected Map Input

权威输入来自用户修改的
`C:\Users\lenovo\Desktop\car_guo\Project\CODE\maps.h`。本仓库只同步用户对
`map_47/48` 的四个字符修改，没有改动求解器运动参数或为地图添加特判。

```text
Registry: map_0..map_51 (52 maps)
Registry SHA-256: FDCFFD0234C2664FC4223436E2A8D5C92E06DB5A56DC622FE202296B6B8DAE85
map_47 SHA-256: C3DC596A4EEC3DA3AEF3AF1078CEC2D6EB4E6149131D88A5374A99B514D08601
map_48 SHA-256: BC4D0CCCF0AB515A15E90B4AB0CD82AC2C9203A6A2932456C50E4E0B553CA132
```

旧报告关于 `map_47/48` 静态死锁的结论只适用于用户修图前的旧输入，不能用于当前注册表。
旧 `deadlock-*` 串口目录保留为修图前历史证据，不是当前地图的验收结果。

## Optimization A/B

对同一组用户修正地图、同一块板和同一 COM12 串口测试了默认快速策略与
`CLASSIC_USE_FULL_LOOKAHEAD=1`。完整前瞻五图仍走 `557` 格，没有缩短路径：

| Map | 默认距离 / 耗时 | 完整前瞻距离 / 耗时 |
|---|---:|---:|
| `map_47` | 98 / 457 ms | 98 / 824 ms |
| `map_48` | 129 / 581 ms | 129 / 581 ms |
| `map_49` | 122 / 695 ms | 122 / 866 ms |
| `map_50` | 115 / 581 ms | 115 / 581 ms |
| `map_51` | 93 / 418 ms | 93 / 815 ms |
| **合计** | **557 / 2732 ms** | **557 / 3667 ms** |

完整前瞻总耗时增加约 34%，且没有路径收益，所以最终撤回该实验宏，保留默认快速策略。
这是基于当前输入和通用策略的 A/B 决策，不依赖地图编号、固定坐标、预录路径或测试顺序。

## Board Verification

```text
Keil: D:\keil\UV4\UV4.exe
Compiler: ARMCLANG V6.24
Target: nor_sdram_zf_dtcm_v6
Board serial: COM12 @ 115200
Defines: SDBG_ENABLED=1; CLASSIC_USE_FULL_LOOKAHEAD 未定义
Keil config SHA-256: 8CD7C678F5348EAABC9F31829625E26D87B148F437641FD4118C32C2C75FE5CE
NXP DFP: 26.03.00
```

最终全量构建与烧录：

```text
Code=538468 RO-data=46220 RW-data=1096 ZI-data=8926648
0 Error(s), 0 Warning(s)
AXF SHA-256: 1474F30485A012E03971715ED855E88624C9070B746F834E7F2C49633FCE393E
Erase Done / Programming Done / Application running
```

最终 COM12 捕获按固定顺序执行 `map_3,47,48,49,50,51`。前置与结束复验都确认
RT-Thread shell、内存、线程和 `sdbg_list` 正常；每图的 AI canonical replay 完整，
`Solved=YES` 且最终活动箱为 0。

## Host Verification

```text
python unittest: 117/117 PASS
C++ host tests: 9/9 PASS
SEMANTIC-SCHEDULER-NEUTRALITY GREEN
TASK-SPAN GREEN
PLANNING-TRANSACTION GREEN
git diff --check: PASS
```

## Evidence

- `docs/verification/2026-08-09-map47-51/user-fixed-baseline/`：默认策略五图串口与 AI replay。
- `docs/verification/2026-08-09-map47-51/user-fixed-full-lookahead/`：完整前瞻 A/B 串口与 AI replay。
- `docs/verification/2026-08-09-map47-51/user-fixed-final-sdbg/`：正式配置 `map_3/47-51` 最终串口验收。
- `docs/verification/2026-08-09-map47-51/build-flash/`：本轮默认、A/B 和最终构建/烧录日志。

## Commit 4 项核对

- [x] **决策块数值**：生产决策只依赖当前地图、当前状态和通用 Sokoban 规则；无地图 ID、
  固定坐标、路径哈希或测试顺序分支。
- [x] **helper 选档正确**：未修改运动 helper、PID、profile、任意角评分或候选预算。
- [x] **global 残留**：地图修正和 Keil 调试开关不新增跨任务状态。
- [x] **流程/结构对称**：Classic 原有求解与执行链不变；完整前瞻仅作为 A/B 固件测试，
  最终配置已撤回。
