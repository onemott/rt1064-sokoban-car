# Path Planning map_47-map_51 Verification - 2026-08-09

## Outcome

`map_49`、`map_50` 和 `map_51` 的八箱规划已在板端修复并通过。固定随机非回归样本
`map_3` 同时通过，说明修复未破坏已有小图路径。

`map_47` 和 `map_48` 不是同一算法缺陷：输入在标准 Sokoban 只推不拉规则下包含静态死锁箱。
完整前瞻能完成其余 7 个箱，最后稳定停在该箱；除非授权修改地图输入，否则不存在合法的
8/8 解。本次没有通过地图编号、固定坐标、预录路径或放宽物理规则伪造结果。

| Map | 结论 | Active | 规划距离 | 求解耗时 | Replay 违规 |
|---|---|---:|---:|---:|---:|
| `map_3` | Solved | 0 | 51 | 240 ms | 0 |
| `map_47` | 输入静态死锁，完整前瞻完成 7/8 | 1 | 93 | 73 ms | 0 |
| `map_48` | 输入静态死锁，完整前瞻完成 7/8 | 1 | 97 | 976 ms | 0 |
| `map_49` | Solved | 0 | 122 | 694 ms | 0 |
| `map_50` | Solved | 0 | 115 | 579 ms | 0 |
| `map_51` | Solved | 0 | 93 | 416 ms | 0 |

固定随机样本为 `map_3`，在本轮开始时选定，失败时不得重抽，本轮未重抽。

## Root Cause

`map_49` 原始失败为：

```text
Push object missing at (4,8)
```

实际求解计划允许后续箱子经过一个已经被前箱消费的目标。比赛规则是正确送达后箱子和目标
一起消失，所以该坐标随后只是普通可通行格。

两个路径重写模拟器原先调用 `box_reached_completion_target()`，只判断推后坐标是否位于原始
目标集合中，没有推进“目标已经消费”的局部状态。旧代码再通过扫描后续 PUSH 的
`pushed_again` 猜测当前箱是否应停用；这依赖计划形状，无法表达“目标只消费一次”，于是后续
箱经过旧目标时被错误停用，下一推找不到箱子。

修复覆盖完整重写链：

1. `safe_any_angle_rebuild_move_runs()` 从当前 Classic/Semantic 运行态初始化局部
   `sim_target_available`。
2. `execute_plan_step_by_step()` 的保护点模拟和低转向重写模拟维护同样的目标可用状态。
3. 只有箱子进入当前仍可用目标时，才消费目标并停用该箱；已消费目标不再重复完成。
4. 删除 `pushed_again` 路径形状推断。
5. Classic 跨任务扩展失败时，调用方恢复首个完整合法单箱计划，扩展器的部分输出不会泄漏。

状态只来自当前地图、当前箱/目标状态和通用完成规则。未改变候选排名、前瞻预算、任意角评分、
运动参数、PID、profile、识别协议或完成语义。

## Static Deadlock Proof

坐标以下均为 0-based `(row,col)`。

### map_47

- 死锁箱初始位于 `(10,9)`，其下一行 `row=11` 是完整外墙。
- 向上推要求车辆站到 `(11,9)`，该格是墙；向下推的落点 `(11,9)` 同样是墙。
- 因此箱子只能在 `row=10` 水平移动，而该行没有目标，无法完成。
- 完整前瞻板端诊断合法完成其余 7 箱后剩 1 箱，零回放违规。

### map_48

- 死锁箱初始位于 `(1,8)`，其上一行 `row=0` 是完整外墙。
- 向下推要求车辆站到 `(0,8)`，该格是墙；向上推的落点 `(0,8)` 同样是墙。
- 因此箱子只能在 `row=1` 水平移动，而该行没有目标，无法完成。
- 完整前瞻板端诊断合法完成其余 7 箱后剩 1 箱，零回放违规。

原始 `C:\Users\lenovo\Desktop\car_guo\Project\CODE\maps.h` 包含相同布局，未找到可替换的
权威版本。若要求两图必须 8/8，需要先由用户授权并给出修正后的地图输入。

## Board Verification

环境：

```text
Keil: D:\keil\UV4\UV4.exe
Compiler: ARMCLANG V6.24
Target: nor_sdram_zf_dtcm_v6
Board serial: COM12 @ 115200
Registry: map_0..map_51 (52 maps)
Registry SHA-256: CDE1C46EB7FC40BB572BEF09700171AFAA0E946468CA1F0FA94CB74780C1E7EC
```

最终 SDBG 验证构建：

```text
Code=538468 RO-data=46224 RW-data=1096 ZI-data=8926648
0 Error(s), 0 Warning(s)
AXF SHA-256: 646F55A9B6C4BED8E31D593BA3808FA0505B1FBCC5F2410826079A1D7E05585A
Erase Done / Programming Done / Application running
```

`map_3/49/50/51` 均通过 AI canonical replay，且为：

- 0 car/box overlap；
- 0 wall deletion；
- 0 multi-box push；
- 0 discontinuous vehicle frame；
- 0 split same-direction push run；
- 0 replay invariant violation。

`map_47/48` 的完整前瞻诊断同样满足上述安全不变量，失败标记仅为无合法 8/8 解后的 `abort`。

最终正式配置已移除临时 `SDBG_ENABLED=1`，保留用户升级的
`NXP.MIMXRT1064_DFP.26.03.00`。正式全量构建和烧录为：

```text
Code=521740 RO-data=30204 RW-data=1092 ZI-data=8926652
0 Error(s), 0 Warning(s)
AXF SHA-256: 028A84632850F83423905AD6061DF542FB326E6AD3A4A1513A307954C03B5D26
Erase Done / Programming Done / Application running
```

正式固件烧录后再次通过 COM12 检查：RT-Thread 正常启动，`list_thread` 返回 `display`、
`omvwd`、`omvmap`、`buzzer`、`tshell`、`tidle0`、`main`，且 `sdbg_list: command not found`，
确认板上运行的是关闭 SDBG 的交付配置。

## Host Verification

```text
python unittest: 117/117 PASS
C++ host tests: 9/9 PASS
SEMANTIC-SCHEDULER-NEUTRALITY GREEN
TASK-SPAN GREEN
PLANNING-TRANSACTION GREEN
git diff --check: PASS
```

系统 Python 未安装 `pytest`，报错为 `No module named pytest`；项目的完整 unittest 入口已通过。

## Evidence

- `docs/verification/2026-08-09-map47-51/solved-sdbg/`：`map_3/49/50/51` 原始串口、AI replay 和汇总。
- `docs/verification/2026-08-09-map47-51/deadlock-default/`：`map_47/48` 默认配置终止证据。
- `docs/verification/2026-08-09-map47-51/deadlock-map47-full-lookahead/`：`map_47` 完成 7/8 后死锁证据。
- `docs/verification/2026-08-09-map47-51/deadlock-map48-full-lookahead/`：`map_48` 完成 7/8 后死锁证据。
- `docs/verification/2026-08-09-map47-51/build-flash/`：诊断、最终 SDBG 和正式配置构建/烧录日志。
- `docs/verification/2026-08-09-map47-51/final-release-serial-smoke-commands.log`：正式固件启动复验。
