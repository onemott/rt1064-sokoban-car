# Classic 非目标中转整链验证 - 2026-08-11

## 结论

Classic 现可识别并采用以下通用整链：先把一个箱子直推到非目标中转格，完成占用下一推支撑位
的箱子，再把中转箱推入原分配目标，最后求解剩余任务。只有整链车辆格距严格小于原基线时才
采用；生产代码不读取地图名、固定坐标、预录动作或测试顺序。

定向图 `map_54` 在板端注册索引为 59。最终固件规划距离为 39，原路径为 53，顺序为：

1. `(6,4) -> (8,4)`：箱子进入非目标中转格。
2. `(8,3) -> (9,3)`：完成占用支撑位的箱子。
3. `(8,4) -> (8,7)`：继续完成中转箱。
4. 完成剩余两个箱子。

## 根因与修复

旧候选生成仍要求当前箱能直接到最终目标。下一次转向所需支撑格被另一箱占据时，直达代价为
`INF`，因此合法的中转链在评分前就被过滤；同时旧评分没有把支撑箱完成和中转箱续推作为同一
条执行链兑现。

修复后从当前箱、分配目标、支撑箱和下一推方向的相对几何关系生成中转端点。评分和执行统一
使用“中转前缀 + 支撑箱完成 + 中转箱完成 + 剩余任务”，并保留既有精确/有界搜索预算。

## 构建与烧录

```text
Keil: D:\keil\UV4\UV4.exe
Compiler: ARMCLANG V6.24
Target: nor_sdram_zf_dtcm_v6
Program Size: Code=559620 RO-data=48860 RW-data=1096 ZI-data=8926648
Result: 0 Error(s), 0 Warning(s)
AXF SHA-256: 075B3913C5C61DAB44EAA9EDFE5CEB025D03DC8B06E20545C4FF683FFDE32A5D
Flash: Erase Done / Programming Done / Application running / Flash Load finished
```

`RDDI-DAP Error` 出现在 `Application running` 之后，是该板已有的下载器退出提示；烧录完成标记
完整。

## 板端 SDBG

串口为 `COM12 @ 115200`，仅运行 `sdbg_load`、`sdbg_solve`、`sdbg_info`、`sdbg_ai all`，没有
启动实车运动执行器。

| 样本 | Solved | 帧/动作 | 规划距离 | 最终状态 |
|---|---|---:|---:|---|
| `map_54`（索引 59） | YES | 20/19 | 39 | 4 箱全部 `done`，`truncated=0` |
| 固定随机样本 `map_51` | YES | 41/40 | 93 | 8 箱全部 `done`，`truncated=0` |

`verify_target_entry_log.ps1` 对合并日志报告：19 次推箱、12 次完成、0 违规。随机样本在测试前
一次性确定为 `map_51`，没有因结果重抽。

## 主机回归

- 12 个 C++ 测试：全部通过。
- `motion_s_curve_profile_test.c`：通过。
- 8 个无需串口参数的 PowerShell 源码门禁：全部通过。
- Python unittest：118 项中 116 项通过。两项既有失败为 `maps.h` 注册表重复 `map_5`，以及
  当前 `SDBG_ENABLED=1` 与正式默认值测试期望 `0` 不符；本任务未修改这两项。
- `git diff --check`：通过。
- 临时 `[DEBUG-PPFX]` 探针已从生产代码删除，只在禁止残留的测试断言中出现。

语义 typed/unresolved 日志门禁不适用于这两张 Classic dry-run；未伪造对应识别日志。

## 证据文件

- `keil-rebuild.log`：最终全量编译日志。
- `keil-flash.log`：最终烧录日志。
- `com12-map59-map51.txt`：两张图的完整串口与 canonical replay。
- `python-unittest.log`：118 项 Python 回归输出。

## Commit 4 项核对

- [x] **决策块数值**：中转端点和整链距离只由当前地图、箱子、车辆和目标状态推导；没有固定
  坐标、地图 ID、路径哈希或测试顺序。
- [x] **helper 选档正确**：未修改或旁路运动 profile、bucket、direction helper；所有动作仍由
  `execute_plan_step_by_step()` 统一执行。
- [x] **global 残留**：未新增跨线程 global；候选状态为求解局部变量，模拟事务退出即回滚并
  失效缓存视图。
- [x] **流程/结构对称**：中转、支撑箱完成、中转箱续推均走相同子任务规划、目标入口检查、
  统一执行和完成提交；失败进入既有错误收口，没有新执行旁路或无门控日志。
