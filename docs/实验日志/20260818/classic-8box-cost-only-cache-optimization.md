# Classic 8 箱 cost-only 缓存优化验证

日期：2026-08-18

## 目标与取舍

目标是在不改变任何 map 的 canonical 路径、候选覆盖或控制逻辑的前提下，继续降低
8 箱 Classic 求解时间。生产决策只依赖当前地图、当前状态和通用推箱子规则。

本轮执行三项严格等价操作：

1. Classic 只需要成本时，精确 subtask cache 命中直接返回预计算成本，不复制完整路径。
2. `SimpleVector` copy assignment 只清写 active prefix，不清零不可观察的空闲 capacity。
3. `reconstruct_path()` 在收集 parent chain 时同步计数，删除一次完整 chain 遍历。

没有执行 bounded-horizon memo、玩家状态 canonicalization、延迟 transition action 物化、
降低搜索深度/候选数或修改死锁剪枝。前三项缺少足够重复率证据或存在 tie-break/路径变化风险，
后两项会直接缩减搜索覆盖。

## 等价性约束

- cost-only 快路位于既有完整精确 key 比较之后；hash 相同但精确序列不同不能命中。
- 缓存成本来自最终 direct/L/monotone/tail rewrite 后路径，并使用原
  `score_classic_box_route()`。
- 仅当路径满足既有目标入口闭包才标记成本有效：选中目标当前可用、它是第一个到达的
  可用目标，并且最后一次 push 停在该目标。
- cache miss、无有效成本、非 Classic、bomb、完整路径调用和资源耗尽继续走原路径。
- 单箱 legacy/vehicle 双成本比较期间关闭 cost-only 请求，比较仍取得两条完整路径。
- 请求状态在调用后恢复；每次 subtask 开始清除结果状态，不向后续求解残留。

## TDD 与主机验证

- 先加入失败测试：旧 copy assignment 清零空闲 capacity；旧路径重建存在第二次遍历；
  旧 cache hit 在成本调用中仍复制完整路径。
- 实现后 `simple_vector_resource_test`、`verify_solver_robustness_source.ps1` 通过。
- `Project/tests` 21/21 C/C++ 主机测试通过，`git diff --check` 通过。
- 其余源码门禁中，项目既存 `verify_s_curve_jerk_wiring.ps1` 仍因 PWA 字符串映射检查失败，
  与本轮文件和行为无关；未为通过门禁改动运动参数或 PWA。

## ARM 构建与下载

- Target：`nor_sdram_zf_dtcm_v6`
- ARMCLANG V6.24：`Code=609284 RO-data=40388 RW-data=1632 ZI-data=14301412`
- 结果：`0 Error(s), 0 Warning(s)`
- AXF SHA-256：`CB0C52B7D080C9814BC109566A0FD9974D7E96C73482BCC29DC42A72984D6CD5`
- 下载：`Erase Done. Programming Done. Application running ... Flash Load finished`
- 应用启动后的 `RDDI-DAP Error` 出现在成功运行消息之后，按项目既有判据不影响下载成功。

结束串口检查：COM12 @ 115200，map_43 `Solved=YES`，auto-play stopped；SDRAM
`max used=6932656`、`available=10669368` bytes。

## 固定板端 A/B

- 模式：Classic；blast radius 1。
- 固定顺序：registry index 4..18，一次冷启动全表，不重抽、不改变预算。
- 基线：`8da60b1`，`%LOCALAPPDATA%/Temp/car_guo_move_opt_classic_20260818`。
- 最终：`%LOCALAPPDATA%/Temp/car_guo_cost_only_final_classic_20260818`。

| 指标 | 8da60b1 | 本轮 | 变化 |
| --- | ---: | ---: | ---: |
| Phase 2 总耗时 | 38010 ms | 37186 ms | -2.17% |
| 总求解耗时 | 38450 ms | 37623 ms | -2.15% |
| `subtask_full` calls/hits | 55480 / 18272 | 55480 / 18272 | 相同 |
| `subtask_full` time | 36608 ms | 36433 ms | -0.5% |
| `subtask_player` calls | 2350396 | 2350396 | 相同 |
| `subtask_path` calls | 2100918 | 2100918 | 相同 |
| `subtask_transition` calls | 3818408 | 3818408 | 相同 |

15 张地图全部收到 `Solve ended. Complete: YES`；moves、planned grid distance 和完整
`[SDBG_AI] step` 状态序列逐图一致，所有 profiler metric 调用次数一致。map_40 保持
36 moves / 97 grid distance。

上一轮 map_42 的优化目录文件是已记录的 UART 拼接/丢帧样本，本轮没有把它误判为路径变化，
而是按固定失败样本使用 `bbaa013` 完整基线复核：当前与基线均为 44 帧，逐行一致；其余
14 图直接与 `8da60b1` 比较。因为完整 replay 状态序列与各自已验证基线相同，既有 replay
安全不变量保持零 violation。

## Commit 前 4 项核对

- [x] 决策块数值：缓存值由原 `score_classic_box_route()` 对同一最终路径计算，物理/规划
  含义一致；无运动 d_X/d_Y 或参数改动。
- [x] helper 选档：目标入口 helper 接收当前 start/target、当前目标状态及原
  `TARGET_ENTRY_ANY_TYPE` Classic 语义；未调用运动 profile/direction helper。
- [x] global 残留：cost-only 请求调用后恢复；每次 subtask 清 hit 状态；单箱双成本比较
  临时关闭后恢复，不继承到下一次求解。
- [x] 流程/结构对称：完整路径、cache miss、retry、非 Classic 和失败路径保持原结构；
  新快路只在精确命中且成本已通过通用闭包时返回，不进入执行器或控制流。
