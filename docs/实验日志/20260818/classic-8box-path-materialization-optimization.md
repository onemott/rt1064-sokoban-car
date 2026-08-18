# Classic 8 箱路径物化优化验证

日期：2026-08-18

## 范围

- 只优化 Classic 子任务成功路径的内存分配和所有权交接。
- 不修改搜索深度、候选数、Hungarian/前瞻排名、死锁剪枝、地图规则或控制逻辑。
- 生产代码不读取地图 ID、测试顺序、历史耗时或期望路径。

## 实现

- `SimpleVector` 增加 move 构造和 move 赋值；转移现有 storage，不申请新内存，
  moved-from 对象恢复为空且可安全析构。
- `reconstruct_path()` 对 parent chain 做一次计数，再按最终有效 action 数一次分配。
- `make_subtask_success()` 及其 direct/L/monotone/tail 局部候选采用 move 交接；
  缓存仍保留必要的独立副本，不改变缓存生命周期。

## 主机验证

- 先写 move/精确容量门禁并确认红灯：move 资源测试 5 项失败，源码门禁失败。
- 实现后 `simple_vector_resource_test` 与 `verify_solver_robustness_source.ps1` 通过。
- `Project/tests` 21 个 C/C++ 主机测试全部通过。
- 13 个可直接运行的 PowerShell 源码门禁通过；全局另有一个与本改动无关的既存
  `verify_s_curve_jerk_wiring.ps1` 字符串门禁失败，3 个日志检查工具要求显式 `-Path`。

## 构建与下载

- Target：`nor_sdram_zf_dtcm_v6`
- ARMCLANG V6.24：`Code=608140 RO-data=40388 RW-data=1632 ZI-data=14170340`
- 结果：`0 Error(s), 0 Warning(s)`
- AXF SHA-256：`3DF5102ED1B28E0F8BD349D45B51CAE8D7B3C8C6876F75372B8176D5351DBA88`
- 下载：`Erase Done. Programming Done. Application running ... Flash Load finished`
- 应用启动后的 `RDDI-DAP Error` 按项目既有判据不影响下载成功。

## 板端 A/B 口径

- 端口：COM12，115200 baud
- 模式：Classic，blast radius 1
- 顺序：当前 registry index 4..18，一次固定全表
- 基线目录：`%LOCALAPPDATA%/Temp/car_guo_bbaa013_classic_20260818`
- 优化目录：`%LOCALAPPDATA%/Temp/car_guo_move_opt_classic_20260818`
- 复测目录：`%LOCALAPPDATA%/Temp/car_guo_move_opt_recheck_map42_idx13_20260818`

| 指标 | bbaa013 基线 | 优化固件 | 变化 |
| --- | ---: | ---: | ---: |
| Phase 2 总耗时 | 49706 ms | 38010 ms | -23.5% |
| Phase 2 中位数 | 3131 ms | 2516 ms | -19.6% |
| Phase 2 最大值 | 6334 ms | 4414 ms | -30.3% |
| subtask_full | 48167 ms | 36608 ms | -24.0% |
| subtask_finish | 15334 ms | 4543 ms | -70.4% |
| subtask_player | 9666 ms | 9687 ms | +0.2% |
| subtask_path | 5482 ms | 5484 ms | 0.0% |
| subtask_transition | 2469 ms | 2463 ms | -0.2% |

所有 profiler metric 的调用次数与基线完全一致。首次全表 15 图均收到
`Solve ended`、`Solved=YES`、active boxes=0；moves 与 grid distance 保持基线结果。

## 回放异常闭环

首次全表的 index 17（map_42）在 `sdbg_ai all` 输出阶段出现 UART 文本拼接和丢行：
原始文本只有 65 行/12056 bytes，步骤乱序且多行互相覆盖，但求解摘要仍为
43 moves、distance 115、active boxes=0。该次捕获不计为 canonical 通过。

按识别审计规则固定复测：

- 定向复现：index 17（map_42），43/43 帧完整，canonical SHA 恢复为基线
  `9B4EA248...D15CD5`，无 replay invariant violation。
- 一次随机选定附加样本：index 13（map_38），选定后未重抽；35/35 帧完整，
  canonical SHA 与基线一致，无 replay invariant violation。

复测因同图 warm cache 命中，仅用于正确性，不纳入性能统计。
