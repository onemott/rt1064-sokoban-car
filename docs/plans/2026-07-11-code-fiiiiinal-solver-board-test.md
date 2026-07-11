# code_fiiiiinal 求解器迁移板测矩阵

## 状态与边界

- 固定来源：`code_fiiiiinal/Project/CODE/semantic_solver_port.cpp` 哈希 `7dacec68b93db00a7ce698068334f7d49814abdc`；头文件哈希 `fb7dd338116eb641dfeb562be0df1804c234f4b9`。
- 当前固件只有 `execute_plan_step_by_step()` 一个比赛动作执行器；不存在 Pure Pursuit 或运行时双执行器分派。
- 本文只准备板测步骤，尚未替用户执行实车测试。`sdbg_solve` 是板上 dry-run，只验证规划与 replay；运动、ABS、pending 和返航门禁必须另走真实 OpenMV 地图链板测。

## 当前真实 sdbg 命令

命令来自当前 `Project/CODE/solver_debug.cpp` 的 `MSH_CMD_EXPORT`：

```text
sdbg_list
sdbg_load <index>
sdbg_solve
sdbg_step
sdbg_back
sdbg_auto [interval_ms]
sdbg_stop
sdbg_reset
sdbg_info
```

`sdbg_prof` 仅在 `SOLVER_PROFILE_SEGMENTS=1` 时注册。当前 `maps.h` 默认 `SDBG_ENABLED=0`，因此默认比赛固件不会注册任何 `sdbg_*`；板上 replay 固件需在 Keil C/C++ Define 中临时加入 `SDBG_ENABLED=1`，不要改源码参数。当前多图表为 `map_1..map_20`，实际索引是 `0..19`；导出说明里的 `<0-15>` 是过时文字，范围以 `sdbg_list` 和 `sdbg_load` 的运行时输出为准。

每张图的标准采集顺序：

```text
sdbg_load <index>
sdbg_solve
# 等待 [SDBG] Solve ended
sdbg_info
sdbg_auto 200
```

需要定位单帧时使用 `sdbg_step` / `sdbg_back`；重跑前使用 `sdbg_reset`。dry-run 在 `PHASE0_AUTO_MODE_BY_LEVEL=1` 下按地图字符自动判定 Classic/Semantic，手工 `semantic_set_mode` 会被 `solve_impl()` 的地图真值覆盖。Bomb 是 Classic/Semantic 上叠加 TNT 数据，不是另一套执行器。

## 三组合矩阵

| 组合 | 地图与索引 | 主要门禁 | 通过标准 |
|---|---|---|---|
| Classic x step-by-step | 无 TNT：`map_14=13`、`map_15=14`、`map_18=17`、`map_19=18`、`map_20=19` | Classic pair/delta assignment、initial/post-push gain 的无炸弹退化路径、bool dispatcher | `Solved: YES`；全部箱子完成；无 `P2 stuck`；不存在 PP 日志；失败时不得进入 Phase 3 |
| Semantic x step-by-step | 快照/回归：`map_1=0`、`map_2=1`、`map_3=2`、`map_4=3`、`map_6=5`、`map_7=6`、`map_8=7` | 闭包、当前点/途中观察、公共推箱前缀、PreID 单动作返回、Phase 2 两层 sequence | 识别未完成不得进入 Phase 2；每次安全前缀后重新规划；最终无 pending task、无 `P2 stuck` |
| Bomb x step-by-step | Semantic+TNT：`map_1=0`、`map_2=1`、`map_8=7`；Classic+TNT：`map_16=15`、`map_17=16` | residual TNT、Classic delta/gain、chain bomb、爆炸后 epoch 失效 | 每次只提交一个 `EXPLODE`；墙/TNT 状态更新后回到规划入口；不得继续消费爆炸前旧 suffix；剩余箱任务仍完成 |

## 固定快照关键决策锚点

下列是固定快照日志/汇总的对照锚点，不要求当前安全外壳逐帧数量完全相同；若决策类别或完成状态不同，必须保留当前串口日志再分析，不能直接调参数。

| 地图 | 快照锚点 | 当前板测关注 |
|---|---|---|
| `map_1` (`sdbg_load 0`) | 最终汇总 `Ended=True`、85 frames/84 moves；PreID 会在 Phase 1 前提交一次炸墙，识别过程中允许交织公共推箱进度 | 首次爆炸后必须重新规划；Phase 1 的 PUSH 不能假定未识别目标；最终不得遗留单箱 `P2 stuck` |
| `map_2` (`sdbg_load 1`) | 最终汇总 `Ended=True`、74/73；历史关键链为死锁箱需要分次 TNT 解墙，最终状态锚点为 Phase 1 推 A、Phase 2 完成 B | chain 每轮最多炸一墙；第二墙必须基于更新后的 grid/TNT 重算；保护 essential bomb，不因存在可推箱而永久屏蔽 chain |
| `map_8` (`sdbg_load 7`) | 最终汇总 `Ended=True`、59/58；关键阶段锚点为 PreID 炸墙、Phase 1 推 A、Phase 2 完成 C | 检查方向感知路径、观察/推箱交织和 sequence 选择；爆炸后旧计划尾部不得继续执行 |

## 回归批次

1. 基本稳定基线：依次跑 `map_2`、`map_3`、`map_4`，三张都必须 `Solved: YES`，无 `P2 stuck`、replay 截断或未完成箱。
2. 新问题回归：依次跑 `map_6`、`map_7`、`map_8`，重点保存首个观察、首个 PUSH、首个 EXPLODE、每次任务重选和最终 `sdbg_info`。
3. 快照对照：单独重跑 `map_1`、`map_2`、`map_8`，按上表核对关键决策类别；帧数变化需能由当前 replay/安全动作解释。
4. Classic 基线：跑 `map_14`、`map_15`、`map_18`；再用 `map_16`、`map_17` 覆盖 Classic+TNT，确认仍只有 step executor。

## 真实执行与失败门禁

以下项目必须使用真实 OpenMV 地图和运动链，不能用 dry-run 代替：

| 场景 | 操作 | 必须观察到 | 禁止结果 |
|---|---|---|---|
| 正常动作闭环 | 分别完成 Classic、Semantic、Bomb 一关 | MOVE/PUSH/EXPLODE 均从 step executor 出口记录；任务完成后才进入 dock | PP/平滑路径日志、双执行器选择 |
| 执行失败 | 在一条 MOVE/PUSH 运动中制造可恢复的到位失败或位姿失配 | `Move failed: ...` 或 `Pose desync -> abort`；本轮停止，保留失败上下文 | 继续消费当前计划尾部、进入 Phase 3、递增关卡计数 |
| pending flush 失败 | 先形成 collision-margin pending，再让显式 recenter 失败 | `[MARGIN-RECENTER] retain pending after failed flush`；退出收口保留 pending；Phase 3 出现 `refuse absorb ... phase3_dock` | 清掉失败 pending、执行 dock、触发下一关 |
| 返航失败 | 箱任务完成后让 dock 视觉运动返回非 `REACHED` | `dock visual target not reached` / `Keep current level active` | `g_auto_run_count++`、`Level completed`、`$REMAP$` |
| 正常返航 | 任务完成且 dock 明确 `REACHED` | dock 成功日志后才出现 `Level completed`，关卡计数只增加一次 | 未到 dock 提前切关、重复递增 |

## 回传记录

每个失败或偏差至少保留：地图名/索引、固件 commit、`sdbg_info`、完整 `[PREID]`/`[INTERLEAVE]`/`[PHASE2]`/`[MARGIN-RECENTER]`/`[P3-RETURN]` 段，以及首次偏离前后各 20 行。实车结果回填时区分 `dry-run 规划通过`、`板上物理通过` 和 `尚未测试`。
