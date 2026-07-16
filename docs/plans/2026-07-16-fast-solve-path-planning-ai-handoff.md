# fast_solve 路径规划 AI 交接

> 更新日期：2026-07-16
> 工作仓：`C:\Users\lenovo\Desktop\fast_rount`
> 历史资料仓：`C:\Users\lenovo\Desktop\vision_rt1064`
> 当前分支：`fast_solve`，禁止把本文或后续求解器改动提交、合并或推送到 `main`

本文汇总 `vision_rt1064` 中与路径规划直接相关的设计、迁移和实验文档，并用
`fast_rount` 当前源码、提交记录和 COM12 验收结果校正历史结论。它是下一位 AI 的首读入口，
不是逐篇历史文档的替代品。

## 1. 接手后先做什么

1. 确认仓库和分支，不能在 `main` 上工作：

   ```powershell
   Set-Location C:\Users\lenovo\Desktop\fast_rount
   git status --short --branch
   git branch -vv
   git log -1 --oneline --decorate
   ```

   `fast_solve` 跟踪 `upstream/fast_solve`。2026-07-16 已把
   `upstream/main@40f5d76` 合并进本分支；规划器实现仍以 `a3e45a7` 为性能检查点，后续
   `d26f25f` 只拆分同值观察 margin。不要根据文档提交或主机验收工具提交误判规划器发生变化。

2. 阅读本文件、根 `AGENTS.md`、`Project/AGENTS.md` 和 `CHANGELOG.md` 顶部。

3. 保留未跟踪的 `new_rount_plan/`。它是用户提供的规划器来源快照，不得删除、覆盖、
   `git add` 或提交。

4. 修改前检查目标文件差异。只精确暂存本次文件，禁止 `git add .`。

5. 若要修改算法，先保存失败图与五张 fast-solve 基线图的完整 `sdbg_ai all`，再提出可证伪的
   通用假设。禁止地图编号、固定坐标、对象 ID 特例或离线预解。

## 2. 当前仓库身份

| 项目 | 当前事实 |
|---|---|
| 工作分支 | `fast_solve`；只允许向 `upstream/fast_solve` 推送 |
| 禁止目标 | `main` 和 `upstream/main`；不得 merge/rebase/cherry-pick 到 main |
| 已验证规划器 | `a3e45a7` 的通用快速语义搜索，已包含在当前 `Project` |
| 最新 main 同步 | `upstream/main@40f5d76` 已由 merge commit `219aba2` 合入 `fast_solve` |
| 规划器检查点 | `a3e45a7`；当前 main 后续只含同值 margin 拆分和 SDBG 主机门禁修复 |
| 来源快照 | `new_rount_plan/semantic_solver_port.{cpp,h}`，与 `a3e45a7` 快照一致 |
| 后续差异 | `d26f25f` 只把观察碰撞距离拆为箱子/目的地两个同值参数，未改规划决策 |
| 与最新 main 的规划/运动差异 | `semantic_solver_port.{cpp,h}`、`motion_model.{c,h}`、`speed_control.{c,h}` 均无差异 |
| `Project/CODE` 分支差异 | 无；最新 main 已包含 `SDBG_ENABLED=1` |

当前 `Project/CODE/semantic_solver_port.{cpp,h}` 的 SHA-256 分别为：

```text
DE2E2DA818864301752D2861D49BD0FBC01DDAD411882E62EA6339443CA6A8F4
3CC1C6419C249E17660BFBBCD31FC00FE0C6B107039A1119607EF1D6CEB50842
```

不要用 `new_rount_plan/` 整文件覆盖 `Project`。当前文件在快速规划器之上还保留了后续的观察
margin 拆分和主仓安全外壳。

## 3. 资料索引

下表路径均相对 `C:\Users\lenovo\Desktop\vision_rt1064`。历史文档中的行号、COM8、旧分支、
旧宏默认值和旧性能数字可能已过时；函数语义可参考，当前事实必须回到 `fast_rount` 源码确认。

| 文档 | 用途 | 当前读取方式 |
|---|---|---|
| `Project/AGENTS.md` | 当前求解器规则、已知故障、COM12 和 fast search 结论 | 首读；再由本文件校正仓库路径 |
| `docs/competition-brief.md` | 地图、交付、TNT、外墙、计时和返航规则 | 领域不变量 |
| `docs/rt1064-high-speed-memory.md` | ITCM/DTCM/OCRAM/SDRAM 布局与验证方法 | 内存参考；以当前 map 文件为准 |
| `docs/plans/v30-port-staged-investigation.md` | v30、frommao、decision graph、PreID 的路线比较 | 历史分析；v30 不是生产入口 |
| `docs/plans/frommao-port-progress.md` | decision graph 与 PreID 分阶段移植记录 | 理解来源和 cache 失效义务 |
| `docs/plans/fastcode-merge-plan.md` | 强观察炸墙、A* 节点池和 player BFS 优化来源 | 历史演进；能力已合入 |
| `docs/plans/2026-07-11-code-fiiiiinal-solver-port-design.md` | 规划器与当前执行/运动外壳的所有权边界 | 当前仍有效 |
| `docs/plans/2026-07-11-code-fiiiiinal-solver-port-inventory.md` | 七类能力的函数级迁移清单 | 查符号和调用点 |
| `docs/plans/2026-07-11-code-fiiiiinal-solver-board-test.md` | Classic/Semantic/Bomb 板测矩阵 | 命令需以当前 SDBG 工具为准 |
| `docs/plans/2026-07-12-code-fiiiiinal3-full-port.md` | 最后一轮算法增量的实施顺序 | 已完成的计划记录 |
| `docs/plans/2026-07-12-yizhi-four-safety-restorations.md` | Phase 0、单执行器、SDBG、heap 四项安全恢复 | 当前边界依据 |
| `docs/plans/solver_bomb_chain_optimization.md` | assignment/path/chain bomb 的数学动机和有界性 | 解释材料，不当作当前参数表 |
| `docs/实验日志/20260712/code_fiiiiinal3 求解算法完整移植与 1x1-3x3 双爆炸半径验证/函数级迁移矩阵.md` | 最完整的 port/current-replacement/excluded 矩阵 | 迁移边界主证据 |
| 同目录 `综合报告.md` | 3x3 全量、1x1 已知回归和构建证据 | 历史正确性基线 |
| `docs/实验日志/20260712/main 3x3 sdbg 性能基线 47图/综合报告.md` | 47 图性能口径、MAP_INVALID 和 false success 风险 | 历史对照 |
| `docs/实验日志/20260711/算法大改后 20 图 sdbg 与 O 档对比/综合报告.md` | 早期失败图与跨构建性能误判教训 | 只作故障史，不作当前结果 |
| `docs/实验日志/20260713/remove-follower-chain/审计与构建记录.md` | 当前唯一正式位姿链和统一执行器证据 | 运动边界参考 |

`fast_rount` 当前事实还要读取：

- `Project/AGENTS.md`：fast_solve 迁移核对、性能根因和保护行为。
- `CHANGELOG.md` 顶部：当前构建、COM12 历史结果、COM8 默认端口和主机门禁变化。
- `docs/plans/2026-07-16-fast-solve-gate-fix.md`：`delimited-v2` 哈希消歧与旧基线隔离设计。
- `tests/fast_solve_ai_baseline.json`：五图 `compact-v1` 历史 SHA-256；当前明确标记待刷新。
- `scripts/sdbg_capture.py`、`scripts/verify_fast_solve.py`：当前捕获和验收实现。

## 4. 当前规划架构

```text
16x12 运行时地图
  -> solve()/solve_impl(): 解析、建表、模式和状态初始化
     -> Classic: Hungarian + 子任务 A* + 一阶剩余可行性
     -> Semantic:
          Phase 0  首点/沿途观察与模式准备
          PreID    decision graph + bomb delta 拓扑准备
          Phase 1  观察、MCC 闭包、公共安全前缀、滚动重规划
          Phase 2  box/bomb 候选统一比较 + 两层 sequence lookahead
     -> Action: MOVE / PUSH / EXPLODE
        -> execute_plan_step_by_step()
           -> 现有 ABS、margin、pending、PoseObserver 和运动控制
     -> 成功后 Phase 3 以绝对 dock 目标返航
```

Bomb 不是第四套执行器。TNT 叠加在 Classic 或 Semantic 状态上，最终仍生成同一 `Action` 并进入
`execute_plan_step_by_step()`。Pure Pursuit、旧相对 `CAR/VEC/TRACK/CHECK` 和从动轮 KF 链已删除，
不得恢复。

## 5. 路径搜索和性能实现

### 5.1 车辆路径 BFS

- 入口：`SemanticSolver::bfs_path()`，已放入 `AT_ITCM_SECTION_INIT`。
- 状态包含格点与进入方向，用方向连续性代价决定等长路径的转弯偏好。
- 开放集是按状态唯一的 indexed min-heap；`open_pos[row][col][dir]` 支持原位降键，避免历史重复
  条目的线性扫描。
- 墙、箱子和 TNT 先写入阻塞位图，热循环不再线性遍历障碍数组。
- `SOLVER_BFS_EARLY_EXIT=1` 时到达目标即可结束。
- `reduce_path_turns()` 用局部三点窗口做等价转向化简；开放地图观察还可使用等长 L 形路径。

### 5.2 箱体/TNT 子任务 A*

- 主入口：`solve_subtask_by_pos()`，已放入 ITCM；失败兼容入口为
  `solve_subtask_by_pos_with_inactive_retry()`。
- `StateNode` 只保存 box/player、g/h/f、推向、parent 和 action-pool 分段；完整路径不复制进每个
  节点。节点、open list 和 action pool 位于 SDRAM，紧凑访问表位于 OCRAM。
- 四张分散 best-g/turn/parent 表已合并为连续 `SubtaskVisitEntry`；严格劣于当前 best-g 的 stale
  或 dominated 节点直接跳过。
- 玩家父节点使用 4 位 row + 4 位 col 的单字节编码；固定墙和其他物体先形成位图。
- `box_mobility_grid[row][col][reverse_dir]` 按当前固定物理障碍预计算，A* 扩展不重复扫描所有方向。
- `point` 的坐标缩为 `int8_t`，构造、复制、赋值和相等比较强制内联。

### 5.3 缓存

- `CLASSIC_BFS_CACHE` 按目标位置缓存纯墙距离表；墙变化或临时 inactive-box 模拟前后必须失效。
- 子任务 cache 键由 rows/cols、起点、目标、player、墙位图、排序后的其他 box/TNT 物理坐标、
  task 类型、L-rewrite 和 vehicle-cost 模式组成。键不含地图号和对象身份。
- cache 命中后按当前对象重新标记 `PUSH/EXPLODE` 的 `box_char`，因此同一物理任务可跨对象复用。
- 禁止依赖上一张地图的缓存做比赛预热。验收前重新烧录，每张图都按冷启动计时。

### 5.4 编译和存储器

- `semantic_solver_port.cpp` 在 Keil 三个 target 的 file option 中使用 `Optim=3`、`oTime=1`。
- 热搜索主体 `solve_subtask_by_pos()`、`bfs_path()` 位于 64KB ITCM；历史最终占用记录为
  `0x6934/0x10000`。
- 大节点池和动作池保留在 cached SDRAM；紧凑 visit table 在 OCRAM；小路径缓冲在 DTCM。
- 当前 scatter 已具备 ITCM、DTCM、OCRAM、cached SDRAM 和 non-cache SDRAM，不要为此切换到
  `_v5.scf` 或重写链接布局。
- ITCM 函数不能随意加入 `printf`、虚函数或不受控库调用。临时 DWT/阶段探针完成后必须删除，
  新日志必须走现有门控。

## 6. 决策层

### 6.1 Semantic

1. Phase 0 从运行时地图建立箱、目标、TNT 和墙状态，并准备首点/沿途观察。
2. PreID 用 `DecisionGraph` 表示不同格型及可推方向；`DecisionBombDelta/Table` 描述爆炸后的图增量。
   `semantic_preid_pick_bomb_candidate()` 同时检查图可达和物理可达，按拓扑增益、真实炸弹路线和
   已验证语义依赖选候选。一次只提交一个爆炸动作，然后失效缓存并重规划。
3. Phase 1 用 `plan_next_semantic_observation()` 选择可达观察点，MCC 闭包只在观测相容世界唯一时
   合成映射。当前点和沿途观察优先消除重复路程。
4. `semantic_try_interleaved_progress()` 只有在候选目标共享安全 PUSH 前缀，或完整交付后剩余任务
   仍可解时才提前推进。执行后立即回到规划入口，不消费旧 suffix。
5. Phase 2 统一比较完整 box route、严格改善的局部首推、必需/可选 bomb。`decision_rank_phase2_tasks()`
   提供图距离排序，beam 与 `PHASE2_SEQUENCE_LOOKAHEAD_DEPTH=2` 检查后续可解性。
6. 唯一活动箱时，同时计算旧混合成本与真实车辆距离路线；只有非单调候选的车辆距离严格更短
   才替换，避免改变多箱全局顺序。

### 6.2 Classic

1. `classic_solve_greedy()` 为每轮活跃 box/空 target 建成本矩阵。
2. `classic_hungarian()` 给出分配；一阶 lookahead 模拟当前交付后剩余任务，Manhattan 下界可安全
   剪枝昂贵重算。
3. 箱子首次到达任意空目标即截断并交付，随后箱与目标从物理状态消失，再重新分配。
4. 无有限分配时依次使用 assignment/path/chain bomb、gain fallback 和
   `classic_try_buffer_unblock()`；all-INF 箱允许合法 self-buffer，但要防止立即推回形成振荡。
5. 若完整交付封死剩余路线，先执行不落目标的首个安全 PUSH 段，记录 anti-ping-pong 状态后重规划。

### 6.3 TNT 统一语义

- 当前 `BOMB_BLAST_RADIUS=1`，即 Chebyshev 半径 1 的 3x3 爆炸。
- `collect_blast_tiles()` 是唯一爆炸范围、边界、外墙、player 和 active-box 过滤入口。
- `apply_blast_to_grid()` 是唯一真实/模拟墙变更入口。Semantic PreID、residual、Classic
  assignment/path/chain/gain 和 replay 必须使用同一 tile 集。
- 模拟爆炸必须保存并恢复 player、box/TNT 数组、active 状态、grid 和所有相关 cache。
- residual gain 只处理“原本可解，额外炸墙能省路”；INF 基线不能做差值。原本不可解时交给必需
  解锁或多炸弹拓扑规划器。

## 7. 不可破坏的不变量

- 生产决策只读取当前地图拓扑、对象状态、可达性和通用代价；禁止地图号、固定坐标、对象 ID
  特例、离线预解或跨地图预热。
- 地图接收、解析、建表和全部预处理都计入求解时间。
- 已交付箱子的 replay 坐标只是历史快照；inactive/done 箱不得继续阻塞后续路线。常规求路失败时
  才临时移除 inactive 箱重试，并在返回前完整恢复状态和 cache。
- 每帧车辆位置不得等于任一 active 箱位置；最终 active box 数必须为 0。
- `Solve ended`、`solved=1` 或 `PUSH_BOX delivered=1` 单独都不是成功。必须同时检查：无
  abort/stuck/fatal/assertion，AI schema 完整，阶段正常结束，无 active 残留和车箱重叠。
- MOVE/PUSH 压缩动作按真实网格距离计分，不按段数计分。
- 搜索池、候选数、beam、memo 和 PreID 迭代必须保持有界；池耗尽或分配失败要明确返回，禁止
  无限重试。
- 修改候选顺序或 tie-break 后不能只看“能解完”；必须比较 frames、moves 和规范化 AI 路径哈希。

`tests/fast_solve_ai_baseline.json` 当前保存的是外部 COM12 验证机生成的 `compact-v1` 历史哈希。
该格式会丢失坐标字段边界，现已由 `delimited-v2` 替代；旧哈希只作历史证据，不能继续通过当前
验证器。坐标和哈希只存在于测试门禁，不是生产代码中的地图特例。

## 8. 规划器与运动控制边界

| 规划器可修改 | 必须保留的 Project 外壳 |
|---|---|
| BFS/A*、启发式、通用代价、候选排序 | `execute_plan_step_by_step()` 的动作和失败事务 |
| Hungarian、beam、sequence lookahead、deadlock/buffer | ABS 1 基浮点位姿、固定 50ms 回放和残差修正 |
| observation、MCC closure、PreID、bomb delta/gain | box/target collision margin、pending recenter 和路径 guard |
| 搜索池、cache key、cache 失效协议 | 四主动轮编码器、IMU 航向、PoseObserver |
| 纯规划上限和结构性开关 | motion profile、PID、速度、加速度、方向补偿和底盘参数 |
| `MOVE/PUSH/EXPLODE` 计划生成 | Phase 3 绝对 dock、关卡计数、通信和失败收口 |

任何规划输出都必须走唯一 step executor。禁止从规划器直接调用运动函数，禁止引入 PP smoothing、
第二执行器或旧相对视觉链。参数/系数只能由用户修改；AI 如发现需要调参，只能报告当前值、建议值、
行号和理由，除非用户当场明确授权“帮我改 + 给我值”。

## 9. 当前验证基线

ARMCLANG V6.24，target `nor_sdram_zf_dtcm_v6`，强制全量 Rebuild：

```text
Code=524024, RO=44892, RW=1100, ZI=2933684
0 Error(s), 0 Warning(s)
```

每张图测试前独立烧录同一 AXF，烧录日志包含 `Erase Done`、`Programming Done`、
`Application running`。`TOTAL elapsed_ms` 包含地图解析和全部预处理。

| 地图 | 历史冷启动上限 | fast_solve COM12 结果 | frames/moves |
|---|---:|---:|---:|
| map_1 | 490 ms | 478 ms | 74/73 |
| map_2 | 460 ms | 447 ms | 64/63 |
| map_9 | 1049 ms | 1042 ms、1016 ms | 两次均 102/101 |
| map_11 | 1069 ms | 1037 ms | 72/71 |
| map_24 | 458 ms | 443 ms | 45/44 |

六次运行均完整求解，无异常、active 箱残留或车箱重叠；当时的 `compact-v1` AI SHA-256 与
独立烧录的 `41072d2/a3e45a7` 基线一致。毫秒值按上限验收，不要求逐毫秒相等。2026-07-16
发现旧规范化会把 `(1,11)` 与 `(11,1)` 等坐标压成相同 token，最新 main 已改用保留分隔符的
`delimited-v2`。仓库没有原始五图回放可离线重算，因此必须在 COM8 重采五图并更新基线后，
才能重新启用精确路径哈希验收；禁止把旧哈希改标签冒充新格式。

## 10. 验证命令

文档或主机验收工具改动后先运行：

```powershell
python -m unittest tests.test_fast_solve_verification
git diff --check
git status --short --branch
```

板端捕获由用户执行。当前工具默认 `COM8@115200`；复现历史开发机结果时显式传
`--port COM12`。新的五图 `delimited-v2` 基线应在 COM8 重采，示例：

```powershell
python scripts/sdbg_capture.py --output <capture-dir> `
  --indices 1,2,9,9,11,24 --capture-ai

# 先用捕获到的原始 AI 回放生成并审核 delimited-v2 基线，再运行：
python scripts/verify_fast_solve.py `
  --summary <capture-dir>\捕获汇总.json `
  --baseline tests/fast_solve_ai_baseline.json
```

在基线刷新前，最后一条命令因仓库基线仍标记为 `compact-v1` 而明确失败，这是预期的 fail-closed
行为，不是验证器回归。当前主机门禁为 18 项单元测试，覆盖坐标消歧、最终 active 箱和车箱重叠。

捕获后还要人工/脚本确认 schema 中的 `map=<index>:map_N`。`sdbg_load` 接收数字索引，不能传
`map_8` 字符串；后者会被 `atoi` 解析为 0。

若修改求解器，完整门禁顺序是：保存基线 -> 单一通用改动 -> `git diff --check` -> ARMCLANG
0E0W -> 烧录成功三行 -> 失败图至少两次 -> 五图 fast-solve 回归 -> AI hash/不变量 -> 精确提交。

## 11. 下一位 AI 的 Do / Don't

Do：

- 始终在 `fast_solve` 工作，先读当前源码再读历史计划。
- 把性能和正确性分开：先保证完整解与状态不变量，再比较同 AXF 冷启动时间。
- 只用运行时物理状态构造 cache key、mobility、候选和评分。
- 每次模拟后恢复 player、box、TNT、active、grid、cache 和临时 static 开关。
- 新算法分支提交前逐项核对决策数值、helper 输入、global 残留和各模式流程对称。
- 只精确暂存本次文件；保留 `new_rount_plan/` 和其他用户改动。

Don't：

- 不切换、提交、合并或推送到 `main`。
- 不整文件覆盖 `semantic_solver_port`，不回灌来源工程的运动、通信、Phase 3 或线程配置。
- 不改 PID、motion profile、margin、速度、加速度、方向补偿或其他参数数值。
- 不用 `Solve ended` 代替完整状态验收，不跨构建直接宣称毫秒性能收益。
- 不添加无门控日志、永久 DWT 探针、地图特例、固定坐标或离线答案。
- 不删除 Pure Pursuit 移除成果，不恢复从动轮 KF 或旧相对视觉路径。

## 12. 当前建议的后续方向

历史五图均低于 3 秒，frames/moves 和当时的 `compact-v1` 哈希稳定。下一步优先完成 COM8 五图
`delimited-v2` 基线重采；在此之前不要宣称当前精确路径哈希门禁已恢复。若继续优化，只做可证明
等价、能由同 AXF A/B 验证的通用工作，例如 cache 命中审计、剩余线性扫描定位、热点内存访问和
有界剪枝。不要通过改 cost、gain、limit、motion 参数或地图路径来换取表面时间。任何新优化先以
map_9 为慢图，再用 map_1/2/11/24、刷新后的哈希和完整不变量门禁证明没有行为回归。
