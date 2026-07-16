# Rount Plan AI Working Guide

本文件是项目的长期 AI 维护入口。开始工作前先读完本文件；完成经过验证的修复后，按“维护规则”更新本文件。

## Repository Scope

- 实际 Git 仓库根目录：`C:\Users\lenovo\Desktop\vision_rt1064`
- 固件工程位于仓库下的 `Project` 目录。
- 主要求解器：`Project/CODE/semantic_solver_port.cpp`、`Project/CODE/semantic_solver_port.h`
- 串口调试入口：`Project/CODE/solver_debug.cpp`、`Project/CODE/solver_debug.h`
- 调试地图注册表：`Project/CODE/maps.h`
- Keil 工程：`Project/MDK/RT106X.uvprojx`
- `fast_solve` 原开发机实际调试串口为 `COM12`，`115200 8N1`；仓库
  `scripts/sdbg_capture.py` 默认使用 COM8，其他机器通过 `--port` 显式覆盖。
- 当前已验证代码检查点：`a3e45a7`，2026-07-16

## System Model

语义模式求解流程按以下阶段运行：

1. Phase 0：解析地图和初始化状态。
2. PreID：处理识别前的可达性、炸弹和拓扑准备。
3. Phase 1：观察箱子与目标，逐步建立语义映射；期间可能执行交错推进。
4. Phase 2：根据映射完成剩余箱子任务。
5. Phase 3：处理收尾动作；部分地图会跳过。

路线正确性是全局约束，不是单个箱子的局部最短路。已交付箱子会从物理世界消失；回放保留的 `done` 坐标只是历史快照，不得继续作为车辆或箱子的障碍。

## Non-Negotiable Solver Rules

- 禁止按地图编号、固定坐标、箱子 ID 或目标 ID 添加特例。
- 比赛地图在计时开始前未知；地图接收、解析、建表和其他预处理全部计入求解时间。禁止离线预解，也不得依赖上一张地图留下的进程内缓存缩短验收时间。
- 只根据当前地图拓扑、对象状态、可达性和通用代价做决策。
- 完成箱子前，必须保留此前可解的剩余箱子路线。
- 常规求路无解时，必须排除 inactive 箱子后重试；已交付箱子不得阻断后续任务。
- 压缩 MOVE/PUSH 必须按实际网格距离计分，不能按动作段数计分。
- 若完整交付会破坏剩余路线，可比较并执行不落目标的安全首推段。
- 模拟候选动作后，必须恢复 `player`、箱子位置、箱子 active 状态和相关缓存。
- 修改全局顺序策略时，不得只验证“能解完”；必须比较完整动作路径。
- 不得为了修一张图破坏已声明的炸弹行为约束；完整路径可以优化，但必须继续满足求解与回放不变量。

## Protected Regression Maps

用户于 2026-07-12 授权取消 `map_1/2/7/11/24/36` 的完整路径哈希约束，改为保护关键炸弹行为：

- `map_1`：首个拓扑炸弹从 `(8,2)` 推至 `(8,5)`，随后立即完成爆破。
- `map_2`：首个拓扑炸弹从 `(7,2)` 推至 `(5,2)`，随后立即完成爆破。
- `map_11`：必要炸弹从 `(6,9)` 推至 `(6,10)`，随后立即完成爆破。
- `map_24`：`(10,7)` 炸弹推至 `(10,8)` 后下一帧爆炸，并移除 `(9,8)`、`(10,8)` 墙格。

`map_7`、`map_36` 不再承担路径保护职责。所有回归地图仍必须满足完整求解、无 abort/stuck/fatal、车辆不与 active 箱体重叠、最终无 active 箱体。坐标只能出现在测试断言中，生产决策禁止读取地图编号或固定坐标。若仓库恢复 `tests/verify_protected_routes.py` 则使用该入口；当前使用 `scripts/sdbg_capture.py --capture-ai` 和等价不变量扫描。

## Known Problems and Lessons

### 2026-07-16: fast_solve migration verification and SDBG regression gate

结论：`new_rount_plan/semantic_solver_port.{cpp,h}` 与已验证的 `a3e45a7` 规划器逐字节一致；当前 `Project` 已包含该规划算法，并继续保留后续拆分的箱子/目的地观察碰撞参数、运动执行器和全部底盘参数。`fast_solve` 分支不覆盖 `semantic_solver_port`，只把结构性开关 `SDBG_ENABLED` 恢复为 1，并补充可重复执行的 COM12 捕获与验收工具。

计时口径：每张地图测试前重新下载同一 AXF，下载日志必须包含 `Erase Done`、`Programming Done`、`Application running`；`TOTAL elapsed_ms` 包含地图解析和全部预处理。历史结果 `map_1=490`、`map_2=460`、`map_9=1049`、`map_11=1069`、`map_24=458 ms` 作为冷启动上限，不作为逐毫秒等值断言。板上调度和存储器状态会产生小幅抖动；重复稳定性使用帧数、步数和规范化 AI 路径哈希判断。

本次 COM12 独立冷启动结果：`map_1=478 ms`（74/73 frames/moves）、`map_2=447 ms`（64/63）、`map_9=1042/1016 ms`（两次均为 102/101）、`map_11=1037 ms`（72/71）、`map_24=443 ms`（45/44）。六次运行均完整求解、AI schema 完整、无 abort/stuck/fatal/assertion、无 active 箱残留、无车辆与 active 箱重叠；五张图的规范化 AI SHA-256 均与独立烧录的 `41072d2/a3e45a7` 基线一致。基线见 `tests/fast_solve_ai_baseline.json`，总验收入口为 `scripts/verify_fast_solve.py`。

工具规则：`scripts/sdbg_capture.py` 仓库默认使用 COM8；原开发机复现历史结果时显式传 `--port COM12`。工具从 schema、动作、车辆位置及箱/弹/目标状态生成规范化路径哈希，箱/弹/目标 token 使用保留字段边界的 `delimited-v2` 语法。异步 `[ALARM_DISPLAY]` 等串口日志不得进入路径身份；若无法解析全部 frame，捕获必须失败。原五图哈希属于外部 COM12 验证机的 `compact-v1` 历史格式，仓库没有对应原始回放；在 COM8 重采并更新前，验证器必须明确拒绝旧基线。ARMCLANG V6.24 `nor_sdram_zf_dtcm_v6` 强制全量 Rebuild 为 `Code=524024, RO=44892, RW=1100, ZI=2933684`、`0 Error(s), 0 Warning(s)`。

源码审计：`a3e45a7` 优化差异没有新增 `map_N`、`sdbg_maps[]`、默认地图分支或固定坐标条件；子任务缓存按运行时障碍编码、起点、目标、车辆位置和任务类型命中，mobility 也只按当前物理障碍预计算。不存在地图特例、固定坐标决策或离线预解。

### 2026-07-16: Semantic path planning exceeded the three-second budget

症状：`map_9` 冷启动求解耗时为 8171 ms，动作回放为 94 frames / 93 moves。功能路径正确，但求解耗时远超 3 秒目标。

根因：车辆 BFS 的开放集按历史条目线性扫描，障碍判断也线性遍历；箱体 A* 的访问数据分散在四张大表中，玩家父节点使用完整 `point`，箱体 mobility 在扩展中重复计算。子任务缓存键包含对象身份而不是物理障碍布局，降低了等价任务命中率。最热的 `solve_subtask_by_pos`、`bfs_path` 及其局部堆操作原本还从 SDRAM 执行并经过跨区 veneer。

通用修复：车辆 BFS 使用“每个状态唯一”的 indexed min-heap 和阻塞位图；玩家父节点压成 4 位行 + 4 位列编码，mobility 按固定物理障碍预计算；四张访问表合并成连续 8 字节条目，并跳过严格劣于当前 best-g 的 stale/dominated 节点。子任务缓存按排序后的物理障碍规范化，命中后再按当前对象重标 PUSH/EXPLODE；路径转向化简使用等价的局部三步窗口，避免重复复制和全路径计分。最热搜索主体及紧循环放入 ITCM，`point` 热操作强制内联，并对求解器源文件启用 ARMCLANG 时间优化；成本、邻居顺序和回放语义保持不变。临时 DWT/阶段探针必须在最终固件删除；本次最终 ITCM 为 `0x6934 / 0x10000`，OCRAM 为 `0x70400 / 0x80000`。

验证：ARMCLANG V6.24 构建为 `0 Error(s), 0 Warning(s)`。每张地图测试前都重新下载固件，下载日志包含 `Erase Done`、`Programming Done`、`Application running`；计时包含地图解析和全部求解器预处理。COM12 冷启动结果：`map_1=490 ms`（74/73 frames/moves）、`map_2=460 ms`（64/63）、`map_9=1049 ms`（102/101，独立下载两次结果一致）、`map_11=1069 ms`（72/71）、`map_24=458 ms`（45/44）。所有地图均完整求解、无 abort/stuck/fatal/assertion、无车辆与 active 箱重叠、最终无 active 箱；AI 回放 SHA-256 与优化前基线逐字节一致。当前仓库未包含文中引用的 `tests/verify_protected_routes.py`，恢复该脚本前必须使用 `scripts/sdbg_capture.py --capture-ai` 保存回放哈希并显式扫描上述不变量。

### 2026-07-12: Phase 0 and interleaving skipped useful digit observations

症状：语义地图的首条模式识别路线经过一个更早可观察的数字目标，但车辆仍走到箱子旁先识别箱子；随后又折返识别该数字，产生重复路程。修改前 `map_44` 为 51 frames / 50 moves，首次识别集合为箱子 B 和目标 0，目标 1 到下一次观察才识别。

根因一：Phase 0 为了区分 Classic 与 Semantic，先规划可达箱子，并调用 `semantic_find_enroute_box_observation`；该包装函数固定令 `include_targets=false`，把沿途数字目标从候选域彻底删除。这不是 Phase 1 距离权重造成的。硬件协议本来有独立的 UART4 数字识别通道，但 Phase 0 固定发送 UART5 物体请求；此外 UART4 收到负样本 `N` 时没有调用 `semantic_notify_identification`，会让等待方错误耗尽超时。

根因二：一次箱子识别成功后，`semantic_try_interleaved_progress` 虽然能规划出路径成本为 0 的同站位数字目标，却只在刚识别的是目标时阻止炸弹交错。刚识别箱子时会先移动或推动炸弹，之后再折返补识别同站位目标。修复时不能把所有 `SEMANTIC_PREFIX_MAX_ACTIONS` 范围内的“近处识别”都当成同站位识别，否则会延迟本应执行的拓扑动作并改变受保护路线。

通用修复：Phase 0 仍以可达箱子路线作为模式检测兜底，但沿途拦截同时比较未识别箱子和数字目标；选中目标后按对象类型发送物体或数字识别请求，并用对应 ID 范围确认 Semantic。两个识别通道收到 `N` 都必须唤醒等待方，使 Classic 判定行为对称。交错推进必须单独计算 `current_observation_pending`：仅当下一观察可达、`path_cost==0` 且 `observe_pos==player` 时，箱子和目标都先排空当前站位；普通近处候选保留原有交错策略。该规则只依赖对象类型、可达路径和路径成本，不读取地图编号、坐标或对象 ID。不要通过调整 Phase 1 全局箱子/目标权重来掩盖候选域或同站位排空缺失。

验证：`map_44` 连续两次均为 52 frames / 51 moves，首次识别集合严格为目标 1；箱子 B 与目标 0 在同一车辆位置完成识别，且目标 0 早于箱子 C，不再发生识别 C 后折返补识别。`map_1/2/7/11/24/36` 的完整 `sdbg_ai all` SHA-256 与受保护基线逐字节一致。Keil 构建 `0 Error(s), 0 Warning(s)`，下载日志包含 `Erase Done`、`Programming Done`、`Application running`。

### 2026-07-12: map_37 infeasible residual gain chose a long bomb detour

症状：`map_37` 在 Phase 1 把 `(2,10)` 炸弹沿 `(2,10)->(2,4)->(5,4)->(5,8)` 推行一大圈，而没有先使用 `(4,9)` 的近处炸弹。旧路径为 60 frames / 59 moves。

根因：`semantic_try_residual_bomb_gain` 在当前箱子任务不可解时把 `base_total` 设为 `CLASSIC_INF_COST`，随后仍用 `base_total - after_total` 计算节省。任何能单次把任务变为可解的爆炸都会得到接近一百万的虚假收益，真实炸弹路线成本失去排序作用；同时该单步 gain 搜索会抢在已有的多炸弹 PreID/Phase 2 拓扑解锁器之前执行。

通用修复：residual bomb gain 只负责“当前已可解时是否值得额外炸墙省路”。基线不可解时立即返回 false，让后续 PreID/Phase 2 多炸弹规划负责拓扑解锁。禁止用 INF 差值给候选计分，也禁止在 residual gain 内重复实现多炸弹搜索。

验证：`map_37` 连续两次稳定为 46 frames / 45 moves，AI 输出 SHA-256 均为 `C6122CCA78650DCF23BCE38C08BF49E3CC51BD23348B7A3047CEC891C34B7024`；首枚炸弹为 `(4,9)->(6,9)`，`(2,10)` 未推动。`map_1/2/7/11/24/36` 的完整 `sdbg_ai all` SHA-256 与受保护基线逐字节一致。Keil 构建 `0 Error(s), 0 Warning(s)`，下载日志包含 `Erase Done`、`Programming Done`、`Application running`。

### 2026-07-12: target interception, car-box overlap, and map_20 buffer deadlock

症状：`map_19` 把 `(4,6)` 的箱子规划到 `(9,6)`，但推送线段穿过 `(7,6)` 目标；`map_26` step 12 和 `map_30` step 16 的车辆位置与 active 箱体重叠；`map_20` 交付两个箱子后假成功并残留两个 active 箱；`map_35` 的前两次 MOVE 没有合并。

根因一：Classic 的 `classic_apply_enroute_target_truncate` 只在经过预定 Hungarian 目标时截断，错误允许箱子穿过其他未占用目标。实际规则是箱子首次到达任意未占用目标就和该目标一起消失，之后必须重新分配。规划器继续保留中途目标上的箱子，而车辆路径按“箱子已消失”计算，直接造成车箱重叠。

根因二：顺序安全检查在“交付后剩余任务仍无完整直达分配”时可能直接接受，导致无炸弹的 `map_20` 走死；已有 buffer 只移动挡住死锁箱的其他箱子，不能移动死锁箱自身，也不能连续执行一个被拒绝交付候选的安全首推段。

通用修复：Classic 推送在首次接触未占用目标时截断并重新规划；交付候选只有在剩余任务存在有限分配或仍有炸弹可交给后续通用解锁流程时才直接执行。否则优先执行该候选的第一段非交付推送；all-INF 箱体还可执行合法的单步自缓冲，并禁止立即推回上一位置。Classic 的所有子任务保持原路径优先，仅在常规 A* 失败时临时移除 inactive 历史坐标并重试，避免改变已有成功路线。

车辆不变量：每个回放帧中车辆坐标不得等于任何 active 箱体坐标。`tests/verify_sdbg_invariants.ps1` 同时检查目标穿越、车箱重叠、最终 active 箱残留和地图 schema；Semantic 只把箱体经过对应数字目标视为强制交付，Classic 对任意未占用目标生效。

`map_35` 说明：step 1 是 Phase 0 模式识别移动 `D3`，step 2 才是 Phase 2 接近段 `R4`，两段有 90 度转向且跨模式确认边界。不得为减少回放帧而跨识别边界融合；现有同向 MOVE+PUSH 融合规则保持不变。

验证：`map_19/20/26/30/35` 连续两次稳定为 `21/20`、`69/68`、`30/29`、`31/30`、`8/7` frames/moves，全部通过不变量检查。`map_1/2/7/11/24/36` 分别保持 `73/72`、`63/62`、`48/47`、`74/73`、`46/45`、`68/67`，完整 `sdbg_ai all` 与保护基线逐字一致。Keil 构建 `0 Error(s), 0 Warning(s)`，下载日志包含 `Erase Done`、`Programming Done`、`Application running`。

### 2026-07-11: map_8 Phase 2 stuck

症状：Phase 0、PreID 和 Phase 1 正常，Phase 2 报告 `1 pending`。A 和 B 已交付，C 留在 `(3,9)`，没有可行子任务。

根因：`solve_subtask_by_pos` 构造 `other_boxes` 障碍时没有检查 `active`。A 已交付并应消失，但其回放坐标仍被子任务求解器当成障碍，导致 C 被错误判为无路。子任务缓存已包含 active 状态，运行时 `is_occupied` 也正确忽略 inactive 箱子。

最终修复：保留既有可行路径的兼容行为；只有常规子任务求解失败时，临时移除 inactive 箱子坐标并重试。安全完成模拟使用同一重试语义；Phase 2 只剩唯一任务且常规求解失败时也使用该重试。模拟结束后恢复位置和缓存。该逻辑不读取地图编号、坐标或对象 ID。

验证：A 交付后，回放仍显示 `A@(6,7):done`，但 C 的最后一推让车辆从 `(6,7)` 出发，证明该格已不再占用。

### 2026-07-11: map_8 safe route was not shortest

症状：第一次修复保证可解，但完整路径为 45 frames / 44 moves，真实网格距离 73，首次推动顺序为 C、B、A。用户指出先推动 A、B，再处理 C 可以缩短车辆路径。

根因一：`score_plan_actions` 给每个压缩 MOVE/PUSH 固定计一次成本，导致 `U1` 与 `U4` 同价，顺序比较没有反映实际车辆距离。

根因二：inactive 障碍缺陷使 Phase 1 误判“完整交付 A 会破坏 C 路线”，从而触发非交付安全首推段。该首推段是合理的通用回退，但不应掩盖错误的消失语义。

修复：MOVE 按 `player -> action.pos` 的 Manhattan 距离计分，PUSH 按 `player -> action.player_to` 的距离计分。完整交付真正不安全时，仍可截取第一个连续推行段；只有该段不完成箱子且保持所有已知路线可解时才执行。

最终验证：`map_8` 连续两次得到完全一致的 43 frames / 42 moves 路径，真实网格距离从最初 73 降至 63。首次推动和实际交付顺序均为 A、B、C。`map_1`、`map_2`、`map_7`、`map_11`、`map_24`、`map_36` 的完整 `sdbg_ai all` 输出逐字节不变。

### 2026-07-12: box route cost rejected shorter car travel

症状：`map_8` 最后推动 C 时走 `(3,9)->(3,8)->(6,8)->(6,9)`，整图车辆距离 63；`map_35` 直接把箱子从 `(4,6)` 推到 `(4,4)`，车辆需要绕行 23 格。两图都存在先远离目标再回推的更短车辆路线。

根因：箱体 A* 把推箱步数、首次空驶、推向变化、远离目标、反向和分段惩罚混入主成本。`map_35` 的 17 格过冲路线因此被算得比 23 格直接路线更贵。直接把全部箱体搜索改成车辆距离又会改变多箱任务排序，破坏受保护地图路径。

通用修复：唯一活动箱体时同时计算旧混合成本路线和车辆距离路线。车辆路线以实际空驶格数加推行格数为主成本，以车辆转折为次级条件；只有候选包含暂时远离目标或反向推动，且真实车辆距离严格更短时才替换旧路线。多箱阶段和距离相同的候选保留旧路线，避免无收益的全局顺序与路径抖动。禁止把该规则改成地图、坐标或对象 ID 特例。

验证：`map_8` 连续两次稳定为 40 frames / 39 moves、车辆距离 55，C 路径为 `(3,9)->(3,7)->(6,7)->(6,9)`；`map_35` 连续两次稳定为 8 frames / 7 moves、车辆距离 17，箱体路径为 `(4,6)->(4,8)->(4,4)`。`map_1/2/7/11/24/36` 的完整 `sdbg_ai all` SHA-256 全部与保护基线一致。回归断言使用 `tests/verify_sdbg_distance.ps1`。

### Debug command parsing

### 2026-07-12: unified recognition, box, and bomb priority

Symptom: map_40 committed a distant bomb route and postponed the bomb at `(6,6)` even after the verified C mapping was physically blocked. map_12 allowed optional bomb work to preempt the independently useful D push.

Root cause: rolling PreID stopped at the first topology candidate, fixed execution to one wall cell instead of an equivalent blast footprint, and ranked global topology gain above a verified semantic dependency. Residual bomb gain also executed outside the Phase 2 box comparison, and duplicate semantic slots made a complete box solve unavailable even when one safe improving push existed.

General fix: dependency-aware PreID is enabled only by an interleaved, verified, unique blocked mapping with alternative bomb resources. Equivalent blast positions must cover the complete verified removal set and then compete by real route cost. Optional residual bombs identify only box paths intersected by the blast; unrelated boxes remain eligible. In duplicate-slot layouts, a unique mapping may make one reachable push only when it strictly reduces box-to-target distance, then the solver replans immediately. No map number, coordinate, object ID, or target ID is used by production rules.

Verification: map_12 is stable at 71 frames / 70 moves with D as the first pushed object. map_40 is stable at 70 / 69 with `(6,6)` as the first bomb source and the bomb action before full identification. map_44 remains 52 / 51 with target 1 first and B/0 drained at the same car position before C. Full `sdbg_ai all` hashes for map_1/2/7/11/24/36 remain byte-for-byte equal to the protected baselines. Keil builds with 0 errors and 0 warnings; flash logs include `Erase Done`, `Programming Done`, and `Application running`.

### 2026-07-12: replace full-route locks with bomb behavior contracts

症状：六张地图的完整轨迹哈希使可选炸弹调度只能在“存在重复语义槽位”时使用真实车辆距离和箱弹竞争；相同的优化炸弹在普通语义布局中仍走旧混合评分与单一首选箱门槛。该分叉不是地图编号特例，但会让相同拓扑任务因对象标签是否重复而采用不同决策规则。

根因：回归目标保护了实现路径而不是必要行为，任何合理的箱弹重排都会被判失败。`semantic_try_residual_bomb_gain` 因此把受爆炸影响箱子的识别、真实炸弹路线代价、未受影响箱子的竞争全部限制在重复槽位分支内。

通用修复：所有可选炸弹路线统一按真实车辆网格距离优先、混合路线评分次级选择；通过模拟爆炸前后每个箱子任务的实际路径成本下降建立 affected 集合。affected 箱子让位给对应炸弹，unaffected 箱子按首推真实距离与炸弹竞争。该实现不读取地图编号、固定坐标、箱子 ID 或目标 ID。用户授权将原六图逐字节哈希改为 `map_1/2/11` 必要炸弹链与 `map_24 (10,7)` 爆炸因果链的行为级回归。

验证：COM8 两轮均通过行为级回归；`map_1/2/11/24` 分别保持 `73/72`、`63/62`、`74/73`、`46/45` frames/moves，关键炸弹链一致。`map_12` 两轮均为 `71/70` 且首推 D；`map_37` 两轮均从 `46/45` 优化为 `40/39`，仍先使用 `(4,9)` 炸弹且不再推动 `(2,10)`；`map_40` 两轮均为 `70/69` 且 `(6,6)` 炸弹在完成全部识别前优先；`map_44` 为 `52/51`，目标 1 最先且 B/0 在同站位排空。Keil 构建 `0 Error(s), 0 Warning(s)`，下载日志包含 `Erase Done`、`Programming Done`、`Application running`。

### 2026-07-12: unify complete and local box candidates

症状：重复语义槽位的一步箱子推进在 Phase 2 中位于优化炸弹和正常箱子评分之外，会无条件抢跑；优化炸弹与非关联箱竞争时先按箱体直线距离并叠加最近识别/唯一映射偏置选箱，箱子胜出后还会执行完整路径。常规箱子只评估排序前三项。这些捷径使相同物理任务在不同识别布局下使用不同优先级规则。

根因：完整箱路和“严格靠近目标的一步”由两套执行代码生成，残余炸弹分支又有第三套局部 fallback。箱子是否被炸弹优化的比较还混入了炸弹执行后的车辆位置变化，无法严格区分墙体收益与车辆顺路收益。

通用修复：删除重复槽位专用执行块；将可达、严格靠近目标且不破坏修改前已可解路线的局部首推作为正式 `SubtaskResult` 候选，与完整箱路进入同一个选择器。重复槽位状态允许局部候选，普通布局保持完整路线评分。优化炸弹先识别受墙体变化影响的箱子，affected 箱子让位于炸弹；unaffected 箱子按真实首推距离与炸弹竞争，胜出时只执行首推段并立即重排。受影响判定固定使用爆炸前车辆位置，只比较墙体变化。常规完整箱路评估全部候选，优先保持后续可解，再按前瞻总分排序；局部候选参与时用真实首推距离决胜。生产规则不读取地图编号、固定坐标、箱子 ID 或目标 ID。

验证：最终 COM8 全量行为回归通过。`map_1/2/11/24` 为 `73/72`、`63/62`、`75/74`、`46/45` frames/moves，保护炸弹行为不变；其真实网格距离分别为 `144/130/111/79`，与检查点相同。`map_12` 两轮稳定 `68/67` 且首推 D，优先级符合要求；由于 affected 箱子严格让位于对应炸弹，真实距离从 `94` 增至 `104`，这是优先级语义带来的显式取舍。`map_37` 两轮稳定 `40/39`、真实距离 `77`，仍先推 `(4,9)` 且不推 `(2,10)`；`map_40` 两轮稳定 `65/64`，真实距离从 `127` 降至 `121`，首个炸弹仍为 `(6,6)` 且早于完整识别；`map_44` 保持 `52/51` 和目标 1、同站位 B/0 的识别顺序。Keil 最终构建 `0 Error(s), 0 Warning(s)`，下载日志包含 `Erase Done`、`Programming Done`、`Application running`。

### 2026-07-12: map_40 step 11 and the dependency proof boundary

分析：`map_40` 的 step 11 是 `R3`，车辆从 `(5,8)` 移到 `(5,11)`；step 12 再 `U1` 到 `(4,11)` 并识别目标 `2`。它是建立 `C -> 2` 映射的目标观察路径，不是无目的换位。只有 `C` 和目标 `2` 都验证后，求解器才能证明该映射当前不可解，并确认 `(6,6)` 炸弹的爆炸墙集会解锁对应任务，于是 step 13-16 立即转去推爆该炸弹。

决策边界：刚识别完 D 时，C 和目标 2 的身份及位置对应关系尚未建立，忽略语义身份的物理匹配仍然完整可行。此时提前使用 `(6,6)` 只能算事后看起来更短的猜测性炸弹，不能算“已判断出的优化炸弹”。生产策略不得因炸弹近或某张地图的事后最优路线消耗未证明有收益的资源；只有经已验证映射、模拟爆炸前后路径成本或通用 PreID 可达性增益证明的炸弹，才能抢占对应识别或箱子任务。该结论不使用地图号、坐标或对象 ID 作为决策条件。

### 2026-07-12: required bomb unlocks compete with solvable boxes

症状：`map_44` 的 Phase 2 顺序为 C、A、炸弹、B，真实车辆网格距离为 76。C 完成后 B 在当前墙体下无解，`semantic_try_residual_bomb_gain` 因整体基线为 INF 直接返回；任务列表虽包含可解锁 B 的普通炸弹，但 Phase 2 在存在任意可解箱子候选时无条件跳过普通炸弹。结果是 A 与炸弹从未按真实首推距离竞争，原 affected/unaffected 规则只覆盖“爆炸前所有任务均可解”的可选优化炸弹。

通用修复：INF 基线不再参与收益相减；只有单次爆炸能让全部剩余语义任务恢复可解时，该爆炸才作为必需解锁候选进入现有箱弹竞争。爆炸前无解、爆炸后可解的箱子属于 affected，继续让位于炸弹；其他可解箱子按真实首推距离竞争。一次爆炸仍不能恢复完整可解时继续交给原多炸弹拓扑规划器，避免重新引入 INF 假收益。生产规则不读取地图号、坐标、箱子 ID 或目标 ID。新增 `tests/verify_map44_task_order.py`，旧轨迹按预期以 C、A、炸弹、B 失败；COM8 绿测两轮均为 C、炸弹、B、A，44 frames / 43 moves，真实车辆距离从 76 降至 64，原目标 1 与 B/0 识别顺序保持不变。

验证：Keil 构建 `0 Error(s), 0 Warning(s)`，下载日志包含 `Erase Done`、`Programming Done`、`Application running`。COM8 重跑 `map_0..44`；21 张进入 Phase 2 的 Semantic 地图全部完成且无 active 箱残留，全部 45 张地图均无车辆与 active 箱重叠。`map_1/2/11/24` 保护炸弹链不变，`map_37` 保持 40/39 且先用 `(4,9)`，`map_40` 保持 65/64，`map_12` 首推 D。全图扫描同时确认两个不属于本修复的既有问题：Classic `map_32` 报 `GREEDY_STUCK` 后仍输出 solved schema，Semantic `map_41` 在 Phase 1 以识别不可达中止；不得把这两张图误报为完整求解通过。

- 当前地图表在索引 0 注册了 `map_0`，数字索引与 `map_N` 名称对齐。
- 使用 `sdbg_load 8` 加载 `map_8`。
- 不要使用 `sdbg_load map_8`。当前实现会用 `atoi` 将它解析为 0，实际加载 `map_0`。
- 每次运行都检查 schema 中的 `map=8:map_8`，不要只相信发送的命令。

### False success signals

- `sdbg_solve` 在 dry-run 中止后仍可能输出 `Solve ended`，且 `sdbg_ai` schema 可能显示 `solved=1`。
- `PUSH_BOX delivered=1` 也可能只是经过一个已识别但不属于该箱子的目标，若箱子仍为 `on` 则尚未完成；实际交付必须检查 `delta=box:...:on->done` 或最终 `boxes` 状态。
- 成功必须同时满足：没有 `abort`/`stuck`/`#FATAL#`，阶段正常结束，所有目标对象已交付。
- 使用 `sdbg_ai all` 检查动作、车辆位置、对象移动和最终 active/done 状态。

### Serial behavior

- 本机目标串口：`COM12`，`115200 8N1`。
- Windows 串口枚举偶尔返回空结果，但直接打开 `COM12` 仍可能成功。
- FinSH 输入过快可能丢字符。逐字符发送，间隔 10-15 ms。
- 求解结束后等待约 2-3 秒，再发送 `sdbg_ai all`；读取至少 4-5 秒。
- AI 输出可能因串口终端宽度换行。比较时保存原始文本，并从 schema 起计算哈希。

### Keil build and flash

- Keil：`D:\keil\UV4\UV4.exe`
- Target：`nor_sdram_zf_dtcm_v6`
- Build：`UV4.exe -b MDK\RT106X.uvprojx -t nor_sdram_zf_dtcm_v6 -o <log>`
- Flash：`UV4.exe -f MDK\RT106X.uvprojx -t nor_sdram_zf_dtcm_v6 -o <log>`
- UV4 启动器可能先退出，实际 GUI/构建进程仍在运行。必须等待日志出现最终 `0 Error(s), 0 Warning(s)`，并确认 AXF 时间戳更新。
- 下载成功日志必须包含 `Erase Done`、`Programming Done` 和 `Application running`。
- 本机曾在上述成功行之后输出 `RDDI-DAP Error`。不要单独据此判定失败；继续用 COM12 验证新固件确实运行。

### Git and workspace safety

- 工作树经常包含用户的 `CODE/maps.h`、`MDK/RT106X.uvoptx`、报告删除和生成文件改动。
- 不要回退、覆盖或顺手提交这些改动。
- 禁止使用 `git add .`。按文件精确暂存。
- 修改求解器前先运行 `git status --short` 和目标文件 diff。
- Keil 日志、串口日志和 `MDK/EventRecorderStub.scvd` 通常是验证产物，不应提交。
- `sdbg_ai` 是长期调试接口，不要在恢复旧求解器代码时误删。

## Required Verification Workflow

1. 保存修改前 `map_8` 或目标失败地图的完整串口复现。
2. 保存所有受保护地图的 `sdbg_ai all` 行为基线。
3. 提出可证伪假设，一次只改一个通用变量。
4. 运行 `git diff --check`，并搜索、删除临时 `[DEBUG-*]` 输出。
5. Keil 编译，要求 `0 Error(s), 0 Warning(s)`。
6. 下载固件，确认擦除、编程和启动成功。
7. 在 COM12 上重跑失败地图至少两次，确认结果和路径稳定。
8. 重跑所有受保护地图；若 `tests/verify_protected_routes.py` 不存在，则用 `scripts/sdbg_capture.py --capture-ai` 和等价不变量扫描检查炸弹行为及回放。
9. 对顺序优化运行 `tests/verify_sdbg_route.ps1`，同时断言完整解、首次推动顺序和真实网格距离。
10. 对非单调箱体路线运行 `tests/verify_sdbg_distance.ps1`，断言地图 schema、真实网格距离和箱体路径端点。
11. 只提交本次任务涉及的文件。

## Task completion notification

完成请求并通过相关验证后，向 `http://127.0.0.1:17891/notify` POST UTF-8 JSON，正文包含非空的 `message` 字段并在 1000 字符以内总结结果和验证。只有 HTTP 200 且响应同时包含 `ok: true`、`sent: true` 时才算通知成功。服务不可用时，先运行 `C:\Users\lenovo\Documents\Codex\2026-07-11\yo\outputs\start-qq-notify.ps1`，然后重试一次并报告剩余错误。

## Maintenance Rules

每次完成经过编译和实机验证的求解器修复后，更新本文件：

- 在“Known Problems and Lessons”添加日期、症状、根因、通用修复和验证结果。
- 若保护地图集合发生变化，更新列表和基线哈希，并说明用户授权。
- 更新“当前已验证检查点”为新提交 ID 和日期。
- 新踩坑必须写成可执行规则，避免只记录故事。
- 删除已失效信息；不要让旧结论与当前代码并存。
- 保持本文件短小。详细串口日志留在本地验证产物中，不要粘贴进本文件。
