# code_fiiiiinal 求解器迁移审计清单

## 使用规则

- 来源固定为 `D:\Desktop\RTT1064V8\code_fiiiiinal`。
- 来源 cpp: `7dacec68b93db00a7ce698068334f7d49814abdc`。
- 来源 h: `fb7dd338116eb641dfeb562be0df1804c234f4b9`。
- 状态仅允许：`pending`、`ported`、`current-replacement`、`excluded`。
- 每个能力簇提交前更新本表；最终不允许存在 `pending`。
- 行号以迁移当时文件为准，后续允许漂移；函数名和提交号是最终证据。

## 快照新增或强化的规划能力

### 能力簇 1：规划基础

| 状态 | 快照符号 | 目标处理 | 证据 |
|---|---|---|---|
| ported | `bfs_path(..., initial_dir)` | 在当前 out-param 邻居实现上迁移方向感知加权路径 | cpp:`bfs_path` |
| ported | `score_box_subtask_result` | 已迁移 | cpp:`score_box_subtask_result` |
| ported | `score_bomb_subtask_result` | 已迁移 | cpp:`score_bomb_subtask_result` |
| ported | `build_direct_bomb_push_plan` | 已迁移，仅生成 `Action` | cpp:`build_direct_bomb_push_plan` |
| ported | `solve_subtask` 方向排序 | 当前原有扩展排序保留，接入快照专用评分 | cpp:`solve_subtask` |
| ported | `solve_subtask_by_pos` 单调候选与方向代价 | 已融合，保留 parent/action-pool 和 best-g | cpp:`solve_subtask_by_pos` |
| ported | `PLAN_COST_OBJECT_TURN_SEARCH_BIAS` | 已迁移纯规划常量 | h:`PLAN_COST_OBJECT_TURN_SEARCH_BIAS` |
| current-replacement | `SUBTASK_DIR_*` | 当前已有相同常量与排序实现 | h:`SUBTASK_DIR_*` |
| ported | `BOMB_ROUTE_*` | 已迁移纯规划常量 | h:`BOMB_ROUTE_*` |
| ported | `BOX_ROUTE_*` | 已迁移纯规划常量并接入 A* step cost | h:`BOX_ROUTE_*` |

### 能力簇 2：语义观察与闭包

| 状态 | 快照符号 | 目标处理 | 证据 |
|---|---|---|---|
| ported | `find_best_observation_plan_for_target` | 已迁移最优观察位与对象路径代价 | cpp:`find_best_observation_plan_for_target` |
| ported | `semantic_has_unverified_objects` | 已迁移统一未识别状态查询 | cpp:`semantic_has_unverified_objects` |
| ported | `infer_closure_unique_semantic_slots` | 按快照保留安全禁用语义；有效闭包统一由当前 `apply_semantic_closure_inference` 承担 | cpp:`infer_closure_unique_semantic_slots`, `apply_semantic_closure_inference` |
| ported | `semantic_find_current_observation` | 已迁移当前点直接观察选择 | cpp:`semantic_find_current_observation` |
| ported | `semantic_box_verified_at` | 已迁移 | cpp:`semantic_box_verified_at` |
| ported | `semantic_target_verified_at` | 已迁移 | cpp:`semantic_target_verified_at` |
| ported | `semantic_find_enroute_box_observation` | 已迁移 | cpp:`semantic_find_enroute_box_observation` |
| ported | `semantic_find_enroute_observation` | 已迁移箱/目标途中观察选择 | cpp:`semantic_find_enroute_observation` |
| ported | `semantic_try_phase1_enroute_observation_prefix` | 已迁移，MOVE 前缀只走当前 `execute_plan_step_by_step` | cpp:`semantic_try_phase1_enroute_observation_prefix` |
| ported | `SEMANTIC_OBSERVE_GEOMETRIC_RANK_SCALE` | 已迁移纯规划常量 | h:`SEMANTIC_OBSERVE_GEOMETRIC_RANK_SCALE` |
| ported | `SEMANTIC_OBSERVE_BOMB_CAND_LIMIT` | 已按快照迁移有界观察炸墙候选上限 | h:`SEMANTIC_OBSERVE_BOMB_CAND_LIMIT`; cpp:`try_observation_bomb_unblock` |
| ported | `SEMANTIC_PREID_GRAPH_PERFECT_VERIFY_LIMIT` | 已迁移纯规划常量，供后续 PreID 调用点接入 | h:`SEMANTIC_PREID_GRAPH_PERFECT_VERIFY_LIMIT` |

### 能力簇 3：语义滚动交织

| 状态 | 快照符号 | 目标处理 | 证据 |
|---|---|---|---|
| ported | `truncate_to_first_push_segment` | 已迁移首个连续 PUSH 段截断 | cpp:`truncate_to_first_push_segment` |
| ported | `truncate_to_common_push_prefix` | 已迁移候选目标公共 PUSH 前缀求交 | cpp:`truncate_to_common_push_prefix` |
| ported | `semantic_try_uncertain_box_prefix` | 已迁移有界箱/目标候选与公共前缀执行 | cpp:`semantic_try_uncertain_box_prefix` |
| ported | `semantic_try_enroute_observation_prefix` | 已迁移安全 checkpoint 观察前缀 | cpp:`semantic_try_enroute_observation_prefix` |
| ported | `semantic_box_prefix_preserves_known_reachability` | 已迁移已知任务可达性保护探测 | cpp:`semantic_box_prefix_preserves_known_reachability` |
| ported | `semantic_try_interleaved_progress` | 已接入 Phase 1 识别后滚动交织 | cpp:`semantic_try_interleaved_progress` |
| ported | `semantic_preid_run_loop` 扩展契约 | 返回 `action_taken`，受候选成本门限约束且每次最多提交一个炸墙动作 | cpp:`semantic_preid_run_loop` |
| ported | `phase1_recent_box_idx` | 实例状态在构造和 Phase 1 入口清理，识别成功后更新 | h:`phase1_recent_box_idx`; cpp:`solve_impl` |
| ported | `SEMANTIC_PREFIX_*` | 已迁移箱/目标/动作有界规划常量 | h:`SEMANTIC_PREFIX_*` |
| ported | `SEMANTIC_ROLL_PREID_*` | 已迁移观察成本与交织成本上限 | h:`SEMANTIC_ROLL_PREID_*` |

### 能力簇 4：Phase 2 序列前瞻

| 状态 | 快照符号 | 目标处理 | 证据 |
|---|---|---|---|
| ported | `estimate_phase2_sequence_cost` | 已迁移两层有界递归与 256 项完整状态 memo | cpp:`estimate_phase2_sequence_cost` |
| ported | `estimate_phase2_after_task_cost` | 已迁移子任务后状态模拟与序列估价 | cpp:`estimate_phase2_after_task_cost` |
| ported | `semantic_estimate_pending_total_cost` | 已迁移剩余任务总代价与不可解收口 | cpp:`semantic_estimate_pending_total_cost` |
| ported | `select_phase2_box_task` 序列可行性 | decision graph 排序后执行 beam、recent-box 与 sequence feasible 比较 | cpp:`select_phase2_box_task` |
| ported | `PHASE2_SEQUENCE_LOOKAHEAD_DEPTH` | 已迁移纯规划深度上限 `2` | h:`PHASE2_SEQUENCE_LOOKAHEAD_DEPTH` |

### 能力簇 5：Semantic TNT

| 状态 | 快照符号 | 目标处理 | 证据 |
|---|---|---|---|
| ported | `semantic_should_defer_bomb_for_observation` | 已迁移邻近/低成本观察优先门禁 | cpp:`semantic_should_defer_bomb_for_observation` |
| ported | `semantic_try_residual_bomb_gain` | 已迁移路径墙与近炸弹墙残余收益，候选池和实际评估均有界 | cpp:`semantic_try_residual_bomb_gain` |
| ported | `semantic_try_phase1_residual_bomb_gain` | 已迁移 64 项完整状态 skip memo 与 Phase 1 接入 | cpp:`semantic_try_phase1_residual_bomb_gain` |
| ported | `execute_bomb_task` 观察中断接口 | 规划阶段可在安全 checkpoint 截断，物理爆炸仍走当前 step 执行体 | cpp:`execute_bomb_task` |
| ported | `SEMANTIC_RESIDUAL_*` | 已迁移残余收益、近炸弹强门槛与评估上限 | h:`SEMANTIC_RESIDUAL_*` |
| ported | `SEMANTIC_PREID_NEAR_BOMB_*` | 已迁移半径 7、最多 8 个近炸弹墙 fallback 候选 | h:`SEMANTIC_PREID_NEAR_BOMB_*`; cpp:`semantic_preid_pick_bomb_candidate` |

### 能力簇 6：Classic 决策

| 状态 | 快照符号 | 目标处理 | 证据 |
|---|---|---|---|
| ported | `classic_decision_pair_allowed` | 已在昂贵 A* 前接入 decision graph 配对过滤 | cpp:`classic_decision_pair_allowed`, `classic_compute_real_cost` |
| ported | `classic_decision_pair_allowed_with_delta` | 已迁移炸墙 delta 后配对可行性 | cpp:`classic_decision_pair_allowed_with_delta` |
| ported | `classic_assignment_has_finite_solution_with_delta` | 已迁移 delta 过滤后的 Hungarian 可行性 | cpp:`classic_assignment_has_finite_solution_with_delta` |
| ported | `classic_try_bomb_gain_unblock` delta/收益强化 | 已接入 plain 最小基线、deadlock 评估上限、delta assignment 与 TNT 路线评分 | cpp:`classic_try_bomb_gain_unblock` |
| ported | `classic_solve_greedy` initial/post-push gain | 已融合 initial/post-push route gain、pending 与 cooldown，保留当前诊断 | cpp:`classic_solve_greedy` |
| ported | `CLASSIC_POST_PUSH_BOMB_*` | 已迁移 pair/candidate/gain 有界常量 | h:`CLASSIC_POST_PUSH_BOMB_*` |
| ported | `CLASSIC_INITIAL_ROUTE_BOMB_GAIN_*` | 已迁移初始路线强收益门槛 | h:`CLASSIC_INITIAL_ROUTE_BOMB_GAIN_*` |
| ported | `CLASSIC_BOMB_DEADLOCK_GAIN_EVAL_LIMIT` | 已迁移 deadlock gain 评估上限 `8` | h:`CLASSIC_BOMB_DEADLOCK_GAIN_EVAL_LIMIT` |
| ported | `CLASSIC_BOMB_UNBLOCK_EVAL_LIMIT` | 已迁移 unblock 评估上限 `4` | h:`CLASSIC_BOMB_UNBLOCK_EVAL_LIMIT` |

### 能力簇 7：总流程接入

| 状态 | 快照符号 | 目标处理 | 证据 |
|---|---|---|---|
| ported | Phase 0 途中观察调用图 | profiling 开/关两支均接入途中箱观察；当前点观察继续由统一观察规划入口承担 | cpp:`semantic_find_enroute_box_observation`, `plan_next_semantic_observation` |
| ported | Phase 1 观察/推箱/炸墙交织调用图 | 两支均接入闭包、当前点观察、观察降本炸墙、途中观察、安全公共前缀、单动作 PreID 和 residual TNT | cpp:`solve_impl`, `semantic_try_interleaved_progress` |
| ported | Semantic Phase 2 新调用图 | 两支均先评估 residual TNT，再通过 sequence selector 选择任务，动作统一进入 step executor | cpp:`semantic_try_residual_bomb_gain`, `select_phase2_box_task` |
| current-replacement | Classic Phase 2 新调用图 | 保留当前 bool dispatcher、诊断和错误出口；pair/delta/initial/post-push gain 在内部统一接入 | cpp:`classic_solve_phase2`, `classic_solve_greedy` |
| ported | 所有快照新增定义/声明/调用点 | 反向扫描后仅剩 4 个明确替代/排除的方法和 5 个明确替代/排除的宏，无未解释项 | 本文“反向完整性审计” |

## 反向完整性审计

### 来源 cpp 方法差集

| 状态 | 来源方法 | 处理与证据 |
|---|---|---|
| current-replacement | `execute_observe_back_up` | 当前 `execute_observe_margin_recenter` + pending 事务负责观察余量回正，不回灌快照执行体 |
| excluded | `execute_pure_pursuit_plan` | Pure Pursuit 物理删除，比赛动作唯一进入 `execute_plan_step_by_step` |
| excluded | `generate_smoothed_path` | 仅服务 Pure Pursuit，随 PP 链排除 |
| current-replacement | `set_path_capture` | 当前 `set_replay_capture`/`capture_replay_frame` 为权威验证链 |
| excluded | `PathOffset` | 来源头文件唯一专有类型差集，仅服务 PP 平滑路径；随 PP 链排除 |

来源头文件的方法声明差集与上述 4 个方法一致；除 `PathOffset` 外无额外来源专有类型。

### 来源头文件宏差集

| 状态 | 来源宏 | 处理与证据 |
|---|---|---|
| excluded | `ENABLE_RETURN_OBSTACLE_AVOID` | 当前 Phase 3 绝对 dock 返航为权威 |
| current-replacement | `ENABLE_SEMANTIC_OBSERVE_SKIP` | 当前闭包在统一观察规划入口和真实观察成功后立即收敛，不生成 synthetic skip plan |
| current-replacement | `OBSERVE_RECALIBRATE_ON_RESIDUAL_ENABLED` | 当前 collision-margin recenter/pending 事务为权威 |
| excluded | `SDBG_DIR_SCORE_VERBOSE` | 快照临时方向评分调试开关不进入正式固件 |
| excluded | `SDBG_MINIMAL_OUTPUT` | 当前 `solver_debug` 与既有 SDBG 输出为权威 |

### 调用点与保护边界结论

- profiling 开/关两支的 Phase 0/1/2 关键调用计数一致；Classic 共用同一 bool dispatcher。
- `decision_delta_bridges`、`semantic_find_enroute_box_observation`、`semantic_try_phase1_enroute_observation_prefix` 均已有实际调用，不再存在“有定义无接入”的规划 helper。
- `semantic_preid_run_loop` 每次最多提交一个不可逆炸墙动作；动作返回后上层 `continue`/`return` 回到规划入口，不消费旧 suffix。
- 相对 `6e399ae`，`classic_exec_diag_*`、collision/pending helper、`execute_plan_step_by_step`、`handle_pose_sync_after_motion` 无函数级差异；Phase 3 dock 与 `g_auto_run_count` 成功门禁逐段一致。

## 当前已有等价或更优基础

| 状态 | 当前能力 | 处理 | 当前证据 |
|---|---|---|---|
| current-replacement | `decision_*` graph/delta/cache | 保留当前实现，只融合快照增量调用 | cpp:7126-7971 |
| current-replacement | 原 `semantic_preid_*` 主体 | 保留 SDRAM/cache/失败语义 | cpp:6875-8968 |
| current-replacement | A* parent/action-pool | 保留当前无 path 深拷贝实现 | cpp:4092-5236 |
| current-replacement | BFS early exit / fixed buffers | 保留当前性能路径 | h:`SOLVER_BFS_EARLY_EXIT` |
| current-replacement | replay capture | 继续使用当前 `set_replay_capture` | cpp:2350 |
| current-replacement | `simulate_blast_inplace` | 继续作为当前统一爆炸提交 helper | cpp:2617 |
| current-replacement | profiling scopes | 保留当前 `PROF_*` 包装 | h:388-425 |

## 当前替代接口

| 状态 | 快照接口 | 当前替代 | 当前证据 |
|---|---|---|---|
| current-replacement | `SimpleVector<point> get_neighbors(point)` | `void get_neighbors(point, point*, int&)` | h:923; cpp:5237 |
| current-replacement | 快照 `execute_plan_step_by_step` | 当前含 ABS/pending/诊断的执行体 | cpp:9635 |
| current-replacement | 快照内联 `solve()` 主体 | 当前 `solve()` + `solve_impl()` 异常收口 | cpp:11357,11380 |
| current-replacement | `void classic_solve_phase2()` | 当前 `bool classic_solve_phase2()` 门禁 | h:1137; cpp:15331 |
| current-replacement | 快照爆炸执行 | 当前 `collect_blast_tiles` + `simulate_blast_inplace` | cpp:2568,2617 |

## 明确排除

| 状态 | 快照内容 | 排除理由 |
|---|---|---|
| excluded | 整文件覆盖 `semantic_solver_port.cpp/.h` | 会丢失当前安全链 |
| excluded | `set_path_capture` | 当前 replay 已覆盖验证需求 |
| excluded | 快照 `maps.h` | 测试地图不覆盖当前注册表 |
| excluded | 快照 `solver_debug` 旧流程 | 当前 `sdbg` 为权威 |
| excluded | 快照 motion/vision/WiFi/UART 文件 | 不属于规划迁移范围 |
| excluded | `ENABLE_RETURN_OBSTACLE_AVOID` 和快照 Phase 3 | 当前绝对 dock 返航为权威 |
| excluded | `OBSERVE_RECALIBRATE_ON_RESIDUAL_ENABLED` | 当前 pending recenter 事务替代 |
| excluded | 快照 collision margin 数值 | 当前用户参数为权威 |
| excluded | 快照 `BOMB_BLAST_RADIUS=1` | 当前领域规则 `0` 为权威，规划必须跟随当前 helper |
| excluded | 快照返回容器版 `get_neighbors` | 当前 out-param 实现更优 |
| excluded | 快照及旧当前仓 Pure Pursuit 执行链 | 用户于 2026-07-11 明确永久停用；`PP_ENABLED`、PP 跟踪器、shell 命令和求解器分派已物理删除 |

## 保护边界

后续不得被快照函数体覆盖：

| 保护面 | 当前符号 | 初始证据 |
|---|---|---|
| Classic 诊断 | `classic_exec_diag_*` | cpp:258-358 |
| 碰撞安全 | `collision_margin_cell_blocked`、`collision_margin_offset_is_safe`、`collision_margin_entry_is_safe` | cpp:670-791 |
| pending 事务 | `execute/clear/defer/flush/consume/prepare/commit_pending_collision_margin_recenter*` | cpp:1313-1536 |
| 动作执行 | 唯一 `execute_plan_step_by_step` 入口 | cpp:`execute_plan_step_by_step` |
| 位姿同步 | `handle_pose_sync_after_motion` | cpp:10419 |
| 异常收口 | `solve`、`solve_impl` | cpp:11357,11380 |
| Phase 3 | dock 绝对目标和 return result 门禁 | cpp:13252-13335 |
| 关卡切换 | `g_auto_run_count` 仅在返航成功后递增 | cpp:13335 |

## 领域参数基线

最终每阶段重新读取，不从注释推断：

| 宏 | 当前基线 |
|---|---|
| `BOMB_BLAST_RADIUS` | `0` |
| `OBSERVE_COLLISION_MARGIN_GRID` | `(0.0f)` |
| `PUSH_NORMAL_COLLISION_MARGIN_GRID` | `(0.0f)` |
| `REPOSITION_LEAVE_COLLISION_MARGIN_GRID` | `(0.0f)` |
| `PUSH_DELIVER_COLLISION_MARGIN_GRID` | `(-0.0f)` |

## 阶段构建记录

| 阶段 | Commit | 执行器 | Code | RO | RW | ZI | 结果 |
|---|---|---|---:|---:|---:|---:|---|
| Baseline | `6e399ae` | step | 348868 | 31176 | 1052 | 2621412 | 0E/0W |
| 1 规划基础 | 本提交 | step | 362956 | 31176 | 1060 | 2621404 | 0E/0W |
| 2 语义观察 | 本提交 | step | 365492 | 31176 | 1060 | 2621404 | 0E/0W |
| PP 链删除 | 本提交 | step-only | 365436 | 31108 | 1060 | 2621404 | 0E/0W |
| 3 语义交织 | 本提交 | step | 373100 | 31140 | 1060 | 2621404 | 0E/0W |
| 4 Phase 2 | 本提交 | step | 378020 | 31140 | 1060 | 2621404 | 0E/0W |
| 5 Semantic TNT | 本提交 | step | 389420 | 31176 | 1060 | 2621404 | 0E/0W |
| 6 Classic | 本提交 | step | 396060 | 31228 | 1060 | 2621404 | 0E/0W |
| 7 总流程 | `2804f10` | step | 399492 | 31228 | 1060 | 2621404 | 0E/0W |
| Final | 本提交 | step | 399492 | 31228 | 1060 | 2621404 | 0E/0W；PP=0；板测矩阵已记录 |
