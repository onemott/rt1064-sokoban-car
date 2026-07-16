# 运动 Profile 单段锁存与末端控制解耦设计

## 状态

Ready for staged implementation（待用户确认后执行）。本文固化 2026-07-15 对 `g_profile_grid` 实际调用链的调查结论，并作为后续两阶段实现的设计依据；本轮未开始修改运动源码。
本设计对当前问题的执行优先级高于历史
`docs/plans/2026-04-19-motion-profile-and-control-refactor.md`；旧文档保留为历史背景，不得按其中的时间型 planner
或 `g_is_long_push` 分流方案重新实现。

## 规划快照与时效边界

- 本文调查基线为 `829b6c9`；规划分支只保存文档，不代表后续实现时可以跳过 live recheck。
- 当前 NORMAL/DUCT 六个 profile cell 数值相同，但两个编译期 initializer 必须继续独立保留，不能因当前同值合并。
- 当前 `POS_KD=-0.05f`、`POS_KD_SHORT=-0.01f`、三档 deadband 均为 `0.707f`；第二阶段会让
  NORMAL/LONG 的末端 KD 从当前动态 SHORT 的 `-0.01f` 改为整段 `-0.05f`，这是必须独立板测的控制律变化。
- 上述数值只用于解释本次风险，不构成待写入值。实施开始、每阶段提交前和最终签收前都必须重新读取实际文件；
  Agent 不得修改这些参数。

## 问题定义

当前正式 MOVE / PUSH / EXPLODE、发车、KEY5 位置实验、视觉降级和纯里程计入口最终都复用
`move_to_position_internal()`。调用方在物理段开始前通过 `g_motion_profile_bucket` 表达动作语义：

- 小于等于 `sqrt(2)` 格的动作选择 `SHORT`；
- 更长的普通 MOVE 选择 `NORMAL`；
- 更长的 PUSH / MOVE->PUSH 合并段选择 `LONG`。

但当前 `move_to_position_internal()` 每 20ms 又按实时剩余距离计算 `effective_bucket`。剩余距离小于等于
`20*sqrt(2) cm` 时，它会把任何初始桶改成 `SHORT`，并立即用该桶重新读取
`g_profile_grid`。这与同函数中“速度 profile 按段初桶固定”的注释冲突。

当前 NORMAL 与 SHORT 的 profile 数值相同，所以 NORMAL MOVE 的速度问题被暂时掩盖；LONG 当前为
`0.2 / 0.5 / 0.5`，SHORT 为纵向 `2.5 / 1.6 / 2.2`、横向
`2.2 / 1.6 / 2.2`，因此长 PUSH 在末段会重新提高速度上限。底层 5ms ramp 只能限制变化率，不能修正“临近终点重新加速”的上层策略错误。

`effective_bucket` 还同时选择位置 KD、到位死区，并通过 `g_last_effective_bucket` 控制视觉段后 ABS
复位。于是一个局部距离判断同时承担速度策略、位置控制和视觉复位三种语义，无法独立验证或调试。

## 目标

1. 每个物理段只选择一次速度 profile 桶和方向列，整段不因剩余距离跨阈值而换 cell。
2. 保留距离型 `motion_profile_speed_limit()`，继续每 20ms根据实际 traveled/remain 连续计算加减速上限。
3. 第一阶段只修速度 profile，保留现有末端 KD、死区和 ABS 复位行为，隔离风险。
4. 第一阶段实板通过后，第二阶段让位置 PD/死区也跟随段初桶；随后把视觉段后 ABS 复位改成使用
   “稳定复检实际批准的同一 snapshot”的明确策略。
5. 删除由历史迁移遗留的无效全局和错误注释，不新增并行运动路径。
6. 不修改任何 profile、PID、deadband、MAX、CORRECTION、BIAS、距离或其他系数值。

## 非目标

- 不修改求解器动作生成、`optimizePathNodes()`、MOVE->PUSH 合并或统一执行器。
- 不修改 `g_profile_grid` 六个 cell 的数值，也不改变 NORMAL/DUCT 两套编译期参数组合。
- 不修改 `motion_profile_speed_limit()` 的数学公式、5ms ramp、HOLD、四向速度 PID 或麦轮运动学。
- 不新增运行时模式开关。回退使用独立 commit 和 tag，不永久保留两套速度策略。
- 不把第二阶段扩展成新 KD 插值器，不由 Agent 新增或选择任何可调系数。
- 不生成或运行车上脚本、主机运动仿真；实车行为由用户在板上验证。

## 术语与权威状态

### requested bucket

`g_motion_profile_bucket` 继续由 solver、发车或实验入口在调用前写入，表示调用方根据动作类型和离散路径长度做出的请求。它保留现有全局 ABI，但不再被描述为“当前每拍生效桶”。

### segment bucket

`move_to_position_internal()` 在合法位姿和目标通过校验后，读取一次 requested bucket，并结合本次
物理段的初始实际距离得到 `segment_bucket`：

```text
sanitize(requested)
    invalid -> NORMAL
    SHORT   -> SHORT
    NORMAL/LONG and initial_dist <= 20*sqrt(2) cm -> SHORT
    otherwise -> requested
```

这样，独立的小范围纠偏段仍从入口开始使用 SHORT；长段进入末 28.28cm 后不会中途换桶。

### segment direction

函数入口通过 `motion_profile_direction_from_speed_pid()` 锁存一次 FWD_BACK/LATERAL 列。调用方的
四向 `g_speed_pid_direction` 和速度 PID 表保持现状；本改动只保证 profile 列不在段内漂移。

### terminal state

第一阶段保留一个局部 terminal bucket：距离进入当前 28.28cm 阈值时为 SHORT，否则为
`segment_bucket`。它只允许选择现有 KD/死区并维持现有视觉复位效果，禁止再参与速度 cfg 选择。

第二阶段先让位置 KD、deadband 和严格独立 PD 主轴选择统一改读 `segment_bucket`，terminal bucket
只暂留给视觉 reset 兼容状态。阶段二板测通过后的独立清理提交再彻底删除 terminal bucket，并把视觉段后
ABS 复位改成明确的“稳定复检 REACHED 后，使用复检实际批准的同一 snapshot 重置”策略，禁止在
复检返回后再次读取可能已经更新、但没有参与稳定判定的 latest committed ABS。

`VIS_GUIDE_SHORT_DISTANCE_MAX_GRID` 是视觉目标缩放分类，和
`SHORT_BUCKET_EUCLID_MAX_GRID_SQ` 的速度桶分类不是同一语义；实现与清理均不得合并二者。

## 方案比较

### 方案 A：保留当前动态桶

优点是改动为零，历史小段会自动 SHORT。缺点是 LONG->SHORT 会造成末段提速，NORMAL/SHORT
当前同值仅仅掩盖风险；阈值没有滞回，KD 还可能在边界来回跳。拒绝。

### 方案 B：一次提交同时固定速度、PD、deadband 和 ABS 复位

最终结构最干净，但会同时改变长段速度、NORMAL/LONG 末端 KD 和视觉复位条件。若板上出现到位回归，无法判断来自哪一层。区赛前风险过高。拒绝一次性实施。

### 方案 C：两阶段收敛

第一阶段只把速度 cfg 固定到 `segment_bucket`，其余行为保持；板测通过后，第二阶段再把位置环和
视觉复位从 terminal bucket 解耦。每阶段独立 commit、独立构建、独立实板决策。采用。

## 第一阶段架构：速度 Profile 单段锁存

`move_to_position_internal()` 在初始化 `MotionProfileState` 后锁存：

```text
requested_bucket
    + initial physical distance
        -> segment_bucket

g_speed_pid_direction
        -> segment_direction

(segment_bucket, segment_direction)
        -> one stable g_profile_grid cell
```

循环仍每 20ms读取该 cell 的当前内容，并把实际 traveled/remain 传给原距离型 planner。锁存的是
cell 索引/指针，不复制 `v_max/a_acc/a_dec`，因此 PWA 开启时对已选 cell 的在线修改仍能在下一外环生效。

锁存边界必须是物理调用而不是高层 action：连续 MOVE->PUSH 合并段按 `effective_action=PUSH` 整段 LONG，
包括接箱前 approach；当前视觉正式链 `VIS_GUIDE_SEGMENTS_PER_ACTION=1` 的单段在入口锁存；visual fail-open
继承调用方请求，而 odom polyline 的每条 leg 分别进入内核并分别锁存方向。

阶段一保留 `terminal_bucket`，但消费边界严格限定为：

- `stop_dist_cm`；
- 非 STRICT 路径的 `kd_use`；
- STRICT 路径主轴的 `kd_x_eff`；
- `g_last_effective_bucket` 的现有视觉复位兼容行为。

速度路径只能读取 `segment_profile_cfg`。代码审查必须能够通过单一搜索证明
`motion_profile_speed_limit()` 不再接收 terminal/effective bucket 派生的 cfg。

## 第二阶段架构：位置控制与视觉复位解耦

第一阶段板测通过后，第二阶段执行：

1. 到位死区按 `segment_bucket` 选择；当前三档数值相同，因此当前默认配置零数值变化。
2. 非 STRICT 路径 `kd_use` 按 `segment_bucket` 选择。
3. STRICT 路径只把现有主轴 `kd_x_eff` 改为按 `segment_bucket` 选择；副轴继续使用 NORMAL KD，避免扩大行为面。
4. 为隔离控制律风险，阶段二功能提交仍暂时保留 terminal bucket，但它只允许维护
   `g_last_effective_bucket` 的视觉复位兼容行为，不再参与速度、PD 或 deadband。

阶段二板测通过后，再用独立清理提交完成：

1. 扩展内部 post-check 输出参数，返回最后一份获准且完成连续命中条件的 snapshot；视觉稳定复检达到
   REACHED 后，用该同一 snapshot 调用 `pose_observer_reset()`，不重新读取 latest committed ABS。
2. 删除循环内的 terminal/effective bucket 计算。
3. 删除 `g_last_effective_bucket` 定义、extern 和相关注释。

在当前默认 deadband 下，到位时 terminal bucket 必为 SHORT，因此 reset 的触发条件等价；但 reset 数据源
有一个刻意收紧：旧代码在复检返回后重读 latest committed ABS，可能拿到未参与稳定判定的新帧；新代码
必须使用完成连续命中条件的获准 snapshot，消除这段 time-of-check/time-of-use 风险。另一个明确边界是：
如果 PWA 把 deadband 在线改到大于 28.28cm，旧代码可能在尚未进入 SHORT 区时 REACHED 且跳过 reset，
新代码仍会在稳定复检 REACHED 且获准 snapshot 有效时 reset。两点都必须写入实验记录，不能宣称所有
运行期参数组合逐位等价。

第二阶段默认最终语义为“速度、位置 PD、deadband 全部属于物理段”。若板测显示 NORMAL/LONG
末端保持各自 KD 明显变差，则回退第二阶段 commit，保留已验证的第一阶段；是否增加连续 terminal
KD 属于新的调参设计，必须由用户提供板测数据并单独授权，不能在本计划中临时加入。

## 代码清理

`pick_profile_cfg_grid()` 的安全入口收敛直接服务阶段一，可以与阶段一提交；其余机械清理必须等两个功能
阶段通过后执行，并拆成独立 commit：

- 使用现有带越界保护的 `pick_profile_cfg_grid()` 作为正式 profile cell 唯一入口，删除无意义的
  `apply_direction_scale()` 转发层。
- 删除 active source 中只写不读的 `g_is_long_push` 定义、extern 和所有同步/清零语句；
  删除前重新扫描 active source；若出现任何 live reader，立即停止并重新设计。`__sdbg_repro/` 历史归档保持不动。
- 更新 `motion_model.h` 中 requested/segment/terminal 语义和 SHORT 阈值说明。
- 删除 STRICT 分支中已过时的旧 profile 数值与“SHORT KD 增强”注释，只描述当前真实选择关系。
- 更新 PWA 文档，明确“当前物理段继续读取已锁存 cell 的 RAM 值”，不改变协议、combo 或立即生效契约。
- `CHANGELOG.md` 顶插新里程碑；`AGENTS.md` 记录最终结构，不改历史实验条目。

## 日志与零开销要求

增加默认关闭的结构性编译开关 `MOTION_PROFILE_TRACE_ENABLED`，唯一真源放在
`project_compile_switches.h`。只记录段开始、首次进入末端区、段结束三个事件，不逐拍刷串口；字段覆盖
api、requested/segment/speed/control bucket、direction、total/remain、speed limit、实际 KD 和 result。
所有 trace 专用状态、计算和 `LOG_I(...)` 必须完整位于：

```c
#if MOTION_PROFILE_TRACE_ENABLED && RTT_LOG_ENABLED
...
#endif
```

默认关闭构建的 AXF/map 中不得存在 trace helper、状态或字符串。该开关只用于板测证据，不是运行时策略开关；
正式配置必须恢复为 0。

最终清理删除的是功能路径的 terminal bucket/threshold。为了保留三事件诊断，末端区判断只允许在上述
双 gate 内以 `trace_tail_zone` 形式存在；trace 关闭时连阈值计算也必须被预处理剔除。

不得新增 `rt_kprintf`、`printf` 或 UART 临时输出。现有 `[AUTO CMD]` 保持不动；需要观察 5ms/20ms
速度曲线时复用 PWA 现有 planner target/轮速/位移通道，不新增协议字段。

## 失败处理与回退

- requested bucket 越界时回退 NORMAL；direction 继续由现有 helper 保证为两种合法列。
- 非法 pose/target 仍在 segment 选择前沿用当前退出路径。
- cancel、timeout、stuck、visual fail-open 和 odom polyline 的返回语义不变。
- 第一阶段以独立 commit 和 tag 为回退单元。LONG 末段仍提速、SHORT 行为回归或构建矩阵失败时停止，不进入第二阶段。
- 第二阶段以独立 commit 为回退单元。到位时间、反向修正、最终 ABS 残差任一显著变差时只回退第二阶段，不撤销第一阶段速度修复。
- 视觉状态清理和死别名清理分别独立提交；清理回归只回退对应清理提交。
- 禁止整体 revert `af54667`：该提交同时恢复了距离型 planner，整体回退会重新引入历史时间型 planner 的结束归零问题。
- 不使用 `git reset --hard`；已提交回退使用 `git revert`，未提交实验只恢复本计划明确列出的临时结构开关。

## 验证契约

### 静态与构建

- `git -c core.whitespace=cr-at-eol diff --check` 通过。
- 在 `project_compile_switches.h` 中依次手动选择 NORMAL 与 DUCT；同一个
  `nor_sdram_zf_dtcm_v6` 均全量构建为 `0 Error(s), 0 Warning(s)`，最终恢复默认 DUCT。
- 规划快照中 `STRICT_INNER_PD_ENABLED=0`；临时置 1 编译通过后，恢复实施开始时的 live 值再完成最终构建。
- 规划快照中 `PWA_ENABLED=0`、`IPS200PRO_ALARM_ONLY_ENABLED=1`，两者互斥。PWA 合同构建必须成对临时改为
  PWA=1/alarm-only=0，证明已选 cell 的在线调参接口未断后，再逐项恢复实施开始时的 live 值。
- `MOTION_PROFILE_TRACE_ENABLED=0` 为最终配置；临时 trace+RTT log 构建用于 COM8 证据，之后恢复。
- 源码扫描证明速度 cfg 只来自 segment bucket；最终清理后 active source 中无
  `effective_bucket`、`g_last_effective_bucket`、`g_is_long_push`。
- 默认关闭构建的 map/AXF 中无 `[MPROF]`、trace helper 和 trace 状态。

### 实板决策矩阵

Agent 不烧录、不运行车上脚本或仿真。用户在 COM8/PWA 上依次验证：

| 场景 | 第一阶段预期 | 第二阶段关注点 |
|---|---|---|
| 5 格纯 MOVE | 全段 NORMAL，末段连续减速 | NORMAL KD 保持整段，到位无新增震荡 |
| 5 格 PUSH | 全段 LONG，不再在末 28cm加速 | LONG KD 保持整段，推送稳定 |
| 1 格 MOVE/PUSH | 从入口开始全段 SHORT | SHORT KD/死区保持现状 |
| 同向 MOVE->PUSH 合并 | 按请求的 LONG 全段执行 | 接箱与到位无回归 |
| 前/后/左/右 | profile 列与段前方向一致 | 四向到位指标无单向退化 |
| visual fail-open/odom polyline | 每个独立物理 leg 单独锁存 | 降级返回语义不变 |

记录最大速度、末 28cm速度、过冲、进入死区时间、误差过零/反向修正次数、轮速饱和、最终 ABS
残差和视觉复检次数。SHORT/NORMAL 四方向各至少 3 次，LONG 纵向/横向各至少 3 次；任一关键方向
3 次中有 2 次明显退化即判失败，不由 Agent 临时改参数补救。第一阶段通过后再开始第二阶段；第二阶段
通过后再执行机械清理和最终 map_2/3/4 Classic/Semantic/Bomb 回归。SDBG 只证明求解与动作合并未回归，
不能代替物理运动板测。
