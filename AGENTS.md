# AGENTS.md — 推箱子智能视觉小车 (西科视觉九队)

> **项目级记忆入口**。任何 session 一进来先读这个文件 + 下方 `## 关键文档`。
> 这是 git 仓库,改动 AGENTS.md / 关键文档后**直接 commit** 到本仓(无须 mavis memory)。

> **2026-08-18 移植后交接：** 接手 `car_guo` 时先读
> [`00_下个AI先读_视觉项目交接.md`](00_下个AI先读_视觉项目交接.md)，再读配套的
> [`01_视觉识别与求解历史问题及踩坑.md`](01_视觉识别与求解历史问题及踩坑.md) 和
> [`02_视觉文件地图与验证清单.md`](02_视觉文件地图与验证清单.md)。`00` 顶部的
> `car_guo` 接管说明优先于其中仍引用 `path_change/vision` 的历史章节。

---

## 0. 一句话

第 **21** 届全国大学生智能汽车竞赛 **智能视觉组**:实体小车 + 屏幕上的"虚实结合"推箱子游戏。
小车看车载屏幕玩游戏,系统通过全场摄像头 + AprilTag 实时把真车模映射到虚拟地图。
**3 个科目递进** + 炸弹元素 + 决赛对抗模式。

→ **完整比赛说明见 [`docs/competition-brief.md`](docs/competition-brief.md)**(硬件/赛题/规则/Q&A 全在这)

---

## 1. 仓库地图

```
rt1064-sokoban-car/
├── Project/
│   ├── CODE/
│   │   ├── semantic_solver_port.{cpp,h}     ← 主求解器入口
│   │   ├── solver_debug.{cpp,h}              ← sdbg_* shell 调试命令
│   │   └── ...
│   └── MDK/RT106X.uvprojx                    ← Keil 工程
├── docs/
│   ├── competition-brief.md                  ← ★ 比赛说明(必读)
│   ├── rt1064-high-speed-memory.md            ← RT1064 高速内存说明
│   ├── plans/                                ← 历史方案/计划
│   └── 实验日志/                              ← 板测、构建与串口归档
├── openartplus_map/main.py                   ← 全场地图识别与绝对定位正式入口
├── openartplus_class/main.py                 ← 图片分类正式入口
├── openartmini_number/main.py                ← 数字识别正式入口
├── udp_bridge.py                             ← 手机/电脑/小车 UDP 中继
├── phone-debugger/                           ← 手机端 WiFi 调试遥控 APP (同仓子项目,见 §5.5)
├── CHANGELOG.md                              ← 重要里程碑(顶插,Keep a Changelog)
└── README.md
```

---

## 2. 求解器架构速记

> 详细见 `docs/competition-brief.md` §4。下面是**对应代码**。

| 模式 | 调度函数 | 兜底 |
|------|---------|------|
| **Classic**(传统推箱子) | `classic_solve_greedy` (Hungarian + 1-step lookahead) | `classic_try_buffer_unblock` (caged box 链式锁死) |
| **Semantic**(图片分类) | `solve()` Phase 2 (heuristic lookahead + `find_buffer_move`) | 同上 (模式无关) |
| **Bomb**(任意模式 + TNT) | 先调 `classic_try_bomb_unblock_*` → 再走本模式 | 同上 |
| **闯关** | 一关结束回发车区自动开下一关 | — |
| **对抗**(决赛) | 我们**不重点准备**;但路径规划要支持斜向、车头自识别 | — |

**3 modes × 1 executor = 3 组合**。Pure Pursuit 链已于 2026-07-11 物理删除，
Classic / Semantic / Bomb 全部只走 `execute_plan_step_by_step()`，改 solver 时测这 3 组合。

---

## 3. 约束清单(快速违反检查表)

- 整车投影 ≤ **35cm × 35cm**
- 顶部标识牌高度 **15cm ± 0.5cm**,**不能旋转**
- 标识牌下两磁铁间距 **20cm ± 0.2cm**
- 标识牌上铁片是**现场统一配发**,不分正反;自己车顶**装磁铁**
- 一次只准推 **1 个箱子**
- 推过的目标点**算合法**(TNT/箱子都能推过目标)
- 越过外圈灰墙 → **比赛结束**;外圈**不能炸**
- 数字 **6/9 颠倒算对**;数字侧**有 90°/180° 旋转**
- 比赛**随机抽图**(8/16 题库);允许使用下述“规范化完整状态路径库”，但禁止按地图名或散落坐标特判
- 罚时 **30 秒/箱**;< 50% 完成**无效成绩**
- 比赛时间 = 出发 → **回发车区**

### 3.1 测试用例中立性与识别逻辑审计

- 生产代码仍不得读取或适配测试名称、fixture ID、选定用例集合、测试执行顺序、重复次数、基准耗时或测试期望值。禁止测试专用分支、fixture hook、用例专用编译开关/global，以及依赖测试顺序才会生效的 warm cache。
- **允许比赛题库路径库（2026-08-22 用户明确授权）**：可离线求出并在固件中保存已知合法地图的箱目标分配、完整动作序列、炸弹位置和车辆总路程；也可保存首次运行求得的结果供后续运行或重启后直接查表。路径库属于本项目对“禁止预计算答案表”的明确例外。
- 路径库不能用地图变量名、测试名称或 registry 序号作为生产键。键必须来自摄像头/运行时提交后的规范化完整状态，至少覆盖模式、地图尺寸与逐格墙体、车辆离散位置（需要时含车头）、全部活动箱、可用目标及其类型/消费状态、全部 TNT、爆炸半径和会改变合法路径的规则开关。
- 哈希只可用于索引预筛，命中后必须逐项比较完整状态；不同发车位置、识别配对、目标消费状态、炸弹状态或墙体状态必须作为不同条目，或者回退通用求解器。禁止只凭 32/64 位哈希执行路径。
- 路径条目中的固定坐标和动作序列必须集中在明确的路径库模块内，不得散落成 `if (map/坐标)` 特判。库未命中、条目版本不兼容、内存不足或状态不完整时，必须走通用规划流程，不能强制收敛到近似条目。
- 查表执行前必须验证初始完整状态；逐步执行时继续验证动作前置条件、对象身份、目标占用和炸弹/墙体事务。任一步不一致应中止该条目并以当前真实状态重规划，不得继续执行陈旧路线。
- 经典地图允许以车辆走过的总格距为第一优化目标离线选取理论最优路径。测试可断言路径库命中/未命中、合法性、总路程、回退和状态隔离，但不得通过隐藏测试身份让生产代码选择条目。
- 识别故障不得只修暴露问题的地图。必须审计完整链路：候选生成、物理观察前置条件、对象选择与评分、结果接收、状态提交、去重/重试、闭包交互和失败退出。
- 路径库不得用于掩盖或绕过识别失败；只有识别链已按既有接收规则提交出完整状态后才能查表。识别修复本身仍只能依赖当前输入、物理状态、传感器结果和通用几何/规则，并保留无关运动、规划参数和既有闭包语义。
- 每次识别修复都要验证定向复现，以及从当前 registry 一次随机选定并固定记录的额外样本；失败后不得重抽。验证通用识别/安全不变量和相关非回归行为，单图通过不等于问题已解决。

---

## 4. 工作约定(跟用户合作的默认)

- **一切以当前代码为准，严禁以注释为依据推理/下结论 (2026-08-16 用户明确规则)**:
  - 注释、文档、旧提交、旧文件位置都可能过时或与实际编译不一致，**一律不得**作为"当前生效行为/周期/数值/开关/调用链"的依据
  - 任何关于"当前生效值 / 控制周期 / 开关是否打开 / 某条链路是否起作用"的结论，必须追溯到**当前工作区实际代码**（唯一真源头文件 + 实际 PIT/中断配置 + 实际调用链），并给出 `文件:行号`
  - 典型反例: `isr.c`/`speed_control.c` 注释写"5ms 内环",实际 `motion_model.h` `CONTROL_LOOP_PERIOD_MS=2`(2ms)、`CONTROL_LOOP_DT=0.002f`、`ANGLE_PID_LOOP_DT/PID_dT` 都跟随 2ms
  - 自检: 提到周期/数值/开关前，先 `rg -n` 当前工作区的 `motion_parameter_defaults.h` / `project_compile_switches.h` / `motion_model.h` / `speed_control.c` / `isr.c` 等，再核对实际 PIT 与 ISR 配置；**不得**引用旧注释、旧提交或旧仓库路径

- **不动底盘**:碳纤维**只能加在底板上面**,不能替换
- **C++ 路径在 RT1064 / RT-Thread 上跑**(ARMCC / Keil MDK),用户在板子上手动测
- **测试边界**:agent **不生成/不跑** 任何车上脚本/仿真;用户在板子测 + 贴串口日志
- **调试入口**:`sdbg_*` shell 命令 + 串口日志(COM8)
- **新增日志必须纳入现有门控 (2026-07-14 用户明确规则)**:
  - 任何新写的运行日志都必须复用项目已有门控；RTT 普通日志默认走 `LOG_I(...)`，模块已有专用编译期/运行期门控时走该模块门控
  - 禁止新增无门控的 `rt_kprintf` / `printf` / UART 临时调试输出；确需新增日志类别时先接入现有总开关体系
  - 对应门控关闭后，新增日志输出及其专用计算应被编译剔除或保持零运行开销；提交前核对关闭态
- **回归基线**:map_2/3/4 通过 → 算"基本稳";新 map_6/7/8 → 测新问题
- **commit 风格**:逐个 commit;遇到回退就回退;CHANGELOG.md 顶插新里程碑
- **PowerShell + git commit 多 -m + 半角引号会炸**:用 temp file + `git commit -F` 或换全角
- **参数/系数调整只能用户改 (2026-06-03 用户明确规则,2026-06-11 用户重申:省赛后永久生效,不再因比赛阶段改变)**:
  - agent 只能给"行号 + 当前值 + 建议值 + 改的理由"清单, **不动代码**
  - agent 可以做的事:写代码、加新函数、改架构、加结构性预编译开关、修编译错、清死代码、写文档、写测试、加日志、做排查与解释 — 这些**都不是参数**,不在限制范围内
  - agent **不**做的事:直接修改 `*_PCT` / `*_CORRECTION` / `*_DEC` / `POS_KP` / `POS_KD` / `MAX_*` / `KF_MIN_P` / 任何 f 系数 / 任何 `1 → 0` 翻转系数 的数值
  - **唯一例外**:用户当场明确说"帮我改 + 给我值" 才动手,改完立刻 commit + 在 commit message 标 `❗EXCEPTION❗`。不再有"应急窗口""倒计时"之类的自动豁免
  - 结构性预编译开关 (如 `PROTOCOL_DEBUG`, `FEATURE_ENABLED` 这种 0/1 总开关) 仍可加 — 因为是控制代码路径, 不是调参
  - **特别注意 `MAX_ACC_LINEAR`**(motion_model.h:96):它是全局 ramp,所有动作共用,改它会影响整车的"起步冲不冲"。比单点 PID 旋钮影响面大 5-10 倍。
- **用户 uncommitted 改动一并提交 (2026-06-12 用户明确规则)**:
  - 工作区里跟 agent 改动**无关**的 uncommitted diff, 一般是用户**手动改**的
  - agent 不要 `git checkout` / `git reset` / `git clean` 把这些改动丢掉
  - agent commit 时**一并带上**这批用户改动 (用 `git add <file>`), commit message 写明"含用户手动改动"
  - 内容以**最新读取的实际文件**为准, 不要拿 git HEAD 当"原值" 跟用户争"原值是多少"
  - 跟前面"参数只能用户改"是同一类规则, 工作流默认
- **OpenART 目录保留规则 (2026-07-12 用户明确)**:
  - `openartplus_map/`、`openartplus_class/`、`openartmini_number/` 内的 `main(FYH).py`、旧测试脚本和备用模型**全部保留**
  - 当前正式入口仍是各目录的 `main.py`;“非正式入口”不等于“可清理”,agent 不得删除、移动或合并上述备用资产
- **commit 4 项 ✓ 核对清单 (2026-06-12 用户强化规则, 起因为 KEY1/3 发车方向 4 次 commit 才稳定)**:
  - 任何"加新功能/加新分支/加新代码路径"的 commit, 顶部**显式**列 4 项核对, **逐项打勾**才 commit:
    1. **决策块数值**: 新分支算的 d_X / d_Y / 任何中间变量跟老分支**物理意义**对得上 (如 KEY1=BACK/UP → d_X=0, d_Y=-d)
    2. **helper 选档正确**: 调任何 profile / bucket / direction helper 时, 喂的输入跟文档说的"虚拟车头 -Y / 180° 偏置"一致, 不需要返工 v5 helper
    3. **global 残留**: 写新 global 变量 (g_xxx) 跨线程用时, 决策块**读后清 0**; 残留会不会被下一段 / 下次发车**错误**继承
    4. **流程/结构 5 路对称**: 加新分支 (1/2/3/4) 时**所有**分支 (含老 fallback) 走**同一种结构** (决策 → 设 d → 设字符串中间变量 → 1 个统一日志 → 1 个统一 IPS), 不在 if 块内**新加**"调试日志 / 覆盖 IPS"等**新语句**; 新加的内容用**字符串中间变量**统一在**外层**调, **不**破控制流
  - **口诀**: "改前 byte-by-byte 不动的部分, 改后 byte-by-byte 也不能动" (用户原话: "不是文字狱", 意思是控制流 / 结构 / 流程不能动, **不是**字字一致)
  - **反例 (KEY1/3 发车方向 4 次 commit 才稳定)**: 
    - 6e31479 漏核"决策块数值" → 实际走"右+上"斜线 (f8a6f81 修)
    - f8a6f81 漏核"global 残留" → 不按 KEY1/3 + 直接 KEY5 时残留覆盖 SWITCH3 (39eea9c 修)
    - 39eea9c 漏核"流程/结构 5 路对称" → 新加的调试日志/IPS 覆盖破流程 (f7444f3 修)
    - **3 次** 漏核, **3 次** BUG, 全是用户**事后**指出来才意识到

---

---

## 5. 当前状态(2026-08-17)

- ✅ **区赛已结束 (2026-07-19):第三名 + 一等奖,晋级国赛**
- ✅ **国赛是下一个节点:2026-08-21 ~ 08-23 @ 安徽大学,冲刺周**
- ✅ `code_fiiiiinal3` 求解算法阶段移植已集成到 `main`;Classic / Semantic / Bomb 全部只走 `execute_plan_step_by_step()`
- ✅ 从动轮里程计及其专用 KF 融合链已物理删除；正式位姿唯一链路为四主动轮编码器 + IMU 航向 + PoseObserver + ABS 锚定/固定回放/残差修正
- ✅ 3x3 爆炸半径静默全量实验 47/47 收到 `Solve ended`;排除 map 32/41 地图数据问题后,有效地图 45/45 通过
- ✅ 最终默认固件 ARMCLANG V6.24 全量构建、烧录、FinSH/MSH 与 SDBG 前置链路均已验证
- ⚠️ 1x1 爆炸半径有效地图 41/42 通过;map 5 仍有 2 个 active box,是当前已知求解回归
- ⚠️ 麦轮平移与直行仍有物理不对称,方向 profile 结构已存在,具体系数继续由用户板上调整
- 详细迁移矩阵、构建哈希和逐图结果见 `CHANGELOG.md` 顶部及 `docs/实验日志/20260712/`

### 5.0 排查结论备忘(2026-06-11)

- **`g_profile_normal_move` 和 `g_profile_long_push` 是同一组数**(motion_model.c:263 vs 270)。头文件 motion_model.h:635 注释的 `(a_acc=6)` 是**过时注释**,实测 `a_acc=8.0`。
- **bucket 实际只有两档有效**:NORMAL/LONG 两者等价,SHORT(v_max=0.7) 是唯一真差异档。
- **外层 profile 已于 2026-08-08 改为距离闭环限 jerk S 曲线**。每个 `g_profile_grid[3][2]` cell 均有独立 `j_acc/j_dec`；`a_acc/a_dec` 仍是峰值加/减速度，jerk 只改变达到峰值的快慢，不允许突破峰值。默认 jerk 用原公式 `a²/v_max` 初始化，PWA combo 27/28/29 可分别调整 NORMAL/LONG/SHORT 两轴 jerk；最终 `last_body_vx/vy` 仍被 2ms `apply_ramp` 二次保护/平滑。
- **Pure Pursuit 链已删除**：不再存在 `PP_ENABLED`、PP 运动模式、PP shell 命令或求解器分派；比赛动作唯一进入 `execute_plan_step_by_step()`。
- **`SPEED_CC_DISABLE_STRAIGHT_THRESH=0.10f`**(speed_control.c:61/457):直行时(`|body_vy|<0.1`) CC=0,平移时 CC=0.25,4轮被对角线对强制同步。**这只是为了稳定, 不会让平移比直行快**。

> 上述 4 条都是"用户以为是一回事,代码里其实是另一回事"的坑,改调参 / 解释现场现象前先回到这里核对。

### 5.0b NORMAL/DUCT 运动参数唯一入口 (2026-07-16)

踩坑教训:**注释里的历史值或旧文件位置 ≠ 当前编译值**。完整 NORMAL/DUCT 动力学默认值的
唯一源码入口是 `Project/CODE/motion_parameter_defaults.h`；`motion_model.c`、
`speed_control.c` 只保留 PWA 可写 live RAM，不再放两套参数数值。

**当前位置环初值**(正式四主动轮位姿链):
- NORMAL: `NORMAL_POS_KP_DEFAULT = -0.35f（[2026-08-11] 已全面对齐 DUCT 链路参数）`
- DUCT: `DUCT_POS_KP_DEFAULT = -0.35f`
- 两套 `POS_KD = -0.05f`，`POS_KD_SHORT = -0.01f`
- 两套 NORMAL/LONG/SHORT deadband 都为 `0.35f`（[overshoot 2026-08-10] 原 0.707 已调回 0.35，❗EXCEPTION❗ 用户给定值；配合 `POS_OVERSHOOT_CM`（当前 == `POS_TOLERANCE`）让平移落点 = 目标+POS_OVERSHOOT_CM±POS_TOLERANCE，车必然穿越原目标）
- 两套 KP/KD taper scale 都为 `1.0f`，当前分段倍率不衰减
- 到位穿越过冲/末端推进相关**数值参数统一集中在 `motion_parameter_defaults.h`**（NORMAL/DUCT 分区 + `MOTION_ACTIVE_*` alias）：`POS_OVERSHOOT_CM`/`POS_MIN_PUSH_CMPS`/`TURN_OVERSHOOT_DEG`/`TURN_ARRIVAL_THRESHOLD_DEG`/`TURN_MIN_ANG_SPEED_RADPS`（`POS_TOLERANCE` = active deadband）；**结构开关集中在 `project_compile_switches.h`**：`MOVE_ARRIVE_OVERSHOOT_ENABLED`/`POS_MIN_PUSH_ENABLED`/`TURN_MIN_ANG_SPEED_ENABLED`。旋转到位阈值 `TURN_ARRIVAL_THRESHOLD_DEG` 已 0.1°→0.05°（❗EXCEPTION❗），旋转落点 = 目标+TURN_OVERSHOOT_DEG±TURN_ARRIVAL_THRESHOLD_DEG（当前两宏同值 → [目标, 目标+0.1°]）

→ NORMAL/LONG 使用 `POS_KD=-0.05f`，SHORT 使用 `POS_KD_SHORT=-0.01f`；不能再沿用
“三档 PD 完全一致”或“SHORT KD 增强”的旧结论。

→ 完整双参数组合范围还包括 6 格五参数 profile (`v_max/a_acc/a_dec/j_acc/j_dec`)、HOLD/TURN/TURN Fine、ramp/刹车、BODY
correction/直线偏置和四向四轮速度 PID/bias/FF/CC/static FF；全部在同一头文件按
NORMAL、DUCT 分区，末尾 active alias 由 `MOTION_PARAMETER_VARIANT` 编译期选择。

-> **[speed-pid-seg 2026-08-14] 四向四轮速度 PID / static FF PWM 两表已扩展为
`[direction][segment][wheel]`**（setpoint bias 后改为 `[direction][segment]` 对角线增益, 见下），SEG 与 body bias/correction **同一种
分段**（SEG0=0-50cm / SEG1=50-100cm / SEG2=>100cm，`BODY_COMP_SEGMENT_*`），运行期
段号复用 `g_body_comp_segment`（段初按本段总距离锁存），2ms 速度环按 (方向, 段) 任一
变化懒加载软切。默认三段 = 原单段值逐字复制（零回归）；按段差异化只改
`motion_parameter_defaults.h` 对应段字面值。PWA/menu 写入无段通道，经
`speed_pid_params_broadcast`/`speed_setpoint_bias_broadcast` 广播全部段；读数走
`speed_pid_segment_current()`。`speed_pid_apply_direction(dir)` 保留为兼容包装。

-> **[speed-bias-diag-gain 2026-08-16] 设定值偏置链已改造为对角线轮速增益**：
表 `g_speed_setpoint_bias_dir[dir][seg]` 每项 = 主对角线(LF+RB) 相对副对角线(RF+LB)
的轮速比(无量纲, 默认 1.0 = 零回归)；2ms 速度环零和重分配(主对角线 +Δ/副对角线 -Δ,
Δ=(gain-1)*平均|轮速|), 4 轮总轮速和与旋转不变, 只注入正交轴分量抵消对角线摩擦
不对称漂移, 不改变目标前进距离。PWA combo 0-3 ch4 = dGain(原 bLF/bRF/bLB/bRB 并入)。

→ Keil 工程只保留 `nor_sdram_zf_dtcm_v6`；旧 v5 与复制的 DUCT target 均已删除。
NORMAL/DUCT 不再各占一个 target，只允许在 `project_compile_switches.h` 手动修改
`MOTION_PARAMETER_VARIANT`，然后全量编译同一个 v6 target。默认值为 DUCT，KEY2 仍只控制涵道硬件。

**自检**: 提到任何双参数组合运动数值 → 必须直接 `rg -n` 当前工作区的
`motion_parameter_defaults.h`，再核对 `project_compile_switches.h` 中手动选择的宏；不得从
Keil target define、旧注释、旧提交或 `motion_model.h/.c` 的历史位置推断。

### 5.0f 编码器硬件变体一键切换 (2026-08-11)

换编码器硬件只改一个宏，不动任何运行参数。真源在 `project_compile_switches.h` 的
`ENCODER_HARDWARE_VARIANT`（`DIR_1024`=现役 1024 线方向编码器 / `QUAD_4096`=4096 线正交编码器）。

- **`ENCODER_LINES` 语义 = "每圈计数器计数个数"（转数换算除数），不是物理线数**。
  `DIR_1024`→1024（1x），`QUAD_4096`→16384（4096 物理线 × 4x 正交解码）。设成 4096 会让
  里程计/速度环多算 4 倍。消费点仅 `motion_model.c` 的 `regular_to_pulse` / `pulse_to_regular`。
- **`ENCODER_MODE_QUAD` 真源在 project_compile_switches.h**，由变体派生；`zf_qtimer.c` 首行已注入
  project_compile_switches.h，`#if ENCODER_MODE_QUAD`（zf_qtimer.c:162）才能真正切
  `kQTMR_QuadCountMode`。**此前 QUAD 硬件路径是死代码**（zf_qtimer.c 只从 zf_qtimer.h 读到兜底 0），
  实施时若漏注入会误以为已切换实则仍 DIR。
- 换件后 QUAD 下四轮计数方向可能随 A/B 接线相位翻转 → 板上逐轮实测
  （`wheel_speed_mt_status` + 屏 Page13 编码器监控），`wheel_speed_mt.c` 表内 `logical_sign`
  （当前全 -1）可能需按轮微调。

**自检**: 提到任何编码器分辨率/`ENCODER_LINES`/QUAD → 直接核对 `project_compile_switches.h` 的
`ENCODER_HARDWARE_VARIANT` 当前取值，及 `zf_qtimer.c` 首行是否注入该头；不得从 `zf_qtimer.h` 的
`#ifndef` 兜底或旧注释推断当前生效模式。关联 [[encoder-hardware-variant-switch]]。

### 5.0c IMU2 半速积分坑 (2026-07-05)

- **现象**: `IMU2_ENABLED=1` 后设定旋转 90°, 实车约转 180° 才停。
- **根因**: `imu963ra_b_thread()` 成功后置 `g_imu2_alive=1`, 但 PIT_CH3 中断曾只清标志、不调用 `imu963ra_b_pit_handler()`, 导致 `g_gyro_z_dps_b_shared` 长期为 0; IMU1 融合分支变成 `(gyro_z_dps + 0) * 0.5`, `current_angle` 积分半速。
- **修复点**: `Project/USER/src/isr.c` 的 PIT_CH3 分支在 `IMU2_ENABLED=1` 时必须调用 `imu963ra_b_pit_handler(NULL)`; 两个 PIT handler 原型在 `zf_device_imu963ra*.h` 中维护。
- **排查口诀**: 90° 实转 180° 优先查 `g_imu2_alive` 与 `g_gyro_z_dps_b_shared` 是否同时真实更新, 不能只看 IMU2 init 成功。

### 5.0d 角度环归一化语义 (2026-07-05)

- **TURN 模式**: `turn_to_angle(x)` 接收的是绝对虚拟航向, 按 360° 归一化后执行; 例如 `400°` 等价于 `40°`, **不是**相对多圈旋转 400°。
- **HOLD 模式**: 最短角误差在 ±180° 有数学奇点, 不能在大偏差时满幅回正。当前实现对 HOLD 的角度回正项在 90°~180° 连续衰减, 到 180° 只保留陀螺仪角速度阻尼并清积分, 避免手动抬车旋转跨边界瞬间反向猛打。
- **调试提示**: 若要测试大角度旋转到位, 用 TURN; HOLD 只负责行进航向保持和小扰动回正, 不负责从任意翻转角强行找最近方向拉回。

### 5.0e 运动层车体方向符号 (2026-07-06)

- **当前底盘坐标语义**: `v_fwd > 0` = 小车实际前进, `v_fwd < 0` = 小车实际后退; `v_left > 0` = 小车实际向自身左侧移动, `v_left < 0` = 小车实际向自身右侧移动。
- **硬件方向补偿**: 2026-07-06 正式发车实测确认, 底层轮速输出相对车体语义 fwd/left 均反向; `motion_model.c::apply_mecanum_kinematics()` 需要对 `vx/vy` 统一乘 `-1` 才能让实车方向与语义一致。`update_position()` 保持同样的反向补偿, 与控制路径对称。
- **速度阶跃旁路**: KEY4 speed-step 调参直接写四轮 PID Target, 不走 `apply_mecanum_kinematics()` / `speed_set()`。它是独立实测链路, 方向矩阵不能从正式发车运动学推导: FWD=`LF+ RF- LB+ RB-`, BACK=`LF- RF+ LB- RB+`, LEFT=`LF- RF- LB+ RB+`, RIGHT=`LF+ RF+ LB- RB-`。KEY4 启动阶跃时会消费一次 KEY1/KEY3 写入的 `g_depart_direction` 并清零, 避免下次“不按 KEY1/KEY3”时被旧方向残留覆盖 SWITCH3 fallback。
- **排查提示**: 若以后又出现"以为前进实际后退 / 以为左移实际右移", 优先确认 `apply_mecanum_kinematics()` 的 fwd/left 硬件补偿没有被误删, 再查电机/编码器接线与 `speed_set()` 目标符号。

### 5.0f 4096-line quadrature encoder and M/T thresholds (2026-08-11)

- The active encoder variant is `ENCODER_HARDWARE_VARIANT_QUAD_4096` in
  `Project/CODE/project_compile_switches.h`: 4096 physical lines with QTIMER 4x
  decoding equals 16384 actual CNTR count/rev.
- `ENCODER_MODE_QUAD`, `ENCODER_COUNTS_PER_REV`, and the legacy alias
  `ENCODER_LINES` are derived from that single variant. Do not define them in
  Keil target options or local headers.
- M/T method boundaries preserve the DIR_1024 physical speeds by scaling with
  actual count/rev and `PID_dT`. Current QUAD_4096 values are T <= 5.12,
  fusion 5.12..30.72, and M >= 30.72 pulse/2ms. M uses the current raw 2ms
  encoder delta with no rolling average. Reversal rebuilds only the T baseline,
  so the current reverse M sample remains available to the speed loop.
- Changing encoder resolution changes pulse-domain PID error magnitude. PID
  gains remain user-tuned parameters and must not be changed by an agent unless
  explicitly authorized under the parameter exception rule.

### 5.0g 2ms control timing baseline (2026-08-11)

- PIT_CH0 runs the wheel-speed and angle loops every 2ms. `CONTROL_LOOP_PERIOD_MS`,
  `CONTROL_LOOP_DT`, `ANGLE_PID_LOOP_DT`, and `PID_dT` are the timing source in
  `motion_model.h`; `move_to_position_internal()` remains the position loop and
  runs every 10ms.
- IMU1/IMU2 software sampling and gyro integration remain on PIT_CH1/PIT_CH3 at
  `IMU_GYRO_SAMPLE_US=1000u` and `IMU_GYRO_SAMPLE_DT_S=0.001f`.
- The NORMAL/DUCT wheel-speed defaults are uniformly
  `Kp=20.5, Ki=0.5, Kd=0.0, MaxOut=6000.0` ([2026-08-14 ❗EXCEPTION❗] 用户授权
  换推荐保守值，明天重新调参)。HOLD defaults are
  `0.50/0/2.0/0/1.5/0`; TURN defaults are `0.15/0/0.25/0/4.0/0.20`; TURN Fine
  defaults are `0.20/0.0005/0.40/0.5/3.0`.
- Position profile feedforward is `0.20` for both parameter variants. All four
  body straight-direction angle biases are zero in both variants, all diagonal
  wheel-speed gain entries are `1.0`, and `SPEED_SETPOINT_BIAS_ENABLED=0`.
- PWA keeps its physical cadence: 2ms sampling into a 20-slot ring, 20ms
  parameter polling/sending, and 500ms send-failure backoff.
- M feedback no longer has a separate multi-cycle window: low speed remains T,
  the transition remains continuous T/M fusion, and high speed uses the raw
  current-cycle M count. The 5.12/30.72 pulse/2ms boundaries remain unchanged:
  M contributes zero weight at the lower boundary and its one-count error is
  at most about 3.3% when the pure-M boundary is reached.

### 5.0h 速度环闭环单位域 (PULSE vs RAD_S) (2026-08-14)

- **新增编译开关** SPEED_LOOP_DOMAIN（真源 project_compile_switches.h，默认
  SPEED_LOOP_DOMAIN_RAD_S）：PULSE=历史"脉冲每控制周期"闭环；RAD_S=轮 rad/s
  物理域闭环 + 增量式 PID dt 归一化。一键回退对比：改回 PULSE 全量编译同一 target。
- **RAD_S 域换算**（唯一消费点 speed_control.c 顶部宏块 + PID_Calculate_Incremental_DT）：
  - 目标 = mecanum_wheel_speed_rpm / GEAR_RATIO（电机 rad/s → 轮 rad/s）；反馈 =
    pulse_to_regular()（编码器脉冲 → 轮 rad/s，含 30/70 齿轮比）。二者同域，消除
    历史"电机域 vs 轮域"隐含齿轮比歧义。
  - 换算系数 S = 2π·ENCODER_GEAR_TEETH / (ENCODER_LINES·DRIVEN_GEAR_TEETH·PID_dT)；
    Kp /S、Ki /(S·dt)、Kd ·dt/S、FF 增益 /S、bias/加速度上限/死区/阶跃幅值 ×S。
  - PULSE 域下各 scale 恒为 1.0，行为与历史字节级一致；给定同一套增益数值时两域
    产生完全相同的 PWM（精确等价）。
- **发热根因回顾**：编码器 1024→4096 线（16384 计数/圈）使脉冲域小误差 ×16，等效
  增益放大 16 倍 → 微小高频震荡 → 电机发热。RAD_S 域把该缩放显式吸收进换算系数，
  回路内部量纲物理化。注意：**存储值仍是脉冲域**（PWA 写入/回读一致），真正对编码器
  分辨率"免疫"需将来把增益按物理量纲重新整定并存储（属参数改动，agent 不动）。
- **自检**：提到速度环 PID 增益"当前值"→ 直接 rg -n SPEED_PID_PARAMS 当前工作区
  motion_parameter_defaults.h（§5.0g 的 "100/4.0" 是迁移期旧值，当前 DUCT 已非该值）；
  提到闭环单位 → 先核对 project_compile_switches.h 的 SPEED_LOOP_DOMAIN 当前取值。

### 5.0i 中断实时性基线与 ISR 丢样机理 (2026-08-16)

- **PIT 单向量结构**: PIT_CH0 (2ms 速度/角度环) / CH1 (IMU1) / CH3 (IMU2) 共用
  `Project/USER/src/isr.c::PIT_IRQHandler` 一个向量, **同优先级互不抢占**, 固定顺序
  CH1 → CH3 → CH0 (IMU 采样先于 2ms 控制块, 角度环消费最新航向)。
- **W1C 先清后跑**: 每通道先 `PIT_FLAG_CLEAR` 再跑 handler。PIT 是周期定时器,
  到期固定节奏发生; 历史上"handler 之后才清标志"会把 handler 执行期内到期的周期
  **静默吞掉** —— IMU 通道丢样 = 丢角度积分, CH0 丢拍 = 四轮保持旧 PWM 多 2ms。
  5ms→2ms 迁移后 CH0 块出现频率 ×2.5, 与 CH 通道到期碰撞概率同步上升, 是
  "角度积分精度变差"的第一嫌疑机理。先清后跑把"静默丢"变成"下一次 IRQ 立即补跑"。
- **NVIC 优先级全景** (grouping=3, 数值小=优先级高; 改前 PIT=8 被 UART8 抢占):
  - USB 3 (当前未初始化) > **PIT 5** (真源 `PIT_IRQ_PRIORITY`,
    project_compile_switches.h; zf_pit.c 首行注入该头, 同 zf_qtimer.c 先例)
    > LPUART8 6 (OpenART ABS 链路, 逐字节 RX) > LPUART4/5 12 (数字/物体识别)
    > 控制台 LPUART1 14 (board.c) > SysTick 15。
  - RT-Thread 临界区用 PRIMASK (cpsid i), 内核完整性不依赖 BASEPRI,
    优先级重排对内核安全无影响; 改优先级只改抢占先后, 不属调参。
- **诊断**: `ISR_TIMING_DIAG_ENABLED` (project_compile_switches.h, 默认 1) +
  FinSH 命令 `isr_timing_status` → 每通道 handler 耗时 max/IIR avg、两次服务间隔
  max、丢拍计数 (间隔 > 1.5× 周期), 以及整条 PIT ISR 总耗时。纯整数 DWT CYCCNT,
  稳态零输出。**板上验收**: TOTAL max 必须远小于 1ms; IMU 通道 overrun 增长
  即存在丢样。空闲线程为忙等 (无 WFI), CYCCNT 连续有效。
- **已知未爆的雷**: ① LPSPI3 上 IMU2 / IPS200 / PAW3395 宏定义同总线
  (zf_device_imu963ra_b.h / zf_device_ips200.h / paw3395.h); 当前屏幕走
  ips200pro **软 SPI**, IPS200 硬件驱动与 PAW3395 均未 init, 才没炸。谁要启用
  IPS200(hw) 或 PAW3395 必须先换总线或加互斥。② 线程态 `rt_hw_interrupt_disable`
  (PRIMASK) 是唯一能整段屏蔽 PIT 的东西, 2026-08-16 审计 motion_model.c 等
  全部包裹短 helper, 无长临界区; 新增临界区必须保持 µs 级。③ 热路径代码在
  cacheable SDRAM (scf ER_m_ram_text) 执行, ITCM 迁移为可选后续优化。
- **自检**: 提到中断优先级/ISR 顺序/丢样 → 先核对 isr.c 当前块序与
  project_compile_switches.h 的 `PIT_IRQ_PRIORITY`/`ISR_TIMING_DIAG_ENABLED`,
  不得引用本节历史数值; 改 PIT 相关行为后跑 `isr_timing_status` 验证。

### 5.1 比赛时间表(更新于 2026-08-17)

| 阶段 | 时间 | 距今 | 状态 |
|------|------|------|------|
| **省赛** | **2026-06-05** | 已结束 | 历史规则与版本已归档 |
| **区赛 / 分赛区** | **2026-07-19** | 已结束 | **第三名 + 一等奖,晋级国赛** |
| **国赛** | **2026-08-21 ~ 08-23** | **4 天** | ⏳ 下一个节点 @ 安徽大学 |

> 当前进入国赛冲刺周:优先做板上回归、已知问题定向修复和部署核对;避免一次性大改,逐项提交并保留可回滚 commit。

### 5.2 比赛关键决策(沿用)

| 决策 | 当前状态 | 国赛待验证 |
|------|---------|-----------|
| **Bomb 元素** | 规则未提,代码已支持 | 是否启用看现场规则 |
| **6/9 颠倒** | 模型已稳定 | 是否启用看现场规则 |
| **关卡一 + 关卡二连跑** | 已稳定 | 沿用 |
| **预赛 3 箱 / 决赛 5 箱** | 代码已支持 | 3 箱已测,5 箱需再测 |

### 5.3 比赛流程(关卡连跑,沿用)

```
[发车区] → 裁判按空格 → 小车发车键 → 小车驶出发车区
   ↓
[关卡一:传统推箱子 3 箱] → 推完 / 回发车区
   ↓
[自动回发车区](关键:小车需自规划回发车路径)
   ↓
[关卡二:图片分类 3 箱,目的地并列] → 推完 / 回发车区
   ↓
[系统自动结束计时] → 总时间 = 关卡一 + 关卡二
```

**关卡完成后的返航事实 (2026-07-11 用户确认)**:
- 每关任务完成后，虚拟地图内墙体会全部消失；Phase 3 无需为原地图墙体规划绕障路径。
- Phase 3 直接以发车区 dock 的 1 基浮点绝对坐标作为唯一高层目标；碰撞距离留下的正常 pending 偏移由该绝对目标吸收，不先单独回整数格中心。
- 正式位姿帧精简为 `ABS:row,col;CRC:XX`：ABS 是 1 基连续浮点格心，CRC-8 覆盖 `ABS:row,col` 主体；离散格由 MCU 从 ABS 确定性派生，固定 50ms 历史回放与 0.95 残差修正只作为观测器内部策略直接应用，不再伪装成逐帧 `DT/CONF` 数据；线上不再发送 `CAR/DT/CONF/SQ`，独立相对 `CAR/VEC/TRACK/CHECK` 链也已删除。

**预赛时长 25 分钟/队,3 次有效成绩取最佳;前 30% 晋级决赛;决赛箱子变 5 个、赛道变。**
**零裁判模式:必须全程录视频(1080P,场地+大屏同框),5 分钟内现场上传。**
**标识牌规格:30cm × 15cm = 7.5cm 红 + 15cm AprilTag + 7.5cm 灰绿,高 15cm ± 0.5cm。**

详细:见 `docs/competition-brief.md` §6.5。

### 5.4 麦轮方向不对称 (2026-06-11)

- **现象**: 同档速度下, 前进后退比左右平移快, **纯物理原因** (麦轮橡胶辊轴向滑动摩擦 vs 纯滚动摩擦, 摩擦系数差5-10x), 代码侧未做不对称修正。
- **修正选项**: 加 `LATERAL_SCALE_VY` 系数, 在 `apply_mecanum_kinematics` 里把 `vy` 额外放大 1.10~1.50 补偿摩擦。详见 §5.0 第5 条及上下文对话。
- **状态 (2026-06-11)**: ✅ **已实施 — 方案B 6档-profile**, commit `2807897`。
  - motion_model.h 加 `MOTION_DIR_*` + `LATERAL_V_SCALE/A_SCALE` (默认 1.0 = 零行为变化)
  - motion_model.c 加 `g_profile_grid[3][2]` + `pick_profile_cfg_grid(bucket, direction)` 新 API + 老 API 保留 wrapper
  - 调用链: `solver 切 bucket/direction` → `move_to_position_internal` 取 `profile_cfg` 并生成 `MotionSCurvePlan` → `motion_s_curve_speed_limit` → `profile_state.profile_speed_limit` → `joystick_vel.vx/vy` 二次截幅 → 2ms ISR `apply_ramp` → 4 轮 RPM → PID → PWM
  - 行为保证: `LATERAL_*_SCALE = 1.0` 时横向 cfg = 纵向 cfg (数字一字不差), 编译后行为完全等价现状
  - 已知旁路: `move_omnidirectional / move_forward_backward / move_sideways / spin / move_arc` 5 个手动控制函数直接写 `joystick_vel`, 不经 profile 限速. 影响: 仅手动模式 (摇杆 / WiFi), 比赛求解器路径不受影响. 注释已在 motion_model.c:2672-2681 标记, 未来引入手动模式比赛时需手动接入.
  - 调参: 用户刷板改 `LATERAL_V_SCALE = 1.30` (推荐起步), agent 不动值.

详细进度见 `CHANGELOG.md` 顶部。

### 5.5 配套项目: `phone-debugger/` (手机端 WiFi 调试遥控 APP)

- **位置**:`./phone-debugger/`(原 `remote_wifi-0`,2026-07-01 改名 + 同期由独立 git 仓合并为同仓子项目)
- **仓库**:**同仓子项目** `./phone-debugger/`(2026-07-01 由独立 git 仓 `git subtree add` 合并进主仓,保留 2 个 commits: `1b1ed67` init + `c7913f4` parser 重构),Android Gradle 工程跟 C 固件在同仓,通过 `.gitignore` 隔离 `.gradle/` / `build/` / `local.properties` 等编译产物
- **角色**:手机通过 UDP 与车上 `Project/CODE/WIFI_SPI.c` 双向通信,提供虚拟 IPS 屏同步、虚拟摇杆、方向键、PID 实时下发、12×16 地图渲染、LogPage 速选按钮等功能
- **默认端口**:小车 6666,手机 8087(对应 `zf_device_wifi_spi.h:35-36`)
- **app_name**:"智能视觉SCD",versionName `4.0`,package `com.example.remote_wifi`
- **技术栈**:Kotlin 2.0.21 + Jetpack Compose (BOM 2024.09.00) + AGP 8.13.1,minSdk 24 / targetSdk 36
- **当前结构**:
  - `MainActivity.kt` 仍承载主要 Compose UI 与交互状态;协议解析已拆到 `WifiProtocolParser.kt`
  - `WifiProtocolParser.kt` 当前通过 sealed `CarEvent` 分派 `Ips/Map/Pos/Unknown`;`#REQ_ID#` 仍由 caller 单独处理
  - 新增车上→APP 协议时必须同时更新 parser case、`MainActivity` listener 分派和协议文档
  - `scannedDevices` 字段 + `mutableStateOf` 双状态,只 `mutableStateOf` 实际喂给 Compose
  - `calculateDirectionCommand` dead code 已删 (commit `c7913f4`)
- **AGENTS 规则**(给本仓 agent 看,改 phone-debugger 时遵守):
  - 改 phone-debugger 代码**会**影响本仓(已合并),commit 跟主仓一起走
  - 协议变更**必须**先在 `Project/CODE/WIFI_SPI.c` 同步,不能单边动
  - `local.properties` 含本机 SDK 路径,**不入 git**(已在 .gitignore)
  - agent 不修改 `MainActivity.kt`/`WifiProtocolParser.kt` 协议前缀 if/else 链 / parser dispatch 以外的"参数/系数" 类数值(同 §4 规则)
- **完整协议对接表**:见 `phone-debugger/README.md` §协议对接清单
- **开发工作流** (协议同步 / Git / Agent 协作规则 / 构建调试): 详见 §5.6

---

### 5.6 phone-debugger 开发工作流 (2026-07-01 合并后定稿)

#### 架构现状
同仓管双工程, `.gitignore` 隔离编译产物:

- **RT1064 C 固件**: `Project/CODE/` + `Libraries/` + `Project/MDK/` (Keil 编译烧板, 串口 COM8 调试)
- **Android APP**: `phone-debugger/` (Gradle 编译 APK, Android Studio Run 调试)
- **协议接口**: `Project/CODE/WIFI_SPI.c` (车上发) ↔ `phone-debugger/app/src/main/java/com/example/remote_wifi/WifiProtocolParser.kt` (APP 收)
- **隔离规则** (`.gitignore`): `phone-debugger/` 子目录下 `build/` `.gradle/` `local.properties` `.idea/` `.kotlin/` 不入仓

#### 日常开发 3 场景

**场景 A — 只改 APP**: Kotlin 代码 → Android Studio Run → APK 装手机 → `git add phone-debugger/ && commit`. 若动协议 → **必须**同步改 `WIFI_SPI.c`, 一起 commit.

**场景 B — 只改 C 固件**: C 代码 → Keil 编译 → 烧板 → 串口日志验证 → `git add Project/CODE/ && commit`. 若动协议 → **必须**同步改 `WifiProtocolParser.kt`, 一起 commit.

**场景 C — 协议双向同步** (最常见 / 最易翻车):
1. 先改 `WIFI_SPI.c` (发送方) → 烧板验证串口日志
2. 再改 `WifiProtocolParser.kt` (接收方) → APP 装包验证 LogPage
3. 两个文件 1 个 commit, 描述里说清协议变更前后对比
4. 协议字段在 `phone-debugger/README.md` §协议对接清单 + `Project/CODE/WIFI_SPI.c` 两边同步维护

#### Git 工作流
- **分支**: 默认 `main`, 功能开发 `feat/<name>` / `fix/<name>`, 完成后 fast-forward merge
- **commit 规范**: 沿用 conventional commits (`feat:` / `fix:` / `refactor:` / `chore:` / `docs:`)
- **原子性**: 1 commit = 1 逻辑改动; 协议变更 APP + C 必须 1 commit (强制 atomic)
- **不要混**: PID 调参 ≠ 代码重构 (即使都在 `Project/CODE/`)
- **大改动**: `CHANGELOG.md` 顶插 1 条 (Keep a Changelog 风格, 参考 `636dbd5`)
- **备份机制**: 重大合并 / 重构前 `git tag <anchor> HEAD` + `bundle` 到 `$env:TEMP` (参考 `pre-phone-debugger-merge`)

#### Agent 协作规则 (硬约束, §4 项目级扩展)

**agent 可以**: 写代码 / 加新函数 / 改架构 / 加 parser case / 加 UI / 删死代码 / 加结构性预编译总开关 / 写文档 / 排查解释.

**agent 不可以** (同 §4 "参数只能用户改", 项目级扩展):
- 直接改 `*_PCT` / `*_CORRECTION` / `*_DEC` / `MAX_*` / `POS_KP` / `POS_KD` / `KF_MIN_P` / 任何 f 系数 / 任何 1→0 翻转系数
- 改 PID 参数 (`g_speed_pid_params_dir` 等)
- 改颜色值 / 端口号 / 任何"调参"类
- 改 `LATERAL_V_SCALE` / `LATERAL_A_SCALE` 等 6 档 profile 系数
- 改 `MAX_ACC_LINEAR` (motion_model.h:96, 全局 ramp, 影响面比单点 PID 旋钮大 5-10x)

**结构性预编译总开关** (e.g. `PROTOCOL_DEBUG=0/1`, `FEATURE_ENABLED=0/1`): **可加** — 控制代码路径, 不是参数.

**协议变更**: 必须先改 `WIFI_SPI.c` 再改 `WifiProtocolParser.kt`, 1 个 commit. 反向 (先 APP 后 C) 禁止.

**build 配置**: `local.properties` (SDK 路径) 不入 git, 已 `.gitignore`.

**commit 4 项核对清单** (同 §4, 加新分支 / 新 case 时逐项打勾):
1. **决策块数值** — 新分支算的 d_X / d_Y / 中间变量跟老分支物理意义对得上
2. **helper 选档** — 调 profile / bucket / direction helper 时喂的输入跟文档一致
3. **global 残留** — 写新 global (g_xxx) 跨线程用时决策块读后清 0
4. **流程/结构 5 路对称** — 加新分支时所有分支走同一种结构, 不破控制流

#### 构建 / 部署 / 调试

**APP 构建**:
```bash
cd D:\Desktop\RTT1064V8\rt1064-sokoban-car\phone-debugger
./gradlew :app:assembleDebug    # 产物: app/build/outputs/apk/debug/app-debug.apk
./gradlew :app:assembleRelease
```

**真机调试**:
1. Android Studio 选真机 (开发者模式 + USB 调试)
2. Run → APK 装手机
3. 手机连小车 WiFi 热点 (白名单 `SEEK/WIFI` / MAC `10:91:a8:*`)
4. APP 自动扫描 + 选车 → 连接
5. LogPage 看 IPS 屏同步 + 协议字段

**协议字段双向对照**:
- **车上发**: 串口日志 (COM8) → `sdbg_log_protocol` 命令打印协议原文
- **APP 收**: LogPage Composable 直接看 `#IPS# / #MAP# / #CAR#` 解析结果
- 改协议时**两边同时看**, 漏改直接挂

#### 文档维护
| 文档 | 何时改 |
|---|---|
| `AGENTS.md §5.5 / §5.6` | 工作流变化 / 新增 agent 规则 |
| `phone-debugger/README.md` §协议对接清单 | 新增协议字段 / 构建步骤变化 |
| `CHANGELOG.md` | 顶插每条大改动 |
| `docs/competition-brief.md` | 比赛规则变化 |

#### 1 句话总原则
**改动有边界, 提交要原子, 协议同步必一起, 备份改前做.**

---

### 5.7 PWA 逐飞助手 WiFi 调参链路定论 (2026-07-05)

- **结论**: V1 逐飞助手全链路已由用户板上验证正常; V2 上位机/协议链路不稳定, 不再作为默认调参链路。
- **功能正常基线**: 标签 `baseline/pwa-v1-normal-2026-07-05` 对应 PWA 调参系统功能完全正常的已验证基线, 后续异常优先对照/回退该标签。
- **当前协议**: `Project/CODE/seekfree_assistant.c` 内部按 V1 帧格式工作:
  - 示波器: `AA | (0x10 | channel_num) | check_sum | length | float...`
  - 参数: `55 | 0x20 | channel | check_sum | float`
- **PWA 总开关唯一入口**: `Project/CODE/project_compile_switches.h` 中的 `PWA_ENABLED`。`PWA_ENABLED=0` 时 PWA 主实现、PIT 采样、PWA 线程、PWA 专用 WiFi-SPI 回调/诊断接口都从编译边界剔除; WiFi-SPI 回到原 UDP joystick/display_demo 行为。
- **PWA 主循环顺序**: 示波器 2ms 采样、默认 20ms 一帧发送; 参数轮询默认 20ms 一次, 轮询发生时先 `seekfree_assistant_debug_param_analysis()` 主动拉取参数, 再 `pwa_oscilloscope_send()` 发送示波器。
- **PWA 安全诊断**: shell 命令 `pwa_status` 可查看 PWA 线程阶段、心跳、参数更新计数、示波器发送尝试、ring sample/drop_old/empty/sanitize/used/max 和 WiFi-SPI PWA 短超时/忙跳过计数。
- **屏幕正式显示**: `Combo N: <主题>` + `ch1..ch7` 参数名和值; `OK/C/B/P`、`RAW` 只属于历史临时诊断显示, 当前不再显示。
- **PWA 示波器布局统一入口**: `PWA_OSC_LAYOUT_MODE` 可选 `DEFAULT / ANGLE_PID / SPEED_STEP_SUMMARY / SPEED_STEP_SINGLE`; 角度环布局发 `current_angle/AngleSetpoint/error/gyro_z/SysAnglePID_out/mode/flags`, 速度阶跃布局用于速度环 KEY4 one-shot 响应观察。`KEY_TURN_PID_DEBUG_ENABLED=1` 才让 KEY1 走 `solver_test_turn_angle_only` TURN-only 测试; 调 HOLD 航向保持时使用 `PID_TUNING_SELECTED_MODE=PID_TUNING_MODE_NONE`、`ENABLE_DEPART_DIR_KEYS=1`, KEY1/KEY3 选发车方向后按 KEY5 发车。
- **速度环阶跃调试**: `PID_TUNING_SELECTED_MODE=PID_TUNING_MODE_WHEEL_SPEED` 时可启用 `PID_TUNING_SPEED_STEP_TEST_ENABLED`; KEY4 空闲触发一次有限时长阶跃、运行中再次按 KEY4 立即归零取消、到时自动归零。阶跃方向匹配用户当前车体语义: KEY3=FWD, KEY1=BACK; 未按 KEY1/KEY3 时, SWITCH3=HIGH 按小车自身 LEFT 平移, SWITCH3=LOW 按小车自身 RIGHT 平移。PWA 汇总布局对 target/4轮 feedback 取绝对值便于宏观对比, 单轮布局保留实际带符号 target/feedback/error。KEY5 在 PID 独占调参中不启动发车, KEY2 始终保留涵道风扇 toggle, 不参与速度阶跃。
- **实际发车方向语义**: `ENABLE_DEPART_DIR_KEYS=1` 时, KEY1=BACK→`g_depart_direction=1`→全局 -Y→日志 UP; KEY3=FWD→`g_depart_direction=2`→全局 +Y→日志 DOWN。未按 KEY1/KEY3 时, SWITCH3=HIGH 表示左侧发车区, 小车向自身 LEFT/全局 RIGHT 移出; SWITCH3=LOW 表示右侧发车区, 小车向自身 RIGHT/全局 LEFT 移出。
- **PID 调参模式与 PWA**: `PWA_ENABLED=1` 时, PID 调参独占模式必须保留 WiFi/PWA 线程, 否则 PWA 示波器和 IPS 调参页都会消失; 只有 `PWA_ENABLED=0` 的旧 joystick 链路才在调参模式下关闭 WiFi。
- **位置环 / 角度环参数已接入 PWA**: combo 21 = `pKp/pKd/kdS/dbN/dbL/dbS`; combo 22 = KP taper `td1/td2/td3/kpS1/kpS2/kpS3`; combo 23 = KD taper `kdS1/kdS2/kdS3`; combo 24 = HOLD 航向保持角度环 `hKp/hKi/hKd/hMI/hMO/hDb`; combo 25 = TURN 转向角度环 `tKp/tKi/tKd/tMI/tMO/tDb`。taper 是**分段绝对倍率,不累乘**; 默认值等于当前 `POS_*` / `SysAngle*PID_*` 运行期初值, PWA 改 RAM 断电丢失。详见 `Project/CODE/parameter_wifi_adjustment_README.txt`。
- **角度环双模式参数已拆分**: TURN 模式用于旋转到指定角度, 保留角度误差 PID; HOLD 模式用于行进航向保持, 使用角度误差回正 + 陀螺仪实时角速度阻尼快速抑制扰动。`hKd` 在 HOLD 中以 `|hKd|` 作为陀螺角速度阻尼强度; `tKd` 在 TURN 中是角度误差差分 D。
- **排查备忘**: 若后续 V1 又异常, 先看 WiFi-SPI 下行诊断函数 (`wifi_spi_get_read_*` / `wifi_spi_get_last_*`), 不要直接回退到 V2。

---

## 6. 关键文档(按重要性)

1. [`docs/competition-brief.md`](docs/competition-brief.md) — **比赛说明**(必读)
2. [`docs/plans/2026-08-08-path-planning-next-ai-handoff.md`](docs/plans/2026-08-08-path-planning-next-ai-handoff.md) — **当前路径规划优化交接(必读)**
3. [`CHANGELOG.md`](CHANGELOG.md) — 重要里程碑
4. [`docs/rt1064-high-speed-memory.md`](docs/rt1064-high-speed-memory.md) — RT1064 高速内存说明
5. [`docs/plans/`](docs/plans/) — 历史方案/计划
6. [`docs/实验日志/`](docs/实验日志/) — 构建、烧录、串口与批量实验归档

---

## 7. 资料 / 链接(更新时点这几个)

- 比赛细则: https://blog.csdn.net/zhuoqingjoking97298/article/details/154697884
- 虚拟游戏系统: https://blog.csdn.net/zhuoqingjoking97298/article/details/156341754
- Q&A: https://zhuoqing.blog.csdn.net/article/details/157686751
- 数据集: 百度网盘 `1Ir2KopJUmcbrbpqg3ziFwg` 提取码 `jf8g`
- 推箱子地图格式: https://sokoban.cn/sokoplayer/SokoPlayer_HTML5.php
- 官方 QQ 群: 946236488
