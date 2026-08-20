# Classic 墙体感知分配与逐箱路径审查

日期：2026-08-20

## 最终补充：炸弹边界按完整车辆总路程决策

本节覆盖下方墙体感知分配阶段的 index 6 路径与最终构建指标。旧逻辑在普通、blocker 和
staging 路线中会检查“车已站在另一箱推位，一步即可进入空目标”的机会，但炸弹路线没有。
加入同类检查后，当前网格却显示一个剩余箱到全部目标均为 INF：它必须先炸开计划墙，获得
右侧支撑位后才能推出。因此可行性必须包含计划爆炸产生的未来拓扑。

仅证明炸后仍可解依然不能决定是否打断原炸弹路线。最终比较从当前动作边界到全局完成的
两条完整车辆路线：

```text
baseline  = 原炸弹剩余路线 + 爆炸后全部箱任务的实际车辆格数
candidate = 立即 PUSH 1 格 + 重规划同一炸墙 + 爆炸后全部箱任务的实际车辆格数
```

只有 `candidate < baseline` 才执行机会 PUSH；相等、资源耗尽或任一分支不能物化到全部箱
完成都保持原计划。比较复用现有 exact/bounded 选择与真实 task-span 路线，PUSH 下界只作
剪枝/审查。原炸弹公共 MOVE 前缀按逐段 Manhattan 格数扣除，斜向 MOVE 不会按 Action 数
少算。生产代码只依赖当前地图、对象、玩家、炸弹和目标状态。

### 最终路径与耗时

- index 6：step 1 完成 `(5,11)->(5,12)`；全局 `113 -> 109` 格，45 moves，8/8 done。
- index 6 逐箱：反推 0、重复格 0、额外 PUSH 0、拆分同向 PUSH 0、延迟一步完成 0；
  canonical SHA-256=`1C97B2138C2CF1E321367D25670AEEB878D67AE415B86E40F505BFD426210D54`。
- 固定 Classic `0..12,24..28`：18/18 YES、active=0、replay violations=0；平均
  `1321.3ms`，最大 `2839ms`。单图冷启动 index 6 最终 `3185ms`，绝对低于 5 秒。
- 全 18 图路径审查汇总：直接反推 0、箱格回访 0、中断 PUSH run 0、延迟一步完成 0。
  唯一 static excess 仍为 index 25 的 2 格，动态必要性证明见下文。
- Semantic 13：`1889ms`；Bomb 13：`1406ms`；固定 Semantic 14：`1852ms`。
  三者均完成；前两者违规 0，index 14 保留既有 5 条 closure observation 标注且未重抽。

### 最终验证与固件

- 最终固定批次原始证据：`complete-cost-release-classic18/捕获汇总.json`；对应构建与下载
  日志为 `build-complete-cost-release.log`、`flash-complete-cost-release.log`。
- 21/21 host、121/121 Python、13 项求解器源码门禁、`git diff --check` 通过。
- ARMCLANG V6.24 `-r`：`Code=654420 RO-data=41740 RW-data=1632
  ZI-data=14448868`，0 error / 0 warning。
- AXF SHA-256：`F3F696ECE5B5D9C74AD2EDBF6B0D564E643112A40AD25E3EBCE8A9B653410081`。
- 下载：`Erase Done / Programming Done / Application running / Flash Load finished`；
  COM12/115200 最终 `sdbg_*` 回放通过。当前工程没有 `adbg` 命令。
- 全目录额外运行 `verify_s_curve_jerk_wiring.ps1` 时仍命中与本轮无关的旧 PWA 字面映射
  断言；本轮没有改运动参数或为旧测试改生产代码。

## 问题与根因

原问题有两层。第一层是历史 blocker staging 承诺了撞墙的下一推，已于 2026-08-19
修复。继续逐箱审查后，index 25 仍出现 `(7,6)->(4,6)->(4,11)->(10,11)`：实际
14 PUSH，墙体静态反向推箱下界 8，多出 6 PUSH。

GENERAL task-span 先用只看墙体的 relaxed Hungarian 分配箱和目标，再逐条物化真实
路线。旧代码只要这些 assigned 边里出现一条可追加路线，就停止扫描替代边。相邻箱占住
推位时，独立静态边仍可能“可执行”，但动态路线会绕区；因此旧逻辑既没有重新配对，也把
配对与当前执行顺序混在单边评分里。这会影响所有合法的箱堆/目标堆输入，不是某张地图特例。

## 通用修复

1. 对每个目标从目标向外做墙体静态反向推箱 BFS，要求箱前格和玩家支撑格都非墙。
2. 真实边的额外推步定义为 `actual PUSH cells - static reverse-push distance`；墙体必需
   绕行不会再被 Manhattan 单调性误罚。
3. GENERAL 第一遍只物化 relaxed assignment。任一 assigned 边不可执行或额外推步大于 0
   时，第二遍才扫描尚未尝试的完整候选。
4. 第二遍 Hungarian 严格先最小化总额外推步，再最小化总静态推距。单个 primary 单位
   通过 `rows * max_secondary + 1` 支配整个 assignment 的 secondary 总和，没有调权重。
5. 配对完成后才按真实 A* 的额外推步、PUSH 工作量、车辆距离、转折、route score 和稳定
   对象顺序选择下一任务。
6. 4 箱以上 bounded 深度仍为 3、宽度仍为 3。无炸弹的深度末端用静态 Hungarian 下界，
   根候选仍必须经过真实 A*。bounded memo 键包含活动箱、空目标、玩家位置和剩余深度。

生产代码没有读取地图名、registry index、固定坐标、动作序号、期望路径、哈希、历史耗时
或测试顺序。

## 定向逐箱审查

### index 2

- elapsed：定向 `1032ms`，固定批次 `930ms`。
- `(3,4)->(3,7)`：step 5 直接完成。
- `(4,4)->(8,4)->(8,10)`：10 PUSH，静态下界 10，额外 0；没有先推到上方或跨区回拉。
- 全图：反推 0、重复格 0、额外推步 0、延迟一步完成机会 0。

### index 25

- 原异常箱：14 PUSH / 静态下界 8 / 额外 6。
- 当前异常箱：`(7,6)->(5,6)->(5,8)->(6,8)->(6,10)`，7 PUSH / 静态下界 5 /
  额外 2；反推 0、重复格 0。
- 剩余 2 PUSH 是当前状态的动态必要下界。若先右推，玩家必须站在 `(7,5)`，该格被相邻
  活动箱占据；若先上推到 `(6,6)` 再右推，玩家必须站在 `(6,5)`，该格是墙。因此必须
  多上移一格，经第 5 行开口右移后再回第 6 行，至少比静态 5 推多“离开+返回”2 推；
  当前 7 推达到该动态下界。
- 整图由 108 格变为 110 格，但逐箱路线由额外 6 降为有证明的额外 2。这里没有以总路程
  更短替代逐箱质量判断。

### index 3

- elapsed：定向 `952ms`，固定批次 `826ms`。
- 全图反推 0、重复格 0、额外推步 0、延迟一步完成机会 0。

## 固定 Classic 18 图

证据：`lexicographic-classic18/捕获汇总.json`。

| index | elapsed ms | distance | active | replay violations | reversals | revisits | static excess |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 1366 | 117 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1141 | 124 | 0 | 0 | 0 | 0 | 0 |
| 2 | 930 | 128 | 0 | 0 | 0 | 0 | 0 |
| 3 | 826 | 132 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1101 | 129 | 0 | 0 | 0 | 0 | 0 |
| 5 | 2882 | 138 | 0 | 0 | 0 | 0 | 0 |
| 6 | 1400 | 113 | 0 | 0 | 0 | 0 | 0 |
| 7 | 1834 | 122 | 0 | 0 | 0 | 0 | 0 |
| 8 | 2314 | 87 | 0 | 0 | 0 | 0 | 0 |
| 9 | 1545 | 76 | 0 | 0 | 0 | 0 | 0 |
| 10 | 617 | 94 | 0 | 0 | 0 | 0 | 0 |
| 11 | 988 | 115 | 0 | 0 | 0 | 0 | 0 |
| 12 | 533 | 220 | 0 | 0 | 0 | 0 | 0 |
| 24 | 838 | 160 | 0 | 0 | 0 | 0 | 0 |
| 25 | 598 | 110 | 0 | 0 | 0 | 0 | 2* |
| 26 | 802 | 113 | 0 | 0 | 0 | 0 | 0 |
| 27 | 903 | 108 | 0 | 0 | 0 | 0 | 0 |
| 28 | 654 | 123 | 0 | 0 | 0 | 0 | 0 |

`*` index 25 的 2 格有上节动态必要性证明。18/18 均小于 3 秒，最大 2882ms；
没有用例超过 5 秒。所有捕获 `Solve ended`、活动箱清零、canonical replay 完整，且
`deferred_zero_approach_target_opportunities=0`。

## 跨模式与测试

- Semantic index 13：YES，`1933ms`，128 格，71 moves，违规 0。
- Bomb index 13：YES，`1444ms`，128 格，71 moves，违规 0。
- 固定随机 Semantic index 14：YES，`1933ms`，163 格，96 moves，canonical SHA-256
  `0EE8CEF9B5A96511C914FCE7F9431492E764B872128FB4EDEEF542D0A61B6585`。既有 closure
  同帧批量推断仍触发 5 条 observation 标注提示，路径与 2026-08-19 记录一致，未重抽。
- 21/21 独立 host C/C++ 策略测试通过；13/13 求解器源码不变量检查通过；
  `git diff --check` 通过。
- 全量 Python 源码/回放套件 121/121 通过。旧断言已改为检查当前结构化代价、统一炸弹
  依赖 helper、`SimpleVector` 真实定义文件和参数表结构，不再锁定旧函数排版或历史 DUCT
  数值；没有为测试修改生产评分、路径或运动参数。

## 构建与下载

- SDBG 增量构建：ARMCLANG V6.24，`Code=648156`，0 error / 0 warning。
- SDBG AXF SHA-256：
  `E7B7D93A669CFD3927C580B12A4A524640A7624C183BB3D186801F472E703A4C`。
- 下载日志包含 `Erase Done`、`Programming Done`、`Application running`；其后的
  `RDDI-DAP Error` 结合 COM12 全量 SDBG 成功响应判定为探针退出提示。
- 正式 release 全量构建：ARMCLANG V6.24，`Code=648156 RO-data=41652
  RW-data=1632 ZI-data=14448868`，耗时 `00:01:38`，0 error / 0 warning。
- 正式 AXF SHA-256：
  `E7B7D93A669CFD3927C580B12A4A524640A7624C183BB3D186801F472E703A4C`。
  与完成全量 SDBG 回放验证的求解核心镜像哈希一致。
- 正式下载日志包含 `Erase Done`、`Programming Done`、`Application running` 和
  `Flash Load finished`；其后的 `RDDI-DAP Error` 出现在应用启动后。COM12/115200
  启动横幅为 RT-Thread 4.0.3 build Aug 20 2026，`list_thread` 正常返回，`tshell`
  运行，主线程及视觉/显示线程状态正常。

## 已撤销实验

仅在 bounded 根前三候选已有额外 PUSH 时，再探测最多三条 assigned 边。板端 index 25
仍为同一 canonical SHA、110 格、额外 2，证明该额外前沿没有作用；代码已撤销，避免增加
无收益搜索。

## 四项核对

- [x] 决策块数值：PUSH 数、墙体静态下界和数学字典序量纲一致。
- [x] helper 选档：不涉及运动 profile、bucket 或方向 helper。
- [x] global 残留：新增状态全是函数局部矩阵/memo，无跨图决策残留。
- [x] 流程对称：Classic/Semantic/Bomb 仍进入统一 step-by-step 执行器；事务、动作类型、
  Bomb 和失败收口未被绕过。
