# Classic 8 箱通用路径排序优化验证

日期：2026-08-18

## 目标与边界

本轮针对 8 箱 Classic 的候选排序和有限前瞻，目标是在车辆总距离相同的情况下
自然收敛到转折更少、箱体推行更规整的路线，同时避免 map_40 或其他经典地图
路径发散。生产代码只使用当前地图、当前规划状态和通用几何规则，不读取地图名、
测试顺序、历史耗时或期望路径。

## 实现

- 新增 `ClassicCompletionRank`，统一联合精确搜索、有界前瞻、贪心完成候选、
  safe-prefix 和 fallback 的字典序：总车辆距离、车辆转折数、箱体路线惩罚、
  mixed score、稳定箱体/目标索引。
- `score_classic_box_route_penalty()` 只计算箱体几何惩罚；完整配对成本仍由
  `score_classic_box_route()` 返回“车辆距离 + 箱体惩罚”，因此 Hungarian 和
  bomb/delta 可行性判定保持原成本语义。
- progress-prefix 对每个非完成前缀 push 强制检查目标 Manhattan 距离严格下降，
  拒绝有限 horizon 下的越目标轴/先绕远误判。所有搜索深度、候选覆盖、死锁剪枝、
  动作内容和执行器控制流保持原结构。

## 主机验证

- 20 个 C++ 测试全部通过。
- `motion_s_curve_profile_test.c` 与 `motion_s_curve.c` 联编通过。
- `verify_classic_progress_prefix_source.ps1`、`verify_solver_robustness_source.ps1`、
  `verify_task_spanning_source.ps1` 及其余相关源码门禁均通过；`git diff --check`
  通过。

## ARM 构建与下载

- Target：`nor_sdram_zf_dtcm_v6`
- ARMCLANG V6.24：`0 Error(s), 0 Warning(s)`；镜像
  `Code=623004 RO-data=40388 RW-data=1632 ZI-data=14301412`。
- 下载日志确认：`Erase Done`、`Programming Done`、`Application running`、
  `Flash Load finished`。应用运行后的 `RDDI-DAP Error` 与项目既有成功判据一致，
  不影响本次写入完成。

## 串口回归

- 端口：COM12，115200 baud；模式：Classic；blast radius 1。
- 固定 registry index `4..18`，不重抽样、不改变执行预算；15/15 张图均输出
  `Solve ended. Complete: YES`，无 `resource exhausted`、失败或 replay 截断。

| index | map | Phase 2 ms | total ms | moves |
| ---: | --- | ---: | ---: | ---: |
| 4 | map_27 | 1828 | 1857 | 39 |
| 5 | map_30 | 4391 | 4420 | 44 |
| 6 | map_31 | 3738 | 3768 | 48 |
| 7 | map_32 | 1841 | 1870 | 48 |
| 8 | map_33 | 1634 | 1663 | 43 |
| 9 | map_34 | 2456 | 2486 | 42 |
| 10 | map_35 | 3235 | 3265 | 55 |
| 11 | map_36 | 2953 | 2982 | 41 |
| 12 | map_37 | 3564 | 3593 | 43 |
| 13 | map_38 | 3151 | 3181 | 35 |
| 14 | map_39 | 2901 | 2930 | 33 |
| 15 | map_40 | 2033 | 2062 | 36 |
| 16 | map_41 | 1069 | 1098 | 29 |
| 17 | map_42 | 2172 | 2203 | 45 |
| 18 | map_43 | 1300 | 1329 | 93 |
| **合计** | **15 张** | — | **38707** | — |

正式烧录后的重点复核仍为 `Complete: YES`：map_31 为 `48 moves / 3685 ms`，
map_40 为 `36 moves / 2008 ms`，map_43 为 `93 moves / 1302 ms`。

## Commit 前四项核对

- [x] 决策块数值：距离、转折、箱体惩罚分别保持车辆路径长度、方向变化次数、
  箱体几何事件的物理含义；没有运动 d_X/d_Y 或参数改动。
- [x] helper 选档正确：只调用当前 start/target 和当前状态的 Classic 路径 helper，
  未改运动 profile/direction helper。
- [x] global 残留：新增评分均为局部值或当前候选结构字段；cost-only 请求状态和
  cache hit 状态在调用后恢复，不跨轮次残留。
- [x] 流程/结构 5 路对称：联合搜索、progress-prefix、safe-prefix、fallback
  和 bomb/delta 检查沿原执行结构；新增排序不进入执行器或控制链。
