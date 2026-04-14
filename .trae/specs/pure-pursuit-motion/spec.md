# Pure Pursuit Motion Spec

## Why
当前小车执行 `bfs_path` 时采用“逐点逼近（Point-to-Point）”策略，导致在网格节点间有轻微减速和停顿。为了实现完全丝滑的无缝曲线运动，需要引入纯跟踪算法（Pure Pursuit）。
为了保证系统稳定性并方便对比测试，该算法需作为可选特性实现，完全兼容并保留现有的运动控制逻辑。

## What Changes
- 在全局配置或运动控制上下文中引入 `motion_mode` 标志（例如 `MODE_P2P` 和 `MODE_PURE_PURSUIT`）。
- 新增轨迹平滑模块：对离散的网格路径点进行平滑插值（如贝塞尔曲线）。
- 新增代价膨胀（Costmap Inflation）处理：确保生成的平滑轨迹与障碍物保持安全距离。
- 新增 Pure Pursuit 控制器：基于平滑轨迹计算前瞻点（Look-ahead Point），并输出连续的线速度和角速度（对于麦克纳姆轮则为 $V_x$, $V_y$, $\omega$）。
- 改造路径执行主循环，使其根据 `motion_mode` 动态选择原有的 P2P 逻辑或新的 Pure Pursuit 逻辑。

## Impact
- Affected specs: 运动控制、路径规划执行。
- Affected code: `semantic_solver_port.cpp` (及相关路径执行代码)、底层运动控制库。

## ADDED Requirements
### Requirement: 纯跟踪运动模式 (Pure Pursuit)
系统应支持一种新的运动执行模式，使得小车可以平滑连续地追踪路径，无需在网格中心点停顿。

#### Scenario: 启用纯跟踪模式执行路径
- **WHEN** 系统配置 `motion_mode` 为 `MODE_PURE_PURSUIT` 并且获得了一条有效路径。
- **THEN** 系统应对路径进行膨胀和平滑处理，并在运动过程中动态计算前瞻点，连续输出速度控制指令，实现无缝曲线运动。

## MODIFIED Requirements
### Requirement: 路径执行模式的动态切换
现有的路径执行模块必须支持双模式。默认情况或未开启新模式时，必须回退到现有的“逐点逼近（P2P）”模式。
