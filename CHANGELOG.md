# Changelog

## 8a516af — 2026-06-01

### 状态
修复经典模式 1-step lookahead 选 box 顺序的 cost-model 偏差。两个独立修复:
1. **Phase 0 观察偏置** 从 `cost_now -= 3` 升到 `total -= 15` (`CLASSIC_PHASE0_TOTAL_BIAS`)。
   解决 cost_now=0 时偏置被 cap 失效、Phase 0 观察到的 box 不被优先推(map_7 表现)。
2. **复合推惩罚** `PLAN_COST_COMPOUND_PUSH_PENALTY=5`,`score_plan_actions` 显式惩罚"L 型
   /Z 型"复合推(中间穿插 MOVE 的多 PUSH 段),让 cost_now 更贴合"推一次到位优于绕路
   复合推"的人工直觉(map_2 表现)。

### 表现
- **map_7**:Phase 0 观察到的 (3,2) 左上 box 现在被强制优先推,不再被 (6,8) 左下"绕过去"
- **map_2**:第 3 轮 LA 由选 (9,10) 改为 (9,7),消除"绕一小圈先去推右下"的现象
- **map_3**:本 patch 不直接修(首轮 LA 仅 1 候选是 subtask 死锁检测问题,见已知问题区)
- 其它地图:cost 数值微调 ±5%,不影响推箱可行性

### 已知问题
- map_3 首轮候选被 subtask deadlock-prune 砍剩 1 个的根因,需后续单独查
- map_4(Bomb):不懂推动第二个炸弹为剩余推箱子任务创造路径,待修复
- map_3(`#if 1` 块):推箱顺序"不是最优解"——`8a516af` 已部分修复(下层 box 顺序),剩余
  问题在 subtask 阶段

### 相关 commit
- 8a516af fix(solver): 修复经典模式 1-step lookahead 推箱顺序非最优
- 3046fcf feat(solver): classic_try_buffer_unblock 兜底 caged box 链式锁死 + 启用经典地图
- 51d1d65 opt(semantic): A* best-g 重入队 + 语义闭包推断 + 运动参数整定

## 3046fcf — 2026-06-01

### 状态
解决意外出现的路径规划死锁问题(经典 + 语义模式的 caged box 链式锁死),`classic_try_buffer_unblock` 模式无关兜底上线。

### 表现
- Classic(无 bomb):表现良好,达到基本理想状态
- Semantic(无 bomb):表现良好,达到基本理想状态
- Bomb 元素地图:基本恢复到两天前原有水平,但仍未彻底完善

### 已知问题
- map_3(`#if 1` 块):推箱顺序有点奇怪,不是最优解,等用户后续修复
- map_4(Bomb):不懂推动第二个炸弹为剩余推箱子任务创造路径,待修复

### 相关 commit
- 3046fcf feat(solver): classic_try_buffer_unblock 兜底 caged box 链式锁死 + 启用经典地图
- 51d1d65 opt(semantic): A* best-g 重入队 + 语义闭包推断 + 运动参数整定
