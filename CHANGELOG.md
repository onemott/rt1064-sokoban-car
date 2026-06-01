# Changelog

## fix/return-zone-anchor — 2026-06-01

### 状态
修复返航锚点 anchor 与用户给定的 1-based 发车区中心不对齐,导致 LEFT 发车区返航 dock 目标在 X 方向偏右 1 格(20cm),进而影响"从左边发车区出发时第二次自动发车"的车位(小车实际不在真发车区,发车方向与位置失配)。

### 改动
1. **`RETURN_TARGET_RIGHT_ROW` 6 → 5**:RIGHT 锚点 row 偏 +1,导致 dock 1-based Y 偏 1 格(20cm,仅 row 方向偏差,不直接影响第二次发车的横移所以现场未观察到异常)。
2. **`RETURN_TARGET_LEFT_COL` 1 → 0**:LEFT 锚点 col 偏 +1,导致 dock 1-based X 偏 1 格(20cm),小车返航后位置在场地中偏右 1 格,第二次发车向右移出 30cm 后离真发车区 50cm,撞发车区外侧墙或在场地中迷路。
3. **注释更新**:
   - `serial_uart.c:2288` 注释"第二次发车用 25cm"改为 30cm(对齐 `serial_uart.h::START_ZONE_DISTANCE_CM_SECOND` 实际值)
   - `semantic_solver_port.h:63-66` `RETURN_TO_ORIGINAL_ZONE` 注释调换顺序(0=当前默认,在前),并补充"切到 1 时 `g_last_return_zone_is_right` 不会被更新"的警告
   - `semantic_solver_port.h:80-83` 锚点区添加"anchor + offset == 用户给的 1-based 中心减 1"的验证注释

### 表现
- 从 **RIGHT 发车区出发**:第二次发车行为基本不变(原 dock Y 偏差 20cm 不影响 X 横移,仅理论对齐)
- 从 **LEFT 发车区出发**:第二次发车时小车实际 X 坐标从 30cm(原 dock)变为 10cm(新 dock,真发车区中心),`move_left=0` 向右移出 30cm 后 X = 40cm,落在场地内侧正常推箱区
- `select_nearest_return_target` 中 LEFT 候选的虚拟 X 从 40cm 变为 20cm,跟 RIGHT 一致(均用 1-based 整数 × GRID_X_UNIT,距真发车区中心均差 10cm/0.5 格),"选最近发车区"决策的左右行为对称

### 验证建议
- **回归**:map_2/3/4 三个 baseline 跑通(原已通过)
- **新 case**:SWITCH3=LOW,从 LEFT 发车区出发跑一次关卡一 → 自动返航 → 关卡二,看 `[P3-RETURN] target selected zone=...` 日志的 zone 是否为 LEFT,dock 目标是否落到 (1-based 0.5, 6.5) 附近
- 视觉:屏幕上"二次发车(左区):向右平移"那行打印出现,且小车实际向右移出而非撞发车区墙

### 相关 commit
- 详见 `git log fix/return-zone-anchor`(本次为该分支 tip,subject:
  `fix(anchor): 对齐返航 dock 目标与真发车区中心,修复 LEFT 出发第二次发车位错`)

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
