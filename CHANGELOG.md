# Changelog

## second-departure-odom-reset — 2026-06-01

### 状态
省赛 5.3 流程"关卡一 → 自动回发车区 → 关卡二"的关键补丁: 二次发车前清零编码器累加器、reset KF/位姿观测器,使里程计状态与第一次发车时对齐;陀螺仪航向(`current_angle`) 保持不动,继承第一关完成后的值,不主动 turn 回第一次发车录制的 `g_start_zone_recorded_heading`。

### 改动
1. **`motion_model.c::reset_odometry_for_second_departure()` 新增**:
   - 关中断清零 6 个 `encoder_data1~6_position`(4 主驱动 + 2 从动)
   - `pose_observer_reset(current_position, current_angle)`(`POSE_OBSERVER_ENABLED` 守卫)
   - `simple_kf_init(&g_simple_kf, ...)` + `apply_follower_trust_override`
   - `s_follower5_last = s_follower6_last = 0`(从动轮基线,此时 encoder_data5/6_position 已是 0)
   - `current_angle_start_flag = 1`, `SysAnglePID_flag = 1`
   - **不动 `current_angle`**
2. **`motion_model.h`**:`extern` 声明 + 调用时机注释。
3. **`serial_uart.c::start_zone_handoff_prepare_for_restart()`**:`motion_cancel_clear()` 之后、`openmv_set_find_map_mode_startzone()` 之前调用新函数(在 `openmv_send_remap` / `openmv_request_map` 之前)。
4. **`semantic_solver_port.h` 新宏 `ENABLE_KEEP_HEADING_ON_SECOND_DEPARTURE 1`**:默认 1 = 继承航向;0 = 旧行为 turn 回录制航向。
5. **`semantic_solver_port.cpp:7498-7516`**:整个 turn 块用 `#if !ENABLE_KEEP_HEADING_ON_SECOND_DEPARTURE ... #else KEEP current_angle ... #endif` 包住,`imu_heading_default_set_deg` 保留在 `#endif` 之后无条件执行。

### 表现
- 二次发车起跑时: 编码器累加器 = 0, KF/观测器 P = 初值, 从动轮基线 = 0 → 与开机后第一次发车状态完全一致
- `current_angle` 不被强制 turn, 陀螺仪积分继续从"返航完成"的角度跑, 避免发车前原地转 360° 内任意角
- `current_position` 已经是 dock 网格中心(返航动作已设过去), 所以不需额外 ABS 同步
- **fallback 风险消除**: 即使 `start_zone_sync_pose_from_live_abs` 拿不到 fresh ABS(视觉掉链子), 编码器和 KF 状态都干净, 关卡二仍能正常起跑

### 验证建议
- **回归**: 从 RIGHT/LEFT 发车区各跑一次"关卡一 → 返航 → 二次发车", 看:
  - `[ODO-RESET] second departure: encoders=0, KF/observer reset, pos=(...) angle=... (KEPT)` 是否打印
  - `[P3-RETURN] second departure: KEEP current_angle=... (no turn to recorded heading)` 是否打印
  - 关卡二入 Phase 0 观察时, 小车是从 dock 网格中心(类似第一次发车时)开始
- **新 case**: 故意拔 OpenART 串口模拟"视觉 ABS 拿不到", 走 fallback 路径, 验证关卡二仍能正常起跑(只靠编码器/KF 的 reset)
- **陀螺仪航向继承**: 用 `pos_status` 命令在二次发车前后打 `current_angle`, 应一致(或仅差陀螺仪漂移值, 不应被强制 turn)

### 相关 commit
- 详见 `git log second-departure-odom-reset`(本次为该分支 tip, subject:
  `fix(odo): 二次发车前重置编码器/KF/观测器, 继承航向, 移除 fall-back 残留`)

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
