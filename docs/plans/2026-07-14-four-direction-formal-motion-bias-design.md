# 四方向正式运动直线偏置标定设计

> **已被取代：** 本文中的“按主方向旋转控制向量”方案已由
> [`2026-07-14-body-straight-shear-equivalence-design.md`](2026-07-14-body-straight-shear-equivalence-design.md)
> 的“物理方向逐拍分轴剪切 + 对应矩阵精确逆变换”取代。KEY5 四向距离实验、正式链复用和
> 编译开关关系仍保留；实现与验证请以后者为准。

## 需求摘要

四方向实验不再是独立的定时速度旁路，而是正式任务运动层的标定入口。KEY1/KEY3/
SWITCH3 仍选择车体 BACK/FWD/LEFT/RIGHT，KEY5 按各方向独立距离生成连续坐标目标，
随后复用正式位置闭环、bucket/profile、四向速度 PID、5ms ramp、麦轮运动学、
PoseObserver 和 HOLD 航向环。标定得到的四向偏置角必须继续作用于 Classic、Semantic、
Bomb 的正式移动，而实验关闭后 KEY5 恢复原发车行为。

非功能约束：两个总开关全关时行为和二进制尺寸必须与当前提交一致；偏置不改变
`omega`、`AngleSetpoint`、PID/profile/`BODY_*_CORRECTION` 数值；不开车上脚本或仿真；
最终由用户实车观察路径直线度并手调四个角度。

## ADR-001：实验改走连续坐标正式位置闭环

### 状态

Accepted

### 决策

删除实验专用 `SPEED` 与 `DURATION_MS`。新增四个 `DISTANCE_CM`，把选定车体方向和
当前物理航向转换为全局连续坐标增量，再按正式 MOVE 规则准备 NORMAL/SHORT bucket
及 `g_speed_pid_direction`，调用 `move_to_position_continuous()`。速度完全来自
`g_profile_grid`，到位条件、PD、HOLD、ramp 和取消/超时也完全复用正式实现。

### 取舍

这使实验路径能代表任务运动，代价是不能再单独指定实验速度。若实验另加速度上限，
测到的直线度可能只对该旁路速度成立，不能可靠迁移到正式任务，因此不保留。

## ADR-002：偏置在控制/里程计 choke point 做对称二维变换

### 状态

Accepted

### 决策

新增独立 `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED`。开启后，控制侧在
`apply_mecanum_kinematics()` 进入现有四向标量除法前，按车体主方向选择
FWD/BACK/LEFT/RIGHT 偏置并旋转 `(vx, vy)`；里程计侧在 `update_position()` 完成
现有标量乘法后，用同一方向偏置做逆旋转。角度环产生的 `omega` 原样通过。

采用方案 A：所有经过标准 `manual_vel/joystick_vel → 5ms ramp →
apply_mecanum_kinematics()` 的路径都使用这套模型，包括 Classic/Semantic/Bomb、发车、
连续坐标移动、手动运动 API 和 WiFi 摇杆。`mecanum_apply_wheel_speed_rpm()`、KEY4
速度阶跃等直接写四轮目标的诊断旁路不经过车体运动学，因此明确不应用角偏置。
`pwa_planner_lf_target_pulse_from_body()` 是标准控制链的诊断镜像，也要调用同一控制旋转
helper，避免 PWA 目标轮速仍按未校正方向显示。

正角沿用 `move_omnidirectional()` 语义：从车体前轴向左轴逆时针为正。因此 FWD
正偏置向左，BACK 正偏置向右，LEFT 正偏置向后，RIGHT 正偏置向前。四个偏置是小角度
执行器逆模型，不是航向设定值。

### 取舍

只在位置控制器旋转命令会让编码器/PoseObserver 把校正后的斜向轮速误解为真实斜移；
直接改四轮 PID 又会与现有四向 PID、涵道档和 `BODY_*` 标量耦合。控制旋转+里程计逆旋转
与当前“控制除法、里程计乘法”模型对称，且覆盖正式任务、发车和所有走标准麦轮运动学的
路径；直接写四轮 RPM 的调试旁路不受影响。

四向选择沿用现有速度 PID 的主轴规则：`|v_fwd| >= |v_left|` 选择 FWD/BACK，否则选择
LEFT/RIGHT，纵横相等时优先纵向。控制侧在旋转前只判定一次，任意斜向摇杆输入按其主轴
使用最近的一组四向标定。里程计不能对旋转后的向量重新判定，否则接近 45° 时可能跨档、
破坏正逆变换；它必须消费控制侧实际使用的同一个方向档。

当前 PIT_CH0 的顺序是：采集编码器 → 生成并下发本拍新轮目标 → 用刚采集的上一拍编码器
调用 `update_position()`。因此宏开启时维护 `pending_direction` 与 `odometry_direction`：
控制旋转后只写 pending；里程计先用 odometry 做逆旋转，再把 pending 提升为下一拍 odometry。
启动和零平移均为 NONE。这个一拍流水与编码器帧时序对齐，也保证斜向输入两侧使用同一偏置。
直接 RPM API 把 pending 标为 NONE；偏置校正与 PID 独占调参模式禁止同时编译，避免 KEY4
在标准运动学之后覆盖四轮目标却留下错误方向元数据。

方向流水描述的是目标运动模型，不可能消除电机/轮速在换向瞬间的动态滞后；因此严格保证是
稳态四向及同一方向档内的正逆对称，切段瞬态仍由现有 ramp、速度 PID 和位置闭环吸收。
`update_motion_state()` 可能从主线程额外调用一次标准运动学，它只更新 pending，不得晋升
odometry direction；晋升唯一发生在 5ms `update_position()` 消费完上一编码器帧之后。
当前 `mecanum_apply_wheel_speed_rpm()` 没有活调用者，未来若新增异步直接 RPM 生产者，必须
重新审查其方向元数据时序，不能默认继承本方案。

四组正余弦只在偏置总开关开启时、`pit_init()` 前初始化一次，5ms 热路径不重复计算三角
函数。两个总开关全关时缓存、方向流水状态、helper 和调用均不编译。

## ADR-003：实验入口与正式校正使用两个独立总开关

### 状态

Accepted

### 决策

`OMNI_DIRECTION_EXPERIMENT_ENABLED` 只控制 KEY5 标定入口；
`BODY_STRAIGHT_BIAS_CORRECTION_ENABLED` 只控制正式运动层的四向偏置。标定时两者均开，
比赛时关闭实验入口、保留正式校正。四个 `BODY_STRAIGHT_*_BIAS_DEG` 是唯一角度调参面。

实验必须运行在 `PID_TUNING_MODE_NONE`：独占 PID 调参模式会跳过正式串口/任务初始化并
截获 KEY5，强行兼容反而不能代表任务链。编译期给出明确错误，避免刷入“按键无反应”的
含糊配置。正式偏置校正也要求 NONE，因为 PID 独占模式在标准麦轮目标下发后会直接覆盖
四轮目标，无法继续满足控制/里程计使用同一方向模型的前提。

实验开关依赖正式偏置开关：不允许“实验开、校正关”，避免跑出看似正式、实际完全未消费
`BIAS_DEG` 的无效标定。有效状态只有：双关（原行为）、双开（标定）、实验关/校正开（任务）。

## 数据流与失效处理

1. KEY5 原子消费 `g_depart_direction`；未选择时读取一次 SWITCH3。
2. 从 `motion_pose_get()` 快照起点和 `current_angle`，把车体方向距离变换到全局目标。
3. 准备正式 MOVE 桶和四向速度 PID，锁存当前航向，执行连续坐标位置闭环。
4. 无有效 pose、距离非正或移动未到达时统一停止并返回失败蜂鸣；所有出口恢复
   NORMAL/FORWARD 和 segment preview。
5. 正式控制每个 5ms 周期按当前 `last_body_vx/vy` 主轴选择偏置并发布 pending direction；
   零平移发布 NONE，`omega` 不参与方向判定、不经过二维旋转。
6. 编码器里程计在现有标量校正后按上一拍 odometry direction 做逆旋转，再进入
   PoseObserver，最后把 pending 提升为下一拍 odometry；PWA 计划轮速镜像只复用纯控制
   旋转，不写方向流水状态。
7. 直接 RPM API 发布 NONE；偏置总开关关闭时，缓存、方向流水、辅助函数和调用均被
   预处理剔除。

## 验证

- 代码改动前已对 `d729b09` ARMCLANG V6.24 全量 Rebuild，基线为
  `Code=453284, RO=48908, RW=1100, ZI=2896820`、`0 Error(s), 0 Warning(s)`。
- 静态核对四向旋转符号、控制/里程计逆变换、一拍方向流水、PWA 镜像、直接 RPM NONE、
  latch 读后清零和四分支结构对称；用四个基准向量、近 45° 斜向量及一组非零测试角验证
  相同 direction 下 `inverse(forward(v)) == v`。
- ARMCLANG 全量构建：双关、实验开+校正开、实验关+校正开三种状态均 0 错误。
- 双关状态与当前 `d729b09` 基线 `Program Size` 完全一致，证明关闭态无运行时开销。
- 用户实板依次跑四方向，观察整段轨迹而非只看终点，按方向调整角度；完成后关闭实验入口，
  用正式任务回归 map_2/3/4，并覆盖 Classic/Semantic/Bomb。
