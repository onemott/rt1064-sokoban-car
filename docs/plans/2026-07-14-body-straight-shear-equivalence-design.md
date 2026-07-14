# 四方向直线偏置分轴剪切与等价整理设计

## 状态

Accepted。本文取代 `2026-07-14-four-direction-formal-motion-bias-design.md`
中“按主方向旋转控制向量”的实现部分；KEY5 四向距离实验继续沿用原设计。

## 目标

在不破坏当前正式任务实际正确行为的前提下，完成两件事：

1. 把正式位置环的 legacy 反号命令与物理车体 `FWD/LEFT` 语义明确隔离，避免方向选档再次读取错误符号。
2. 把四向直线偏置从会缩短主轴分量的二维旋转，改为保持主轴分量不变的分轴剪切；编码器里程计只对该剪切做对应的精确逆变换。

本次明确保留现有 `BODY_*_CORRECTION` 行为。它的控制侧选档、里程计侧选档和当前非对称关系均不修改；后续只有在能够重新做四方向距离标定时，才单独设计对称化迁移。

## 权威坐标约定

### 地图与全局物理坐标

- Solver `point.x` 是 row，向下为正；`point.y` 是 col，向右为正。
- `Global X+` 在画面中向右，对应 col 增加。
- `Global Y+` 在画面中向下，对应 row 增加。
- ABS 保持 `abs_col -> Global X`、`abs_row -> Global Y`，不经过本偏置模型。

### 物理车体坐标

- `v_fwd > 0`：实车沿车头方向前进。
- `v_fwd < 0`：实车向车尾后退。
- `v_left > 0`：实车向自身左侧平移。
- `v_left < 0`：实车向自身右侧平移。
- `current_angle = 0` 时，FWD 对应 `Global +Y`，LEFT 对应 `Global +X`。

物理车体到全局的唯一矩阵为：

```text
Global X = fwd * sin(theta) + left * cos(theta)
Global Y = fwd * cos(theta) - left * sin(theta)
```

### 偏置角正方向

从物理 FWD 轴朝 LEFT 轴逆时针为正：

```text
FWD  正偏置 -> 叠加 LEFT
LEFT 正偏置 -> 叠加 BACK
BACK 正偏置 -> 叠加 RIGHT
RIGHT正偏置 -> 叠加 FWD
```

偏置只修正平移轨迹，不修改 `omega`、`current_angle`、`AngleSetpoint`、HOLD 或 TURN。

## 已确认根因

正式位置环当前使用负号控制律：profile 方向是 `-err/dist`，位置 `POS_KP/POS_KD`
也按历史负号约定工作。因此正式位置链写入 `joystick_vel`、再经 5ms ramp 得到的
`last_body_vx/vy` 不是物理车体速度，而是其反号：

```text
physical_fwd  = -last_body_vx
physical_left = -last_body_vy
```

现有麦轮控制出口里的统一取负，正是把这组 legacy 命令恢复成实车正确方向。旧偏置 helper
却在该取负之前按 `last_body_vx/vy` 选档，所以四方向全部反选。例如物理 LEFT 主行程的
`last_body_vy < 0`，旧 selector 读取 RIGHT 偏置；LEFT 偏置只可能在末端反向回拉时误生效。

这不是轴锁、HOLD 或 ABS 冲突。KEY5 实验走 `move_to_position_continuous()`，当前
`STRICT_INNER_PD_ENABLED=0`，HOLD 只叠加 `omega`，ABS 也不持续重写该段平移命令。

## 等价原则

### 整理本身必须严格等价

当 `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED=0` 时：

- 正式四轮 Target、轮端方向、速度 PID 参数行、PWM 链和里程计输出必须与当前版本一致。
- `BODY_*_CORRECTION` 的数值、控制选档、里程计选档和运算顺序必须一致。
- `g_profile_grid`、位置 PD、ramp、HOLD、ABS、KEY4、WiFi/手动 API 和正式发车目标均不改变。
- 物理语义适配、剪切类型、状态和调用全部位于
  `#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED` 内；宏关闭的 `#else` 直接保留当前
  `vx=-vx/correction`、`vy=-vy/correction` 原语句和原顺序，不依赖优化器消除适配器。

### 唯一授权的行为变化

当偏置总开关开启且某个 `BIAS_DEG != 0` 时，只允许出现以下变化：

- 当前物理平移请求增加由该方向偏置产生的正交补偿。
- 主方向命令分量保持原值，不再乘 `cos(bias)` 而缩短。
- 里程计对同拍剪切做精确逆变换，避免把有意加入的执行器补偿误认为真实斜移。

## 架构：物理语义适配岛

不把整个 `joystick_vel/manual_vel/last_body_*` 链改成新语义。只有偏置宏开启时，
控制出口才建立一个短生命周期的物理向量：

```text
LegacyBodyCommand q=(vx,vy)
    -> PhysicalBodyVelocity p=(-q.vx,-q.vy)
    -> 分轴剪切 a=S(p)
    -> LegacyBodyCommand q_after=(-a.fwd,-a.left)
    -> 原 BODY 控制除法和硬件取负
    -> 原麦轮公式和 speed_set
```

偏置关闭时上述适配岛整体不参与编译，原控制语句保持不动。偏置开启时，原 BODY 控制逻辑仍在
原来的相对位置，继续按其收到的 legacy 分量选档。这样既能让偏置只读取物理方向，又不借机改变已经实车可用的 BODY 模型。

里程计侧保持现有硬件符号恢复和 BODY 乘法，只在它们之后增加剪切逆变换：

```text
四轮编码器
    -> 原 ISR 符号适配和麦轮反解
    -> 原 body=-inverse 硬件恢复
    -> 原 BODY 里程计乘法
    -> p_hat=S^-1(a_hat)
    -> PoseObserver / current_position
```

这里“精确逆”只指新剪切矩阵；不宣称修复或抵消现有 BODY 控制/里程计非对称性。

## 分轴剪切模型

每个 5ms 控制拍先根据剪切前的物理请求独立选择两轴参数：

```text
t_long = tan(FWD_BIAS)  if p_fwd > 0
         tan(BACK_BIAS) if p_fwd < 0
         0              if p_fwd = 0

t_lat  = tan(LEFT_BIAS)  if p_left > 0
         tan(RIGHT_BIAS) if p_left < 0
         0               if p_left = 0
```

控制剪切：

```text
a_fwd  = p_fwd  - t_lat  * p_left
a_left = p_left + t_long * p_fwd
```

矩阵形式：

```text
    [ 1       -t_lat ]
S = [                  ]
    [ t_long   1      ]
```

其对角线恒为 1，所以 `g_profile_grid` 产生的主方向速度不会被缩短。斜向请求同时使用纵向和横向两组偏置，不做主轴单选。

逆变换：

```text
det = 1 + t_long * t_lat

p_fwd  = (a_fwd  + t_lat  * a_left) / det
p_left = (a_left - t_long * a_fwd)  / det
```

四个正偏置的物理含义由公式直接保证。末端 PD 制动或过冲回拉使物理请求跨零后，下一拍会按新符号切换到相反方向的偏置，不继承整段起始方向。

## 参数缓存与一拍流水

- 四个 `tan(BIAS_DEG)` 只在初始化时计算一次，5ms 热路径不调用三角函数。
- 控制拍不发布两个易撕裂的 float，而是把“纵向方向 + 横向方向”编码进一个 32 位选择快照；ARM 上单次读写原子。
- `pending_selection` 表示本拍新轮目标使用的剪切；`odometry_selection` 表示当前编码器帧应逆变换的剪切。
- PIT_CH0 当前顺序是采样编码器、生成本拍新目标、消费刚采到的上一拍编码器。里程计先使用 `odometry_selection`，消费完成后再把 `pending_selection` 晋升给下一帧。
- 位置动作退出时主线程仍会调用一次 `update_motion_state()` 立即重发当前 ramp 轮目标；偏置开启时，这次“轮目标 + pending selection”发布使用短临界区，避免 PIT 在两者之间抢占。偏置关闭时保留原直接调用。
- `pwa_planner_lf_target_pulse_from_body()` 复用纯计算剪切 helper，但不得写方向流水。
- `mecanum_apply_wheel_speed_rpm()` 当前没有活调用者；保留其现有“发布 identity”防御动作，
  但不宣称它能为未来异步直接轮目标建立完整的编码器时序。若以后新增调用者，必须把轮目标与
  selection 做同序号提交后重新审查。KEY4 继续由现有 PID 独占编译约束隔离。

若某个 tangent 非有限，当前组合的 `det` 非有限/退化到浮点零附近，或剪切输出成为
NaN/Inf，控制拍整组使用 identity 并发布 identity，里程计因此仍与实际下发模型一致。
保护只在偏置总开关开启时编译。BIAS 是小角度执行器逆模型；实现不擅自增加可调角度上限，
斜向请求同时使用纵横偏置时，配置者还必须避免 `1 + t_long*t_lat` 接近零，否则即使矩阵
在数学上仍可逆，也会严重放大编码器噪声；纯 FWD/BACK/LEFT/RIGHT 标定的另一轴 tangent
为零，因此 `det=1`，不受该斜向条件影响。
但如果剪切后的四轮目标触发 `clamp_rpm()`，线性模型已被饱和破坏，此时不能承诺实车主轴
仍完全不缩短，也不能把饱和后的编码器响应视为严格矩阵往返。

## 明确不改

- 不修改任何现有 `*_CORRECTION`、PID、profile、FF、CC、MAX、deadband 或距离数值。
- 不修正、重映射或重命名 `g_speed_pid_direction` 及其四向参数行。
- 不修改带 `g_target_board_offset_deg` 的现有段级方向 helper；它的历史行为继续保留，且禁止被新逐拍偏置 selector 复用。
- 不修改 Solver row/col、ABS 协议、物理航向、虚拟板 180 度偏移、TURN/HOLD、麦轮四轮公式、`speed_set()` 极性、编码器 ISR 矩阵和 KEY4 已验证直写矩阵。
- 不修改 WiFi/手动 API 的输入语义和 producer 实现；偏置开启时，其标准 ramp 输出与正式链
  一样接受下游剪切，偏置关闭时行为与产物完全等价。过时注释只在与本次 choke point 直接相关时纠正。
- 保留现有编译约束：只要正式偏置或 KEY5 四向实验任一开启，
  `PID_TUNING_SELECTED_MODE` 都必须为 `PID_TUNING_MODE_NONE`。

## KEY5 四向实验

正式偏置和实验均继续要求 `PID_TUNING_SELECTED_MODE=PID_TUNING_MODE_NONE`；实验复用正式链：

- KEY1 后 KEY5：BACK。
- KEY3 后 KEY5：FWD。
- 未按 KEY1/KEY3，SWITCH3 HIGH 后 KEY5：LEFT。
- 未按 KEY1/KEY3，SWITCH3 LOW 后 KEY5：RIGHT。

四向速度只来自 `g_profile_grid`，实验仅保留四向 `DISTANCE_CM` 和正式四向 `BIAS_DEG`。
车身航向由 HOLD 保持，偏置不进入航向设定。`g_depart_direction` 仍原子读后清零，所有出口统一停止并恢复实验状态。

## 验证契约

### 静态与构建

1. 在实现前记录同一基线、双开关关闭状态的 ARMCLANG 全量构建和相关函数反汇编。
2. 实现后以同一双关闭配置重建，要求 0 errors / 0 warnings、Program Size 等价，并逐函数核对偏置关闭路径不引入状态、分支或额外运算。
3. 恢复用户最终配置：偏置开、实验开、LEFT=-30 度、四向距离 200cm、首次发车 35cm，执行最终全量构建。
4. 验证实验开但偏置关继续命中预期 `#error`。
5. `git diff --check`、符号扫描、初始化调用顺序和 PIT 一拍流水逐项通过。

### 数学与源级

- 零偏置下 `S=I`。
- FWD/BACK/LEFT/RIGHT 正偏置符号符合约定。
- 斜向时两轴偏置同时生效。
- 对所有有效 selection，源码代数满足 `S^-1(S(p))=p`。
- BODY helper 和现有系数调用点相对顺序不变。
- `omega`、ABS、HOLD 和方向参数行不进入剪切。

### 实板

Agent 不烧录、不运行车上脚本或仿真。用户刷入最终 AXF 后依次验证四方向：

- `current_angle/AngleSetpoint` 基本稳定，车头不明显转动。
- 主方向距离不因偏置增大而缩短。
- 正交漂移随对应 BIAS 调整方向发生可解释变化。
- 末端反向回拉使用相反方向偏置。
- 实验关闭、正式偏置保留时，Classic/Semantic/Bomb 和正常发车方向不回归。
