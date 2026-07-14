# 四方向物理分轴剪切与涵道双参数组实现验证记录

日期：2026-07-14

## 1. 结论

旧 `BODY_STRAIGHT_*_BIAS_DEG` 没有按预期修正物理 LEFT，根因不是轴锁、HOLD 或 ABS，
而是正式位置链的平移命令使用 legacy 反号：

```text
physical_fwd  = -last_body_vx
physical_left = -last_body_vy
```

旧 selector 在恢复物理语义前读取 `last_body_vx/vy`，四个方向均会反选；旧旋转还会把
主方向乘 `cos(BIAS)`，所以 LEFT=`-30°` 主要表现为移动距离变短，而不是得到预期正交补偿。

本次采用已确认的方案 A：控制侧物理分轴剪切，编码器里程计侧只对该剪切做对应矩阵的
精确逆变换。现有 `BODY_*_CORRECTION` 的数值、选档和控制/里程计非对称行为全部保留。

在此基础上，四向 BIAS 现分为 NORMAL 与 DUCT 两组。控制拍只要存在真实平移请求，就按
`duct_fan_is_armed()` 选择当拍参数组，并把组标记和物理方向一起交给下一拍里程计；里程计
不重新查询涵道状态。两组 tangent 均在 PIT 启动前缓存，5ms 热路径不计算三角函数。

## 2. 权威坐标与方向

- Global `+X`：画面向右；Global `+Y`：画面向下。
- `current_angle=0`：物理 FWD 对应 Global `+Y`，物理 LEFT 对应 Global `+X`。
- `v_fwd>0` 前进，`v_fwd<0` 后退；`v_left>0` 左移，`v_left<0` 右移。
- 正偏置从物理 FWD 轴朝 LEFT 轴逆时针。

| 物理请求 | theta=0 全局方向 | choke point legacy | 正偏置叠加 | 零偏置四轮目标 LF/RF/LB/RB |
|---|---|---|---|---|
| FWD | `Y+` | `vx<0, vy=0` | LEFT | `+ - + -` |
| BACK | `Y-` | `vx>0, vy=0` | RIGHT | `- + - +` |
| LEFT | `X+` | `vx=0, vy<0` | BACK | `- - + +` |
| RIGHT | `X-` | `vx=0, vy>0` | FWD | `+ + - -` |

因此 LEFT 负偏置的明确物理效果是：实车向自身左侧移动时，保持 LEFT 主分量不变，额外
叠加 FWD。它正好用于抵消“LEFT 轨迹偏向车尾”的现象；当前 NORMAL/DUCT 两组 LEFT 初值
均为 `-2.6°`。

## 3. 控制与里程计模型

每个 5ms 控制拍先选参数组，再在剪切前按实际物理请求选方向参数：

```text
bank = DUCT   if duct_fan_is_armed()!=0
       NORMAL otherwise
```

```text
t_long = tan(FWD_BIAS)  if p_fwd > 0
         tan(BACK_BIAS) if p_fwd < 0
         0              if p_fwd = 0

t_lat  = tan(LEFT_BIAS)  if p_left > 0
         tan(RIGHT_BIAS) if p_left < 0
         0               if p_left = 0
```

控制剪切与逆变换：

```text
a_fwd  = p_fwd - t_lat*p_left
a_left = p_left + t_long*p_fwd

det    = 1 + t_long*t_lat
p_fwd  = (a_fwd + t_lat*a_left) / det
p_left = (a_left - t_long*a_fwd) / det
```

完整顺序固定为：

```text
控制：legacy -> physical -> shear -> legacy -> 原 BODY 除法 -> 麦轮轮目标
里程计：轮编码器 -> 原硬件符号恢复 -> 原 BODY 乘法 -> inverse shear -> PoseObserver
```

剪切矩阵对角线恒为 1，因此不主动缩短 `g_profile_grid` 管理的主方向分量。轮目标若被
`MAX_WHEEL_RPM` 截幅，未饱和线性模型的保证自然失效。斜向同时配置纵横 bias 时还必须
避免 `det` 接近 0；纯四方向标定每拍只有一个 tangent，`det=1`。

## 4. 本次刻意保留的 legacy 边界

现有 BODY helper 与调用顺序不改，所以零偏置纯轴请求仍保持如下历史选档：

| 物理方向 | 控制侧 legacy 选档 | 里程计侧物理选档 |
|---|---|---|
| FWD | BACK | FWD |
| BACK | FWD | BACK |
| LEFT | RIGHT | LEFT |
| RIGHT | LEFT | RIGHT |

这不是新剪切引入的行为。本次不改任何 BODY 系数，也不把它们对称化；待能重新完成四向
距离标定时，再单独迁移。`motion_speed_pid_dir_from_global_dxdy()` 和四向 PID 行同样保留
当前历史行为，且绝不作为新偏置逐拍 selector 的输入。

ABS、`current_angle`、`AngleSetpoint`、HOLD/TURN、`omega`、KEY4、四轮麦轮公式和
`speed_set()` 目标极性均不进入剪切。WiFi/手动 API 的输入语义和 producer 实现不改，
但其经过标准 5ms ramp 的输出会和正式任务一样进入下游剪切 choke point。

## 5. selection 一拍流水

PIT_CH0 实际顺序是：

```text
采样上一 5ms 编码器 -> 生成本拍轮目标并发布 pending
-> 当前编码器帧消费旧 odometry selection -> 晋升 pending 给下一帧
```

selection 使用一个自然对齐的 `volatile uint32_t`：bit0..3 是 FWD/BACK/LEFT/RIGHT，bit4
是 DUCT 参数组，`0` 只能表示 identity；仅带 bit4、互斥方向或未知位均判非法。这样方向与
bank 作为一个原子快照传递，避免两个 float 或 packed 结构撕裂。PWA 只复用纯计算 helper，
不发布 selection。位置动作退出时主线程额外重发当前 ramp 轮目标；偏置开启时用短临界区
保证轮目标和 pending selection 不被 PIT 从中间抢占。

当前 `mecanum_apply_wheel_speed_rpm()` 全仓无活调用者。其 identity 发布只是防御性清理；
未来若增加异步直接轮目标调用者，必须重新设计轮目标与 selection 的同序号提交，不能把
当前注释当成完整时序契约。

## 6. 当前配置

| 配置项 | 当前值 |
|---|---:|
| `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED` | `1` |
| `OMNI_DIRECTION_EXPERIMENT_ENABLED` | `1` |
| `DUCT_FAN_ENABLED` | `1` |
| NORMAL FWD / BACK / LEFT / RIGHT bias | `0 / 0 / -2.6 / -0.5 deg` |
| DUCT FWD / BACK / LEFT / RIGHT bias | `0 / 0 / -2.6 / -0.5 deg` |
| FWD / BACK / LEFT / RIGHT 实验距离 | `200 / 200 / 40 / 200 cm` |
| `START_ZONE_DISTANCE_CM_FIRST` | `35 cm` |
| `PID_TUNING_SELECTED_MODE` | `PID_TUNING_MODE_NONE` |

KEY5 标定入口：KEY1→BACK、KEY3→FWD；未按 KEY1/KEY3 时，SWITCH3 HIGH→LEFT、
SWITCH3 LOW→RIGHT。实验没有专用速度，完整复用正式 `g_profile_grid`。启动日志打印
`bias_bank=NORMAL/DUCT` 和该组对应方向的 `bias_x100`。

## 7. 构建与静态验证

| 状态 | Code / RO / RW / ZI | 结果 |
|---|---|---|
| 双关等价态 | `453284 / 48908 / 1100 / 2896820` | `0 Error, 0 Warning` |
| 默认 BODY=1 / OMNI=1 / DUCT=1 | `456692 / 48980 / 1100 / 2896820` | `0 Error, 0 Warning` |
| DUCT=0、其余默认 | `455092 / 48944 / 1076 / 2896844` | `0 Error, 0 Warning` |
| PWA=1、报警独占页=0、其余默认 | `468812 / 50976 / 1232 / 2896688` | `0 Error, 0 Warning` |

双关产物与 `709d343` 实现前归档逐字节相同：

- AXF SHA-256：`45E37693E407CD826D0F2C5A85E003E4F3DF21CCB6344B947582AF2530317A00`
- `motion_model.o` SHA-256：`A6519EDC757F8D1397B3AB87E7E83C5F261151FFF8CD16A696736E24036E2B2B`
- linker map SHA-256：`A60F2DFA8534EE9462DC3BC7D8DC82C9FB9731D186A56BE2E1ADF44D18E16646`

`DUCT_FAN_ENABLED=0` 时只编译 NORMAL tangent 缓存，新 BIAS 主链不引用 armed API；为解决
原工程 main.c 的 KEY2 无条件调用，涵道头文件关闭分支提供零功能内联 toggle/query。PWA=1
与 DUCT=0 的交叉组合不在本次构建矩阵内，既有 combo 20 仍只服务涵道编译开启配置。

项目四项核对：

- [x] 决策块数值：BACK/FWD/LEFT/RIGHT 仍为 `(-1,0)/(+1,0)/(0,+1)/(0,-1)`，距离与全局目标计算不变。
- [x] helper 选档：新 bias 只读剪切前的逐拍 physical 请求；bank 只按 armed 选择，不消费 PWM、编码器或段级方向符号。
- [x] global 残留：pending/odometry 初始化为 identity；当前帧逆变换后才晋升；实验方向 latch 仍读后清零，bank 日志状态仅为局部快照。
- [x] 流程结构：四向实验仍走统一决策、统一日志、正式连续位置目标和统一 cleanup；fallback 未新增旁路。

运行开销：默认 DUCT=1 的活跃平移控制拍只比单组版本多一次 `duct_fan_is_armed()`、一个
bank 位和一次缓存索引；两组 tangent 在启动时算完，热路径无三角函数。BODY BIAS 与 KEY5
实验双关时，AXF/object/map 已证明严格零开销。

`git diff --check` 通过；独立只读审查未发现阻塞回归。按项目规则未烧录、未运行车上脚本
或仿真。

## 8. 实板验证顺序

1. 保持 `PID_TUNING_SELECTED_MODE=NONE`，涵道关闭，确认日志为 `bias_bank=NORMAL`；四个入口分别按当前独立距离运行，记录主方向距离和正交偏移。
2. 只调整对应的普通 `BODY_STRAIGHT_*_BIAS_DEG`。例如 LEFT 轨迹偏车尾，应把 LEFT bias 调得更负，叠加更多 FWD。
3. 重新上电，在首次发车前按 KEY2 武装涵道并保持到任务结束；确认日志为 `bias_bank=DUCT`，再按同样顺序标定四个方向。
4. 涵道开启实验只调整 `DUCT_BODY_STRAIGHT_*_BIAS_DEG`，不要同时改普通组、距离、profile、PID 或 BODY correction。
5. 两组都需确认 `current_angle` 与 `AngleSetpoint` 基本稳定、车头不明显转动；观察整段轨迹，不只看终点。
6. 确认 bias 调整不再像旧旋转模型那样按 `cos` 缩短主方向；若仍缩短，先检查四轮目标是否触发饱和。
7. 观察末端位置环反向回拉：请求跨零后必须切换到相反方向 bias，并保持当拍 NORMAL/DUCT 组一致。
8. 标定完成后只关闭 `OMNI_DIRECTION_EXPERIMENT_ENABLED`、保留正式偏置，回归正常 KEY5 发车和 Classic/Semantic/Bomb。
