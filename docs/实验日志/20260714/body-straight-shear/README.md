# 四方向物理分轴剪切与涵道双固件参数变体验证记录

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

在此基础上，四向 BIAS 分为 NORMAL 与 DUCT 两套源码参数，由刷入的固件在编译期固定。
每份固件只缓存 active 组四个 tangent，控制与里程计之间只传递逐拍物理方向，不携带参数
组标记，也不查询 `duct_fan_is_armed()`；5ms 热路径没有涵道参数组选档和三角函数开销。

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
叠加 FWD。它正好用于抵消“LEFT 轨迹偏向车尾”的现象；当前 NORMAL LEFT 为 `-2.6°`，
DUCT LEFT 为 `-2.9°`。

## 3. 控制与里程计模型

参数组只在编译时选择一次：

```text
MOTION_PARAMETER_VARIANT=NORMAL -> NORMAL 固件
MOTION_PARAMETER_VARIANT=DUCT   -> DUCT 固件
```

每个 5ms 控制拍只在剪切前按实际物理请求选择该固件内的方向参数：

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

selection 使用一个自然对齐的 `volatile uint32_t`：bit0..3 是 FWD/BACK/LEFT/RIGHT，`0`
只表示 identity；纵向/横向互斥方向或未知位均判非法。参数组已经固化进固件，不进入一拍
流水。PWA 只复用纯计算 helper，不发布 selection。位置动作退出时主线程额外重发当前
ramp 轮目标；偏置开启时用短临界区保证轮目标和 pending selection 不被 PIT 从中间抢占。

当前 `mecanum_apply_wheel_speed_rpm()` 全仓无活调用者。其 identity 发布只是防御性清理；
未来若增加异步直接轮目标调用者，必须重新设计轮目标与 selection 的同序号提交，不能把
当前注释当成完整时序契约。

## 6. 当前配置

| 配置项 | 当前值 |
|---|---:|
| `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED` | `1` |
| `OMNI_DIRECTION_EXPERIMENT_ENABLED` | `1` |
| `DUCT_FAN_ENABLED` | `1` |
| 默认 `MOTION_PARAMETER_VARIANT` | `NORMAL` |
| NORMAL FWD / BACK / LEFT / RIGHT bias | `0 / 0 / -2.6 / -0.5 deg` |
| DUCT FWD / BACK / LEFT / RIGHT bias | `0 / 0 / -2.9 / -1.30 deg` |
| FWD / BACK / LEFT / RIGHT 实验距离 | `200 / 200 / 200 / 200 cm` |
| `START_ZONE_DISTANCE_CM_FIRST` | `35 cm` |
| `PID_TUNING_SELECTED_MODE` | `PID_TUNING_MODE_NONE` |

KEY5 标定入口：KEY1→BACK、KEY3→FWD；未按 KEY1/KEY3 时，SWITCH3 HIGH→LEFT、
SWITCH3 LOW→RIGHT。实验没有专用速度，完整复用正式 `g_profile_grid`。启动日志打印
编译期 `variant=NORMAL/DUCT` 和该固件对应方向的 `bias_x100`；日志专用偏置读取与格式化
受 `RTT_LOG_ENABLED` 门控。

## 7. 构建与静态验证

| 目标 | 产物 | Code / RO / RW / ZI | 结果 |
|---|---|---|---|
| `nor_sdram_zf_dtcm_v6` | `Objects/RT106X.axf` | `456444 / 48936 / 1116 / 2896804` | `0 Error, 0 Warning` |
| `nor_sdram_zf_dtcm_v6_duct` | `Objects_DUCT/RT106X_DUCT.axf` | `456444 / 48936 / 1116 / 2896804` | `0 Error, 0 Warning` |

临时 `PWA_ENABLED=1 / IPS200PRO_ALARM_ONLY_ENABLED=0` 覆盖构建中，两目标同为
`468572 / 50944 / 1248 / 2896672`、`0 Error, 0 Warning`；随后恢复默认门控并重新完成上表构建。

两份最终 AXF SHA-256：

- NORMAL：`8D14747991AF5F9F0FF2B2D6CD2CDB0318D6A52EC013BBEFC38129DFAB27B3AD`
- DUCT：`F2BE35B422BEA67FE787384F4E0C07734AA64C4666A4B4047B4EE843D8BD68DE`

XML 解析确认两个 v6 target 均为 20 组、397 个文件；除 target 名称、输出目录/名称和 DUCT
新增 `MOTION_PARAMETER_VARIANT=1` 外，其余工程配置一致。默认目标名与原 `Objects/RT106X.axf`
路径保持不变，两个目标不复用 Objects/Listings。

linker map 与反汇编证明：Motion/Speed runtime bank 符号和切换 API 为零；Motion 热路径没有
`duct_fan_is_armed()` 引用；`s_body_straight_bias_tangent` 仅 32B，即四项缓存。两固件的
`apply_mecanum_kinematics`、`update_position`、`update_motion_ramp`、`PID_thread_entry_1`
代码分别为 `380/504/308/1196B`，反汇编逐字相同；差异只存在于编译期参数数据和产物元数据。
Motion 60 项、Speed 100 项的 NORMAL/DUCT 初值均逐项对齐 `6440874`，未调整任何数值。

项目四项核对：

- [x] 决策块数值：BACK/FWD/LEFT/RIGHT 仍为 `(-1,0)/(+1,0)/(0,+1)/(0,-1)`，距离与全局目标计算不变。
- [x] helper 选档：bias 只读剪切前的逐拍 physical 请求；固件变体不消费 armed、PWM、编码器或段级方向符号。
- [x] global 残留：pending/odometry 初始化为 identity；当前帧逆变换后才晋升；实验方向 latch 仍读后清零；runtime bank global 已删除。
- [x] 流程结构：四向实验仍走统一决策、统一日志、正式连续位置目标和统一 cleanup；fallback 未新增旁路。

运行开销：每份固件只含当前变体的一组 active 参数；活跃平移控制拍没有涵道状态读取、
bank 位、bank 指针、参数复制或二维缓存索引。KEY2 只保留既有风扇硬件启停与状态发布，
不会改变运动参数。BODY BIAS 自身必需的方向 selection 与正逆剪切结构保持不变。

`git diff --check` 通过；独立只读审查未发现阻塞回归。按项目规则未烧录、未运行车上脚本
或仿真。

## 8. 实板验证顺序

1. 构建并刷入 `nor_sdram_zf_dtcm_v6` 的 NORMAL 固件，保持涵道关闭，确认日志为 `variant=NORMAL`；四个入口分别按当前独立距离运行，记录主方向距离和正交偏移。
2. 只调整对应的普通 `BODY_STRAIGHT_*_BIAS_DEG`。例如 LEFT 轨迹偏车尾，应把 LEFT bias 调得更负，叠加更多 FWD。
3. 构建并刷入 `nor_sdram_zf_dtcm_v6_duct` 的 DUCT 固件；上电后、首次发车前按 KEY2 武装涵道并保持到任务结束，确认日志为 `variant=DUCT`，再按同样顺序标定四个方向。
4. 涵道开启实验只调整 `DUCT_BODY_STRAIGHT_*_BIAS_DEG`，不要同时改普通组、距离、profile、PID 或 BODY correction。
5. 两组都需确认 `current_angle` 与 `AngleSetpoint` 基本稳定、车头不明显转动；观察整段轨迹，不只看终点。
6. 确认 bias 调整不再像旧旋转模型那样按 `cos` 缩短主方向；若仍缩短，先检查四轮目标是否触发饱和。
7. 观察末端位置环反向回拉：请求跨零后必须切换到相反方向 bias；参数变体始终由当前固件固定。
8. 标定完成后只关闭 `OMNI_DIRECTION_EXPERIMENT_ENABLED`、保留正式偏置，回归正常 KEY5 发车和 Classic/Semantic/Bomb。
