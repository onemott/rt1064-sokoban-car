# 四方向物理分轴剪切实现与验证记录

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

因此当前 LEFT=`-30°` 的明确物理效果是：实车向自身左侧移动时，保持 LEFT 主分量不变，
额外叠加 FWD。它正好用于抵消“LEFT 轨迹偏向车尾”的现象。

## 3. 控制与里程计模型

每个 5ms 控制拍在剪切前按实际物理请求选参数：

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

纵向与横向方向打包在一个自然对齐的 `volatile uint32_t` 中，避免两个 float 或 packed
结构撕裂。PWA 只复用纯计算 helper，不发布 selection。位置动作退出时主线程额外重发当前
ramp 轮目标；偏置开启时用短临界区保证轮目标和 pending selection 不被 PIT 从中间抢占。

当前 `mecanum_apply_wheel_speed_rpm()` 全仓无活调用者。其 identity 发布只是防御性清理；
未来若增加异步直接轮目标调用者，必须重新设计轮目标与 selection 的同序号提交，不能把
当前注释当成完整时序契约。

## 6. 当前配置

| 配置项 | 当前值 |
|---|---:|
| `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED` | `1` |
| `OMNI_DIRECTION_EXPERIMENT_ENABLED` | `1` |
| FWD / BACK / LEFT / RIGHT bias | `0 / 0 / -30 / 0 deg` |
| 四向实验距离 | `200 / 200 / 200 / 200 cm` |
| `START_ZONE_DISTANCE_CM_FIRST` | `35 cm` |
| `PID_TUNING_SELECTED_MODE` | `PID_TUNING_MODE_NONE` |

KEY5 标定入口：KEY1→BACK、KEY3→FWD；未按 KEY1/KEY3 时，SWITCH3 HIGH→LEFT、
SWITCH3 LOW→RIGHT。实验没有专用速度，完整复用正式 `g_profile_grid`。

## 7. 构建与静态验证

| 状态 | Code / RO / RW / ZI | 结果 |
|---|---|---|
| 双关等价态 | `453284 / 48908 / 1100 / 2896820` | `0 Error, 0 Warning` |
| 双开当前配置 | `456396 / 48936 / 1100 / 2896820` | `0 Error, 0 Warning` |
| 实验关、偏置开 | `455388 / 48908 / 1100 / 2896820` | `0 Error, 0 Warning` |
| PWA 开、报警独占页关、双开 | `468516 / 50940 / 1232 / 2896688` | `0 Error, 0 Warning` |

双关产物与 `b0014dc` 基线逐字节相同：

- AXF SHA-256：`A57991AEE3279406388812163A9FC96E2D33E4F895E199C8469E375EAF64DA3D`
- `motion_model.o` SHA-256：`5957049E949C01898801EAB67605AEBAF9CE27AFC824F5336C2E7568FDFD4359`
- linker map SHA-256：`A997919C4ECD295CEEB47FF50DD7A6BDE1333EBA41BC0F9CBBA24A8DCBC17350`

负向编译检查：

- 实验开、偏置关：命中 `OMNI_DIRECTION_EXPERIMENT requires BODY_STRAIGHT_BIAS_CORRECTION_ENABLED=1`。
- 偏置开、PID 轮速独占：命中 `body_straight_bias_requires_pid_tuning_mode_none` 负数组断言。

项目四项核对：

- [x] 决策块数值：四个物理方向、正偏置叠加方向、theta=0 全局映射逐项成立。
- [x] helper 选档：新 bias 只读剪切前的逐拍 physical 请求，不消费段级历史 helper。
- [x] global 残留：pending/odometry 初始化为 identity；当前帧逆变换后才晋升；实验方向 latch 仍读后清零。
- [x] 流程结构：四向实验仍走统一决策、正式连续位置目标、统一日志/清理；fallback 未新增旁路。

`git diff --check` 通过；三路独立只读审查未发现阻塞回归。按项目规则未烧录、未运行车上脚本
或仿真。

## 8. 实板验证顺序

1. 保持 `PID_TUNING_SELECTED_MODE=NONE`，先确认 `current_angle` 与 `AngleSetpoint` 基本稳定、车头不明显转动。
2. 四个入口分别跑完整 200cm，记录主方向实际距离与正交偏移；观察整段轨迹，不只看终点。
3. 调某方向 bias 时只判断该方向物理含义；例如 LEFT 轨迹偏车尾，应把 LEFT bias 调得更负，叠加更多 FWD。
4. 确认 bias 增大后主方向距离不再像旋转模型那样按 `cos` 缩短；若仍缩短，先检查轮速是否饱和。
5. 观察末端位置环反向回拉：请求跨零后必须切换到相反方向 bias，不沿用整段起始方向。
6. 标定完成后可只关闭 `OMNI_DIRECTION_EXPERIMENT_ENABLED`、保留正式偏置，回归正常 KEY5 发车和 Classic/Semantic/Bomb。
