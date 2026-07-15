# 车体方向航向不变性与 Correction 物理选档验证记录

日期：2026-07-15

## 1. 目标与边界

本次分两批修复：

1. raw `current_angle` 继续连续积分，二维坐标变换统一使用 canonical frame heading；
   OMNI 四向实验继续复用 `move_to_position_continuous()`，但使用同一位姿/航向快照并显式
   管理 HOLD、轮速 PID 和实验结束状态。
2. BODY correction 从控制侧 legacy 反号选档迁移为真实物理 FWD/BACK/LEFT/RIGHT 选档，
   并用一拍 selection 流水让控制除法与里程计乘法消费同一物理方向。

不修改任何 correction、bias、PID、profile、FF/CC、MAX、deadband、距离或涵道 PWM 数值。
默认实板仍刷 `nor_sdram_zf_dtcm_v6_duct`，参数变体由编译器
`MOTION_PARAMETER_VARIANT=1` 固定，KEY2 只控制涵道硬件。

两个结构开关：

```c
MOTION_HEADING_FRAME_FIX_ENABLED
BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED
```

两个开关均为 0 时，现有 body/global 调用、BODY correction 语句、状态和调用顺序必须
保留；OFF 等价依靠预处理边界，不依赖优化器删除新结构。

## 2. 未修改 DUCT 基线

基线 commit：`abddb62c76bbba8205e41e7beb453fedbacf835a`

目标：`nor_sdram_zf_dtcm_v6_duct`

```text
Program Size: Code=456444 RO-data=48936 RW-data=1116 ZI-data=2896804
0 Error(s), 0 Warning(s)
Build Time Elapsed: 00:00:06
```

归档目录：`%TEMP%\body-heading-baseline-abddb62`

| 文件 | SHA-256 |
|---|---|
| `RT106X_DUCT.axf` | `F2BE35B422BEA67FE787384F4E0C07734AA64C4666A4B4047B4EE843D8BD68DE` |
| `motion_model.o` | `F3F79B030088CE11DDD029D776D6A1D99C55CE5F4FD19A51024BCBA2E3F1DC7A` |
| `speed_control.o` | `DA3541287C7DD97596137045EC988C4D2BDD9C62060CFF6EFC00DE78FC057223` |
| `RT106X_DUCT.map` | `820ED583B82F06C71659ADF42D9BBD8E1A26EBA6C5C03A4E628251D37D571D37` |

基线宏真值：

```text
IMU_GYRO_SOURCE=IMU2_ONLY
BODY_STRAIGHT_BIAS_CORRECTION_ENABLED=1
OMNI_DIRECTION_EXPERIMENT_ENABLED=1
DUCT target MOTION_PARAMETER_VARIANT=1
```

## 3. 根因与两批修复

### 3.1 航向与 OMNI 生命周期

冲突不是四个参数宏读取了 `current_angle`，而是宏生效前的命令链存在三组不一致状态：

1. OMNI 曾直接用 raw `current_angle` 手写三角函数生成世界目标，而位置环反投影使用
   `pose->theta_deg`；raw 越过有效三角近似域后，body-to-world 与 world-to-body 不再互逆。
2. OMNI 固件曾等首次 KEY5 才打开 `current_angle_start_flag`，所以首次按键前手动旋转 180 deg
   没有进入 raw 航向；动作结束又保留 HOLD，使下一次手动旋转可能被旧 setpoint 抵抗。
3. HOLD 航向位置式 PID（`PID_Positional_t`）与四轮 incremental PID 保留上次方向的内部
   历史，同一物理方向在不同实验顺序下不一定从相同初态起步。

修复后 raw 航向仍连续积分，不做全局 wrap；受本问题影响的 OMNI body-to-world、正式
world-to-body、solver 方向投影三处入口统一消费 canonical frame heading。IMU source ready
后、全局 IRQ 开启前即武装积分。每次 OMNI 使用一次原子快照同时确定世界目标和 HOLD
setpoint；四轮静止才允许按本次方向重置速度 PID，cleanup 只释放本次真正开启的 HOLD，保持
航向积分继续记录手动旋转。

### 3.2 Correction 物理选档

标准麦轮链的 ramp 输入是 legacy 分量，真实物理平移为：

```text
physical.fwd  = -legacy.vx
physical.left = -legacy.vy
```

旧控制语句在统一反号前把 legacy 分量传给 correction selector，而里程计已经按 physical
编码器分量选档，形成下表冲突：

| 真实车体动作 | 旧控制主轴档 | 新控制/里程计主轴档 | 物理条件 |
|---|---|---|---|
| FWD | BACK | FWD | `physical.fwd > 0` |
| BACK | FWD | BACK | `physical.fwd < 0` |
| LEFT | RIGHT | LEFT | `physical.left > 0` |
| RIGHT | LEFT | RIGHT | `physical.left < 0` |

上表只列主轴档，忽略 straight-bias 产生的正交分量。默认 `bias=1` 时，LEFT 的旧实际组合是
`BACK+RIGHT`、新组合是 `FWD+LEFT`；RIGHT 的旧实际组合是 `FWD+LEFT`、新组合是
`BACK+RIGHT`。FWD/BACK 的当前 bias 都是 0，因此仍分别只有表中的单轴档。

新控制顺序固定为：

```text
legacy -> physical -> optional bias shear
       -> post-shear physical correction selection
       -> divide correction -> wheel target
```

编码器顺序固定为：

```text
wheel inverse -> hardware sign restore
              -> multiply previous correction selection
              -> inverse shear -> PoseObserver
```

因此 correction 不再读取世界方向或 `current_angle`。0 deg 与 180 deg 下，只要动作仍是小车
自身同一 FWD/BACK/LEFT/RIGHT，selection 和四轮稳态目标就应一致；只有世界目标向量旋转。

## 4. DUCT 参数与预期变化

本次未修改下列 live 值：

```text
DUCT_BODY_FWD_CORRECTION   = 0.95127516
DUCT_BODY_BACK_CORRECTION  = 0.9545421875
DUCT_BODY_LEFT_CORRECTION  = 0.82004956
DUCT_BODY_RIGHT_CORRECTION = 0.7977879

DUCT_BODY_STRAIGHT_FWD_BIAS_DEG   = 0.0
DUCT_BODY_STRAIGHT_BACK_BIAS_DEG  = 0.0
DUCT_BODY_STRAIGHT_LEFT_BIAS_DEG  = -2.9
DUCT_BODY_STRAIGHT_RIGHT_BIAS_DEG = -1.30
```

只在 `bias=0`、HOLD `omega=0`、未饱和的纯主轴条件下，纠正旧反向选档后 correction 命令
分量（也就是该限定下的四轮平移目标幅值）预期变化为：

| 物理方向 | 新/旧目标幅值 | 变化 |
|---|---:|---:|
| FWD | `BACK_CORR / FWD_CORR` | `+0.343%` |
| BACK | `FWD_CORR / BACK_CORR` | `-0.342%` |
| LEFT | `RIGHT_CORR / LEFT_CORR` | `-2.715%` |
| RIGHT | `LEFT_CORR / RIGHT_CORR` | `+2.790%` |

这是本次修复有意产生的差异，不是调参。bias 开启时 LEFT/RIGHT 还会产生 post-shear 正交
分量：LEFT 选择 `FWD+LEFT`，RIGHT 选择 `BACK+RIGHT`；对应两轴各用同名 correction。

## 5. 构建矩阵

全部使用 Keil ARMCLANG V6.24 全量 Rebuild，均为 `0 Error(s), 0 Warning(s)`。覆盖下表与
未修改基线的原始日志已归档到 [`build-logs/`](build-logs/README.md)；本页同时保留 Program
Size、构建结论和产物 SHA-256：

| 目标/临时组合 | Code | RO | RW | ZI |
|---|---:|---:|---:|---:|
| Task 2 frame fix, DUCT | 459380 | 48936 | 1116 | 2896804 |
| Task 3 OMNI transaction, DUCT | 460436 | 48952 | 1116 | 2896804 |
| 最终 DUCT, IMU2-only, OMNI=1, bias=1, correction=1 | 460764 | 48952 | 1116 | 2896804 |
| NORMAL, IMU2-only | 460764 | 48952 | 1116 | 2896804 |
| DUCT, IMU1-only | 460444 | 48816 | 1116 | 2896804 |
| DUCT, FUSION | 462884 | 48952 | 1116 | 2896804 |
| DUCT, OMNI=0, bias=1, correction=1 | 457324 | 48908 | 1116 | 2896804 |
| DUCT, OMNI=0, bias=0, correction=1 | 455548 | 48908 | 1116 | 2896804 |
| DUCT, OMNI=1, bias=1, correction=0 | 460436 | 48952 | 1116 | 2896804 |
| DUCT, heading=0, correction=0 | 456444 | 48936 | 1116 | 2896804 |

三种 correction/bias 编译组合均已覆盖：`1/0`、`0/1`、`1/1`。最终源码已恢复：

```text
MOTION_HEADING_FRAME_FIX_ENABLED=1
BODY_CORRECTION_PHYSICAL_DIRECTION_ENABLED=1
IMU_GYRO_SOURCE=IMU2_ONLY
BODY_STRAIGHT_BIAS_CORRECTION_ENABLED=1
OMNI_DIRECTION_EXPERIMENT_ENABLED=1
```

## 6. OFF 等价与最终哈希

两个新结构开关同时为 0 时，以下四项与 `%TEMP%\body-heading-baseline-abddb62` 逐字节
一致：

| 文件 | OFF/基线 SHA-256 |
|---|---|
| `RT106X_DUCT.axf` | `F2BE35B422BEA67FE787384F4E0C07734AA64C4666A4B4047B4EE843D8BD68DE` |
| `motion_model.o` | `F3F79B030088CE11DDD029D776D6A1D99C55CE5F4FD19A51024BCBA2E3F1DC7A` |
| `speed_control.o` | `DA3541287C7DD97596137045EC988C4D2BDD9C62060CFF6EFC00DE78FC057223` |
| `RT106X_DUCT.map` | `820ED583B82F06C71659ADF42D9BBD8E1A26EBA6C5C03A4E628251D37D571D37` |

最终 DUCT 开关开启产物：

| 文件 | 最终 SHA-256 |
|---|---|
| `RT106X_DUCT.axf` | `7AFADD2EEC1B55555F86FCA5F0A6EA3F3A35E711055318877D77CA273488DD82` |
| `motion_model.o` | `D937E701376DB38967296A2BB859161F19EE81E4C4E3CDA31B42D91BB67C8833` |
| `speed_control.o` | `9F3D0114E9A1C48380708FD45021A12E08EEEA7FDB9720E89ED38FF7218BF735` |
| `RT106X_DUCT.map` | `E5207B61DCE8456906F92F92B9D8F619F15F9A096A2E36C337D5C87D55565627` |

## 7. 静态与边界核对

- [x] 新运行日志只走 `LOG_I`；`RTT_LOG_ENABLED=0` 时编译删除。
- [x] 未改 correction、bias、PID、profile、FF/CC、MAX、deadband、距离和 PWM 数值。
- [x] PWA 复用纯计算 helper，不发布 correction/bias selection。
- [x] direct-wheel 分别发布两个 identity，不伪造异步完整流水。
- [x] `g_depart_direction` 读后清零；OMNI bucket/direction/HOLD 在统一 cleanup 收口。
- [x] Agent 未烧录，未生成或运行车上脚本/仿真。

## 8. 待用户 DUCT 实板验收

固定刷 `nor_sdram_zf_dtcm_v6_duct`，上电后按 KEY2 武装涵道并保持。每个场景依次测
FWD/BACK/LEFT/RIGHT：

| 场景 | 航向 |
|---|---:|
| 上电基准 | 0 deg |
| 首次 KEY5 前手动旋转 | 180 deg |
| 完成一次动作后再手动旋转 | +180 / -180 deg |
| 代码 TURN 后 | 180 deg |
| 负角跨界 | -180 / -225 / -270 / -360 deg |

同一物理方向跨航向比较：`g_speed_pid_direction` 与 bias/correction selection 必须一致；
在同一 profile 阶段、轮目标未饱和且 HOLD `omega` 修正接近 0 时，四轮 Target 符号与稳态
数值也必须一致。世界目标向量应按航向旋转；主方向距离和正交漂移只允许保留实板重复误差。
下一次动作不得继承旧 HOLD 输出或四轮 PID 历史。

- [ ] 用户完成 DUCT 实板四方向与跨角度矩阵
