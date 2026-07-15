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

## 3. 待填写验证结果

- [ ] 航向 frame 修复 DUCT 构建
- [ ] OMNI 状态事务 DUCT 构建
- [ ] correction 物理选档 DUCT 构建
- [ ] 两结构开关 OFF 等价构建与反汇编
- [ ] NORMAL / IMU1-only / FUSION / OMNI-off 构建矩阵
- [ ] 最终 DUCT 产物哈希
- [ ] 用户 DUCT 实板四方向与跨角度矩阵

