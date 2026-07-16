# 涵道编译期双固件运动参数变体设计

## 状态

Superseded by `2026-07-16-single-target-motion-variant-design.md`。本文件保留双 target
方案的历史设计依据；当前只使用原 `nor_sdram_zf_dtcm_v6`，参数组合由头文件宏手动选择。

原 Accepted 方案：用户确认采用两份固件，在刷写前决定是否使用涵道；不得修改当前任何
已有功能或参数数值，并要求运动层不承担涵道参数组的运行时选择开销。

本设计取代 `2026-07-14-duct-motion-parameter-banks-design.md` 的 KEY2 运行时参数银行方案。
该旧方案保留为历史记录，不再代表正式架构。

## 核心决策

新增独立的编译期配置：

```c
MOTION_PARAMETER_VARIANT_NORMAL = 0
MOTION_PARAMETER_VARIANT_DUCT   = 1
MOTION_PARAMETER_VARIANT        = ...
```

`MOTION_PARAMETER_VARIANT` 默认 NORMAL，现有 ARMCLANG V6.24 target、输出目录和输出名保持
不变；新增 DUCT target，只增加 `MOTION_PARAMETER_VARIANT=1`，并使用独立 Objects、Listings
和输出名。两个 target 除该宏和输出路径外必须一致。

`DUCT_FAN_ENABLED` 继续只表示是否编译涵道硬件功能，不兼任运动参数选择器。KEY2 的涵道
硬件 toggle、PWM 档位联动、PWA 涵道脉宽调节和所有任务入口继续保留。操作约定改为：

- NORMAL 固件运行时保持涵道未武装；
- DUCT 固件在首次发车前按 KEY2 武装，并在整场任务中保持；
- 参数变体不会随 KEY2 改变，刷错固件或运行中改变涵道状态属于配置不匹配。

为满足“不影响已有功能”，本次不增加发车拦截、不改变 KEY2 蜂鸣或任务流程，也不自动启停
涵道。编译期变体名称只用于现有受门控日志和 PWA 页面显示。

## 参数边界

每个固件只编译一套 active 动力学初值，覆盖当前完整运行时 bank 已经覆盖的全部字段：

- 6 个 `g_profile_grid` cell；
- 位置环 `g_pos_*`；
- HOLD、TURN、TURN Fine 运行参数；
- 线性/角速度 ramp 与刹车倍率；
- 四方向 x 四轮速度 PID、setpoint bias、static FF、FF/CC 增益和 HOLD 门限；
- 四向 BODY correction 与四向 straight-bias。

NORMAL 初值逐项保持 `6440874` 的当前 live 定义；DUCT 初值逐项保持 `6440874` 的 DUCT
defaults、`DUCT_BODY_*_CORRECTION` 和 `DUCT_BODY_STRAIGHT_*_BIAS_DEG`。本次只改变选择时机与
存储结构，不调整任何数值。

几何、轮径/齿比、编码器换算、坐标符号、控制周期、功能开关、视觉/观测器参数、bucket
判定、任务距离、最终 PWM/RPM 安全上限和涵道 PWM 表继续全局共用。

## 运动热路径

最终链接产物中不得存在运行时参数 bank、active bank 指针或 bank 切换函数。具体要求：

1. `motion_body_fwd_correction()` / `motion_body_left_correction()` 只使用编译期 active 宏，
   不调用 `duct_fan_is_armed()`；
2. straight-bias 只缓存 active 组四个 tangent；selection 只携带每拍实际物理方向，不再携带
   DUCT bit；
3. 控制剪切、上一拍方向流水和里程计精确逆矩阵保持原结构；
4. 末端反向回拉继续根据实际 FWD/BACK/LEFT/RIGHT 方向换档；
5. PWA、菜单和 WiFi 继续直接读写现有 active globals，不增加参数指针或分派层。

方向 selection 是分轴剪切模型必需的既有行为，不属于涵道参数组切换开销。ISR 中既有
`duct_fan_update()` 是 PWM bucket 联动，也不属于本次参数选择范围，本次保持不变。

## 保留与清理

保留 `262a746` 中 TURN runtime MaxO 独立安全门控，因为它避免临时限幅污染 PWA 运行参数，
与参数组选档无关。删除以下运行时 bank 结构：

- Motion/Speed bank structs、后台 BSS、DUCT const snapshots；
- capture/apply/init/switch APIs；
- `main()` 的 bank 初始化；
- `duct_fan_set_armed()` 中的参数搬运和对应长临界区；
- straight-bias bank bit、二维 tangent cache和每拍 armed 查询。

## 验证标准

- NORMAL 与 DUCT 两个 ARMCLANG V6.24 target 全量构建均为 0 error、0 warning；
- XML 解析通过，两个 v6 target 的文件组、优化、scatter 和非变体宏一致；
- NORMAL 保持原 target 名称和输出路径，DUCT 使用独立输出目录；
- linker map/反汇编证明 motion hot path 不引用 `duct_fan_is_armed()`，不存在运行时 bank 符号；
- tangent cache 只有四项，selection 不存在 DUCT bit；
- 两个固件的关键控制函数代码尺寸和控制流拓扑一致，只允许初始数据/常量不同；
- 当前 NORMAL/DUCT 参数矩阵逐项与 `6440874` 相等；
- `git diff --check`、四项核对和独立源码审查通过。

按项目规则不生成或运行车上脚本/仿真；实车 NORMAL/DUCT 四向回归由用户烧录对应固件完成。
