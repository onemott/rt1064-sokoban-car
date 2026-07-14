# 涵道开关双组四向直线偏置设计

## 状态

Superseded by `2026-07-14-duct-compile-time-motion-variants-design.md`。本文件只保留运行时
BIAS bank 位方案的历史依据；NORMAL/DUCT 四向宏继续保留，但当前由刷入的固件在编译期
选择，selection 不再携带 bank 位。KEY2 与任务生命周期仍不修改。

## 目标

为现有四方向分轴剪切增加普通与涵道两套独立 `BIAS_DEG`，涵道关闭时使用普通组，
`duct_fan_is_armed()!=0` 时使用涵道组。四向距离继续只服务 KEY5 标定入口，速度继续由
`g_profile_grid` 管理，不增加涵道专用距离、速度、PID 或 BODY correction。

## 参数面

普通组继续使用：

```text
BODY_STRAIGHT_FWD/BACK/LEFT/RIGHT_BIAS_DEG
```

新增涵道组：

```text
DUCT_BODY_STRAIGHT_FWD/BACK/LEFT/RIGHT_BIAS_DEG
```

新增组初值复制实现时的普通组 `0 / 0 / -2.6 / -0.5 deg`，所以加入功能后涵道开关不会立刻
改变轨迹；用户可随后独立标定涵道组。现有普通组、四向距离、profile、FF 和 BODY 数值不改。

## 数据模型

`motion_body_straight_bias_init()` 在 PIT 启动前缓存两组共 8 个 tangent。5ms 热路径不计算
三角函数。现有 32 位 selection 继续原子发布：

```text
bit 0..3 = FWD / BACK / LEFT / RIGHT 方向位
bit 4    = DUCT 参数组位
0        = identity
```

控制侧先由剪切前的物理 `fwd/left` 生成方向位；方向非零时读取一次
`duct_fan_is_armed()`，若已武装则附加 DUCT 位，再用该 selection 选择 tangent 并发布
pending。PWA 镜像复用同一纯计算 helper，但不发布 pending。

里程计侧只能使用上一拍 `odometry_selection` 解码方向和参数组，不能重新读取当前涵道状态。
因此即使任务结束关风扇发生在最后一帧附近，编码器逆剪切仍使用产生该轮目标时的同一组参数。
identity 不允许只携带 DUCT 位；非法位、互斥方向、非法 tangent/det/输出继续整组回退 identity。

## 路径边界

- 保留 `motion_body_fwd_correction()` / `motion_body_left_correction()` 当前涵道动态选档及其历史非对称行为。
- 不修改 ABS、HOLD/TURN、`omega`、KEY4、麦轮公式、轮端极性、WiFi/手动 producer 或涵道 PWM 档位。
- KEY5 四向实验在启动日志中打印实际 `bias_bank=NORMAL/DUCT` 和对应 BIAS，避免涵道开启时仍显示普通组。
- `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED=0` 时，两组缓存、bank 位、查询和调用全部预编译删除。
- `DUCT_FAN_ENABLED=0` 时，只编译普通组热路径，不引用 `duct_fan_is_armed()` 或涵道缓存。

## 验证

1. 记录实现前双关产物，完成实现后复验 AXF/object/map 等价。
2. 默认 BODY=1、DUCT=1、OMNI=1 全量构建 0 error / 0 warning。
3. 临时 DUCT=0 全量构建，证明普通组独立编译。
4. 临时 PWA=1 并处理显示互斥开关，全量构建覆盖 PWA helper。
5. 静态确认只有控制 helper 读取 armed；inverse 只解 selection bank 位。
6. 实板分别在涵道关闭/开启下标定四方向；检查日志 bank、主方向距离、正交漂移和末端回拉。
