# 涵道开关完整动力学参数银行设计

## 状态

Superseded by `2026-07-14-duct-compile-time-motion-variants-design.md`。本文件只保留运行时
bank 方案的历史设计依据，不再代表正式架构。

原 Accepted 方案：用户确认在当前 `16e03af` 基线上实施完整动力学参数银行。普通组与涵道组必须
相互独立，KEY2 继续作为唯一运行时切换入口；Agent 只复制当前参数作为涵道组初值，不修改
任何已有实车参数数值。

## 目标与边界

完整参数银行覆盖会随涵道下压力改变的正式运动控制参数：

- `NORMAL/LONG/SHORT x FWD_BACK/LATERAL` motion profile；
- 位置环 `g_pos_*`；
- HOLD、TURN、TURN Fine 角度环运行参数；
- 5ms 线性/角速度 ramp 与停车刹车倍率；
- 四方向 x 四轮速度 PID、setpoint bias、static FF、动态 FF/CC 和 HOLD 门限；
- 已存在的普通/涵道四向 BODY correction 与四向 straight-bias。

以下继续全局共用：车体几何、轮径/齿比/编码器参数、控制周期、功能总开关、bucket 判定、
视觉/观测器阈值、TURN 分段阈值、运行安全限幅、最终电机 PWM/RPM 硬限制，以及涵道自身
PWM 档位表。速度层的 `SPEED_REF_ACCEL_CAP`、`SPEED_BRAKE_FF_SCALE`、
`SPEED_CC_DISABLE_STRAIGHT_THRESH` 和 `SPEED_BIAS_GATE_THRESH` 继续作为全局安全/判定策略；
本次银行化的是 FF/CC live 增益、逐轮表和 static-FF HOLD 门限。实验距离和规划层参数不属于
动力学参数银行。

## 架构

保留现有 live 全局变量和所有消费者接口，分别在 `motion_model.c` 与 `speed_control.c` 增加
两份后台快照：`NORMAL` 和 `DUCT`。普通组启动值继续来自当前 live 参数定义；涵道组用一份
显式 typed initializer，逐项复制实现时的当前值。这样现有 PWA、菜单、WiFi 和控制代码仍读写
同一组 live 变量，不需要在热路径散布 `duct_fan_is_armed()` 分支。

初始化时：

1. 把当前 live 参数捕获到 NORMAL bank；
2. 把显式涵道默认值复制到 DUCT bank；
3. active bank 设为 NORMAL；
4. 在任何 WiFi/PWA 线程和 PIT 控制中断启动前完成。

切换时，每个模块先把当前 live 参数保存回 active bank，再把目标 bank 整组载入 live 参数。
因此 PWA 或其他既有入口对当前组所做的 RAM 调整，在本次上电期间经过 OFF -> ON -> OFF 后
仍能恢复；断电后仍从源码默认值重新开始，保持本项目既有 PWA 语义。

## KEY2 原子切换

`duct_fan_control.c` 继续持有唯一 canonical armed 状态。`duct_fan_toggle()` 与
`duct_fan_off()` 统一进入 `duct_fan_set_armed()`：

1. 关闭中断；
2. 切换 motion live bank；
3. 切换 speed live bank并按当前四向方向无扰重装 PID 参数；
4. 更新 `s_duct_fan_armed` 并启停 QTIMER 输出；
5. 恢复中断。

切换不清空 profile 进度、位置误差历史、PoseObserver、角度环积分、速度环 Out/Error 或 ramp
状态。速度 PID 复用现有只替换 `Kp/Ki/Kd/MaxOut` 的软切方式。软件切换保持单拍一致；涵道
物理升速仍非瞬时，正式操作继续约定首次发车前决定是否开启。

求解器 TURN 的 `ANGLE_PID_TURN_RUNTIME_MAXO_LIMIT` 使用独立非银行门控。进入 TURN 只打开
门控，角度环每拍限制有效 MaxO；退出恢复门控状态，绝不临时改写 banked
`SysAngleTurnPID_MaxO`，因此 KEY2 与 TURN 并发时不会把安全临时值保存进任一参数组。

`s_duct_fan_armed` 改为 `volatile`，但不新增第二个全局风扇状态。`DUCT_FAN_ENABLED=0` 时，
只保留 NORMAL bank，切换 API 退化为无操作，不能引用涵道硬件或涵道默认快照。

## 已有双组校正

`BODY_*_CORRECTION` / `DUCT_BODY_*_CORRECTION` 和
`BODY_STRAIGHT_*_BIAS_DEG` / `DUCT_BODY_STRAIGHT_*_BIAS_DEG` 已经是独立源码参数面。
本次保留它们的数值、selection bank 位以及控制/里程计一拍流水，不把它们复制进 live
snapshot，避免破坏 `16e03af` 已验证的正逆变换一致性。它们与新增 snapshot banks 共同组成
完整 NORMAL/DUCT 动力学配置。

## PWA 与其他写入口

PWA combo 0-26、`menu.c` 和 `WIFI_SPI.c` 继续直接修改 live 参数。无需复制 PWA 页面，当前
`duct_fan_is_armed()` 决定正在编辑 NORMAL 还是 DUCT；PWA 标题增加当前 bank 标识。发生 KEY2
切换时，当前 live 值先保存，因此所有既有写入口自然进入正确后台 bank。

PWA 不新增安全上限、几何或功能开关调参项。默认 `PWA_ENABLED=0` 不改变；验证时临时构建
PWA=1，构建后恢复所有开关。

## 失败处理与验证

- bank 初始化或索引非法时回退 NORMAL，不加载部分参数；
- 切换过程由中断临界区保护，PIT 不可能观察到半组 motion/speed 参数；
- 参数复制不做 clamp 或“纠正”，保证当前值逐项保真；运行期原有消费者继续负责既有保护；
- 静态审计覆盖所有 live 参数字段、所有直接写入口和 `duct_fan_toggle/off`；
- Keil ARMCLANG 全量验证默认、`DUCT_FAN_ENABLED=0`、PWA=1 三种配置，并在每次临时构建后
  恢复默认宏；
- 板测由用户完成 OFF 调参 -> ON -> OFF、ON 调参 -> OFF -> ON，以及四方向 NORMAL/DUCT
  实车回归；Agent 不生成或运行车上脚本/仿真。
