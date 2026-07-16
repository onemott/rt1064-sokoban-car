# NORMAL/DUCT 运动参数唯一入口设计

## 状态

Accepted。用户明确拒绝 NORMAL/DUCT 参数分散，选择新增
`Project/CODE/motion_parameter_defaults.h` 作为完整双参数组合的唯一源码入口。
本次只整理参数位置和编译期别名，不调整任何既有数值、控制流程或运行接口。

Target 选择部分已由 `2026-07-16-single-target-motion-variant-design.md` 收口：正式只构建
原 `nor_sdram_zf_dtcm_v6`，由 `project_compile_switches.h` 手动选择参数组合。

## 唯一配置入口

`motion_parameter_defaults.h` 集中保存两套完整默认值：

- Motion profile 六格；
- 位置环、HOLD/TURN/TURN Fine 角度环；
- 线性/角速度 ramp 与刹车倍率；
- BODY correction 与四向直线偏置；
- 四方向、四轮速度 PID；
- 速度 setpoint bias、FF/CC、static FF 和 HOLD 门限。

文件先按 NORMAL、DUCT 分区放置数值，再在末尾用
`MOTION_PARAMETER_VARIANT` 生成唯一一组 `MOTION_ACTIVE_*` 别名。NORMAL 的
`POS_KP` 使用用户当前工作区值 `-0.31f`，DUCT 保持 `-0.30f`；其他数值逐项保持
迁移前源码。该头文件保留在现存 Keil 工程文件列表中，作为工程树内可直接打开的调参入口。

## 边界

结构开关、几何、安全上限、视觉参数、规划距离和 target 选择继续留在原所有者文件。
`motion_model.c` 与 `speed_control.c` 继续定义 PWA 可写的 live RAM 全局变量，只把它们的
初始化表达式替换为 active 宏。不增加 `const` 参数银行、启动复制、运行时 selector、指针
分派或额外 RAM/ROM 数据。

历史 `POS_*`、`MAX_ACC_*`、`BODY_*` 名称在 `motion_model.h` 中只保留无数值的 NORMAL
兼容别名，避免改变 `INNER_PD_*` 的既有潜在语义。所有可调数字只在唯一配置头出现。

## 验证

1. 迁移前后分别提取 NORMAL/DUCT 参数矩阵，除用户已给定的 NORMAL `POS_KP=-0.31f`
   外逐项一致。
2. 静态扫描证明变体数值和 active alias 只存在于唯一配置头。
3. 在 `project_compile_switches.h` 中分别手动选择 NORMAL 与 DUCT，对同一个
   `nor_sdram_zf_dtcm_v6` 全量构建，均要求 Keil ARMCLANG V6.24 `0 Error(s), 0 Warning(s)`。
4. 核对 PWA 仍读写原 live globals，控制消费者和方向/轮序不变。
5. 按项目四项清单检查决策数值、helper 选档、global 残留和流程对称性。
