# 推箱子智能视觉小车

第二十一届全国大学生智能汽车竞赛 **智能视觉组**  
西科视觉九队 · **全国一等奖**（2026-08，安徽大学）

本仓库开源我们参赛用的整车软件：RT1064 固件、Classic / Semantic / Bomb 求解器、OpenART 视觉脚本、UDP 中继，以及独立的手机调试端。

## 项目简介

小车看车载屏幕玩“虚实结合”推箱子：全场摄像头 + AprilTag 把真车映射到虚拟地图，主控在 RT-Thread 上完成规划、运动和关卡连跑。

当前求解器支持：

- **Classic**：传统同色推箱；
- **Semantic**：图片分类 + 数字识别后做语义匹配再推箱；
- **Bomb**：在上述任务中规划 TNT 炸内墙并继续推箱。

三类任务都只走逐步执行器 `execute_plan_step_by_step()`，主分支不再包含 Pure Pursuit。

赛后 `main` 保留国赛可用的控制层、关卡核验和截止 `bd86754` 的规划优化（三关独立 DUCT 速度 profile、完整车格距优先、Semantic 完整炸弹路线）。更激进的路径库 / 运行时缓存未并入开源默认分支。

## 系统组成

| 模块 | 入口 | 说明 |
|---|---|---|
| RT1064 固件 | [`Project/`](./Project/) | RT-Thread、运动控制、通信、求解器与板端调试命令 |
| 求解器 | [`semantic_solver_port.cpp`](./Project/CODE/semantic_solver_port.cpp) | Classic、Semantic、Bomb 规划与统一执行入口 |
| 全场定位 | [`openartplus_map/main.py`](./openartplus_map/main.py) | 地图识别、AprilTag 定位与绝对位姿上报 |
| 图片分类 | [`openartplus_class/main.py`](./openartplus_class/main.py) | 箱体图片分类识别 |
| 数字识别 | [`openartmini_number/main.py`](./openartmini_number/main.py) | 目标点数字识别 |
| UDP 中继 | [`udp_bridge.py`](./udp_bridge.py) | 手机、电脑与小车之间的双端口 UDP 转发 |
| 手机调试端 | [github.com/onemott/phone-debugger](https://github.com/onemott/phone-debugger) | Android 调试遥控、地图显示、虚拟 IPS 与参数下发（独立仓库） |

> 手机调试终端已拆分为独立仓库：https://github.com/onemott/phone-debugger

## 构建与运行

### RT1064 固件

1. 使用 Keil MDK 打开 [`Project/MDK/RT106X.uvprojx`](./Project/MDK/RT106X.uvprojx)。
2. 选择 `nor_sdram_zf_dtcm_v6` 目标。
3. 使用 ARMCLANG V6 工具链完成编译并烧录至 RT1064。

板端调试以 RT-Thread FinSH/MSH 和 `sdbg_*` 命令为主，串口默认为 `COM8`。涉及实车行为的改动必须在目标硬件上验证。

### UDP 中继

```powershell
python .\udp_bridge.py
```

仓库同时提供已打包版本 [`dist/udp_bridge.exe`](./dist/udp_bridge.exe)。默认链路为手机端口 `8087`、小车端口 `6666`。

### Android 调试端

```powershell
git clone git@github.com:onemott/phone-debugger.git
cd phone-debugger
.\gradlew.bat :app:assembleDebug
```

调试 APK 输出到 `app/build/outputs/apk/debug/app-debug.apk`。详细协议与配置见 [phone-debugger/README.md](https://github.com/onemott/phone-debugger)。

## 成绩

| 阶段 | 时间 | 结果 |
|---|---|---|
| 省赛 | 2026-06-05 | 已完赛 |
| 区赛 / 分赛区 | 2026-07-19 | 第三名 + 一等奖，晋级国赛 |
| 国赛 | 2026-08-21 ~ 08-23 @ 安徽大学 | **全国一等奖** |

## 文档

- [比赛说明](./docs/competition-brief.md) — 场地、赛题、规则与流程
- [蜂鸣器报警速查表](./docs/buzzer-alarm-reference.md)
- [版本变更记录](./CHANGELOG.md)
- [协作与工程约定](./AGENTS.md) — 仓库地图、参数边界、提交核对
- [历史设计与实施计划](./docs/plans/)
- [实验记录](./docs/实验日志/)

历史比赛版本通过 Git 标签和归档分支保留；公开默认分支以当前 `main` 为准。

## 协作约定

- 改代码前先读 [`AGENTS.md`](./AGENTS.md)。
- 功能开发走独立分支，稳定内容再进入 `main`。
- 固件与手机端协议必须同一提交内同步。
- 不要提交 `local.properties`、构建缓存、本机配置和运行日志。
- 运动参数 / PID / 速度系数默认由车上标定决定，不要只为“看起来更快”改数值。

## 许可证

本项目采用 [Apache License 2.0](./LICENSE) 许可证。
