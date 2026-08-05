# 推箱子智能视觉小车

第二十一届全国大学生智能汽车竞赛智能视觉组项目，参赛队伍为西科视觉九队。

## 项目简介

本项目以 NXP i.MX RT1064 和 RT-Thread 为主控平台，结合 OpenART 视觉模块、全场定位、手机调试端与 UDP 中继，实现虚实结合的自主推箱子小车。

当前求解器支持以下任务：

- **Classic**：传统推箱子规划；
- **Semantic**：基于图片与数字识别结果完成语义匹配和推箱；
- **Bomb**：在 Classic 或 Semantic 任务中规划 TNT 炸墙与后续推箱。

三类任务统一通过逐步执行器完成运动控制，当前主分支不再包含 Pure Pursuit 执行链。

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

## 协作约定

- 开始修改前先阅读 [`AGENTS.md`](./AGENTS.md)，其中包含项目边界、参数修改限制和提交要求。
- 功能开发使用独立分支；稳定内容合并至 `main`。
- 固件与手机端协议变更必须同步修改、同步验证并在同一提交中交付。
- `local.properties`、构建缓存和本机配置不得提交到仓库。
- 实验记录应归档到 [`docs/实验日志/`](./docs/实验日志/)，避免继续在仓库根目录新增临时日志。

## 项目文档

- [比赛说明](./docs/competition-brief.md)
- [蜂鸣器报警速查表](./docs/buzzer-alarm-reference.md)
- [版本变更记录](./CHANGELOG.md)
- [历史设计与实施计划](./docs/plans/)
- [实验记录](./docs/实验日志/)

历史比赛版本通过 Git 标签和归档分支保留；当前开发状态以 `main`、`CHANGELOG.md` 与最新实验记录为准。

## 许可证

本项目采用 [Apache License 2.0](./LICENSE) 许可证。
