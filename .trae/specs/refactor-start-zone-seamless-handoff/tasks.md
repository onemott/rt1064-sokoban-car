# Tasks

- [x] Task 1: 梳理并重构发车状态机，让“发车移动”和“请求地图”能够并行。
  - [x] SubTask 1.1: 盘点 `serial_uart.c` 中 `NOMAP`、`REQ:MAP`、稳定地图防抖、自动发车线程之间的当前依赖关系。
  - [x] SubTask 1.2: 设计新的发车中间状态，明确区分“待发车”“发车移动中且等待有效地图”“已达最大发车距离但继续等图”“已拿图准备交接”。
  - [x] SubTask 1.3: 保持 `NOMAP` / `REQ:MAP` / `OK:MAP` / `$REMAP$` 现有协议兼容，只调整时序与状态门控。

- [x] Task 2: 重构发车执行层，使发车途中可以提前完成地图交接。
  - [x] SubTask 2.1: 让离开发车区动作在开始后即可并发触发地图请求，而不是走完固定距离后才请求。
  - [x] SubTask 2.2: 明确收到稳定有效地图时如何安全结束或切换当前发车动作，避免额外“停一下再起步”的串行停顿。
  - [x] SubTask 2.3: 保留 `START_ZONE_DISTANCE_CM` 作为最大发车距离硬上限，并定义达到上限但未拿图时的兜底行为。

- [x] Task 3: 让有效地图到达后复用现有正式入口，而不是新开一套特殊分支。
  - [x] SubTask 3.1: 自动模式下，收到有效地图后直接复用当前首点规划/求解器入口。
  - [x] SubTask 3.2: 手动调试模式下，收到有效地图后仍进入现有 `MAP_READY` 等待 KEY4 语义。
  - [x] SubTask 3.3: 确保重构不会破坏已有宏开关，如自动求解开关、按钮单步调试开关、最大发车次数限制。

- [x] Task 4: 更新视觉端与串口侧的诊断语义，支持无停顿发车排查。
  - [x] SubTask 4.1: 为发车相关日志/屏显补充明确阶段标识，能区分“运动中等图”“已拿图切首点”“达到上限仍无图”。
  - [x] SubTask 4.2: 检查 `openart地图识别端.py` 在 `REQ:MAP`、`OK:MAP`、`ACK:NOMAP` 时序下是否需要补充兼容日志或状态保护。
  - [x] SubTask 4.3: 避免新的日志语义破坏当前 `NOMAP` 与真实地图稳定计分/提交机制。

- [x] Task 5: 完成静态验证并补齐风险检查。
  - [x] SubTask 5.1: 验证自动模式下，发车途中收到有效地图后不会再额外经历旧式“停稳后再请求地图”链路。
  - [x] SubTask 5.2: 验证手动模式下，提前拿图后仍只缓存地图并等待 KEY4，不会误自动运行。
  - [x] SubTask 5.3: 验证达到 `START_ZONE_DISTANCE_CM` 上限时仍会停止盲走。
  - [x] SubTask 5.4: 验证现有返航回发车区、地图重扫、下一轮自动发车流程未被破坏。

# Validation Notes
- 优先做静态链路验证与诊断检查，避免为了“先跑起来”而引入新的竞态或双重触发。
- 实机联调时重点关注：发车时是否明显消除停顿、有效地图提前到达时是否能顺滑切首点、45cm 上限是否始终有效、手动调试模式是否仍可单独观察发车。
- 2026-04-25：已完成 `serial_uart.c`/`motion_model.c`/`motion_model.h` 代码审阅、差异检查与 IDE 诊断校验；本机未发现 `UV4.exe`/`armclang.exe`，因此未执行命令行整工程构建。
- 2026-04-25：已静态复核 `openart地图识别端.py` 对 `REQ:MAP`、`ACK:NOMAP`、`OK:MAP`、`$REMAP$` 的处理，当前协议兼容，无需额外修改视觉端逻辑。

# Task Dependencies
- Task 2 depends on Task 1
- Task 3 depends on Task 1
- Task 3 depends on Task 2
- Task 4 depends on Task 1
- Task 5 depends on Task 2
- Task 5 depends on Task 3
- Task 5 depends on Task 4
