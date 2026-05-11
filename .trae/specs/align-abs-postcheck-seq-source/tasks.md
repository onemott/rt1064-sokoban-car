# Tasks

- [x] Task 1: 梳理并固定 ABS 两条序列链路的职责边界。
  - [x] SubTask 1.1: 明确 `openmv_abs_update_seq` / committed ABS 快照链只负责控制与后检判定。
  - [x] SubTask 1.2: 明确 `openmv_abs_debug_seq` / debug ABS 快照链只负责诊断与原始串口观察。
  - [x] SubTask 1.3: 盘点 `motion_model.c` 中 post-check 当前依赖的 `seq`、`tick_ms`、快照读取入口，标出需要统一的读路径。

- [x] Task 2: 将视觉后检改为同源 committed ABS 快照判定。
  - [x] SubTask 2.1: 在 `motion_model.c` 中为 post-check 读取 committed ABS 参考快照，记录参考 `seq` 与 freshness 基线。
  - [x] SubTask 2.2: 后续样本只从同一 committed ABS 快照入口读取，并以同源 `seq` 递增判断是否为新帧。
  - [x] SubTask 2.3: 保持现有稳定窗口、多帧命中、`STALE_ABS`、`DENIED` 等高层语义不变，仅替换新帧来源与判定口径。

- [x] Task 3: 收缩 `tick_ms` 的职责到 freshness 过滤。
  - [x] SubTask 3.1: 保留 freshness 阈值检查，拒绝过旧 committed ABS 样本。
  - [x] SubTask 3.2: 去除或替换任何把 `tick_ms` 当作“新帧唯一依据”的隐式语义。
  - [x] SubTask 3.3: 确认同一 tick 内多帧不会因时间戳相同而被误判为旧帧。

- [x] Task 4: 重构超时与诊断日志，明确区分控制链与 debug 链。
  - [x] SubTask 4.1: 在 post-check 超时或拒绝时输出 committed ABS 参考 `seq`、最后控制样本状态与 freshness 信息。
  - [x] SubTask 4.2: 需要时附加 debug 快照的 `raw_line`、`parse_ok`、`parse_fail_count`，但不让其改变控制分支。
  - [x] SubTask 4.3: 修正文案，避免再出现“跨源 seq 数值可直接比较”的误导。

- [x] Task 5: 验证方案 A 的稳定性与回归影响。
  - [x] SubTask 5.1: 静态验证 post-check 的参考帧与样本帧均来自同一 committed ABS 快照入口。
  - [x] SubTask 5.2: 静态验证 debug ABS 序列领先时，不会再被误当作控制链新帧。
  - [x] SubTask 5.3: 静态验证 freshness 超时、无新帧、解析失败辅助诊断三类日志语义互不混淆。
  - [x] SubTask 5.4: 运行 diagnostics，确认改动未引入新的编译或语义错误。

# Task Dependencies
- Task 2 depends on Task 1
- Task 3 depends on Task 2
- Task 4 depends on Task 2
- Task 5 depends on Task 2
- Task 5 depends on Task 3
- Task 5 depends on Task 4
