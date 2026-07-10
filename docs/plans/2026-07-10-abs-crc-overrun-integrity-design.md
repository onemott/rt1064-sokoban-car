# ABS CRC 与 UART8 overrun 完整性加固设计

## 目标

在不改变正常 ABS、旧无 CRC ABS、MAP、CAR/VEC 和现有运动参数的前提下，封闭两个运输层完整性缺口：

1. ABS 报文包含 `;CRC:` 时，非法 CRC 字段或校验不一致必须拒绝整帧，不能降级为无 CRC 报文。
2. UART8 发生硬件 overrun 或软件 ring overflow 后，已经发布的旧 ABS 必须立即失效，直到收到下一帧合法 ABS。

## 兼容边界

- 不含 `;CRC:` 的旧 ABS 格式继续走现有兼容解析和 `no_crc` 提示。
- 当前 `main.py` 的 `ABS...;CRC:XX;SQ:N` 格式不变；CRC 仍只覆盖 `;CRC:` 前的主体。
- CRC 字段必须是恰好两位十六进制字符，后面只能是字段分隔符或行尾。
- MAP、CSTAT、ADIAG、CAR/VEC、ABSBREAK 等 UART8 报文不改变。

## 状态与数据流

- UART8 ISR 检测 overrun/overflow 时只做一次字节状态写入，将 ABS 流标记为 stale，不在中断中增加日志、锁或 RTOS 调用。
- omvmap 线程执行积压清空和行边界恢复时再次标记 stale，封住 ISR 与行解析并发导致的重新置有效窗口。
- committed/debug ABS 读取沿用现有 stale 门控。
- 实时全局 ABS 读取改为复用 committed snapshot API，避免直接读取全局字段绕过 stale 门控。
- 下一帧通过完整解析和 CRC 校验的 ABS 沿用现有提交逻辑清除 stale。

## 验证

- 静态核对正常带 CRC、带 SQ、旧无 CRC、非法 CRC、CRC mismatch 五条解析路径。
- 核对硬件 overrun 和 ring overflow 两条 ISR 路径都会失效 ABS。
- 核对恢复路径不清零序号，避免破坏 `seq_floor` 和新帧等待语义。
- 执行 `git diff --check`、相关符号检索和可用的 Keil 工程构建；不运行车载脚本或仿真。
