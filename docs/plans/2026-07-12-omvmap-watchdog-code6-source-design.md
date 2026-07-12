# omvmap watchdog 与码 6 来源细分设计

## 目标

当 `omvmap` 线程自身停止调度或卡在某个处理步骤时，由独立监控线程触发蜂鸣器持续长鸣；同时保留现有莫斯码 6 的对外声音定义，并把所有码 6 触发点细分为可查询的来源、次数和最后触发时间。

## 方案

`omvmap` 在主循环入口和各个可能耗时的数据排空阶段更新心跳与阶段编号。心跳由单一线程通过 Cortex-M7 对齐标量原子写发布，不关中断；独立的低频 watchdog 线程读取该快照，并容忍跨字段瞬时不一致。线程启动成功后先给首个心跳宽限期，之后仅当心跳超过超时预算不再变化时锁存长鸣。UART8 没有数据、ABS 断流、OpenART 识别失败都不会单独触发长鸣，因为这些场景下 `omvmap` 主循环仍在更新心跳。声音开启时，长鸣使用独立于 `g_active_error_digit` 的最高优先级状态，蜂鸣器线程持续拉高 GPIO；普通莫斯码和按键短鸣均被压住，避免长鸣被切碎。现场可通过 `buzzer_alarm_clear` 显式解除，正常业务清理莫斯码不会误清长鸣。

两个结构开关职责分离：`BUZZER_MORSE_ENABLE=0` 时所有物理蜂鸣输出完全静音，不创建 buzzer 播放线程，但来源计数、日志和 IPS_PHONE 仍保留；`OMVMAP_WATCHDOG_ENABLED=0` 时预处理器删除 `omvwd` 线程、状态、启动逻辑、`uart_status` watchdog 输出，并把所有 `omvmap_heartbeat_mark()` 调用替换为编译期空表达式，因此不留下心跳运行开销。关闭 watchdog 不影响码 6 五来源诊断。

码 6 新增五个稳定来源：运行期 ABS stale、handoff 等待 fresh ABS 超时、VIS_GUIDE 总超时、VIS_GUIDE snapshot 反复无效、VIS_GUIDE ABS stale 重试耗尽。统一入口负责累计每个来源的次数、记录最近来源与 tick，并只在真正调用时打印一条 `[BUZZ6] source=...` 文本。持续 ABS 断流只累计一次来源事件，但仍保留旧版莫斯码仲裁：如果期间被其他错误码覆盖，下一轮重新置回码 6，直到 ABS 恢复。声音状态落地后，同一入口通过非阻塞 `ipsPhone_try_show()` 在 `IPS_LINE0` 以红色同步显示 `码6:S1 ABS断流`、`码6:S2 等新ABS超时`、`码6:S3 引导总超时`、`码6:S4 ABS快照无效` 或 `码6:S5 ABS陈旧重试`；复用现有 `#IPS#` 通道，不增加协议字段，也不让 WiFi/SPI 成为报警前置条件。`buzzer_status` 输出当前莫斯码、长鸣状态、最后码 6 来源和全部来源计数，从而区分“同一次持久码 6 周期重播”与“新的码 6 触发事件”。

每次码 6 还会原子保存触发瞬间的视觉链路快照：ABS seq/age、UART8 累计收字节数和最后字节 age、ABS 解析失败次数、硬件/ring overrun、最近 `$ABSBREAK$` 原因和 age，以及 `CSTAT/ADIAG` 状态、age、streak。`visual_fault_status` 即使在日志关闭或故障已经过去后仍可读取最后一次快照；age 为 `4294967295` 表示该类事件从未收到。

## 验证边界

静态检查所有旧的 `BUZZ_DIGIT_VISUAL_DATA_FAIL` 直接调用均被来源化入口替换，并确认五个来源都经过同一 IPS 显示入口；ARMCLANG 全量构建验证声明、C/C++ 链接和 RAM 占用。按项目约定不生成或运行车上脚本/仿真；长鸣、watchdog 超时、IPS_PHONE 文案与 shell 状态输出由用户刷板后通过 COM8/手机端验证。
