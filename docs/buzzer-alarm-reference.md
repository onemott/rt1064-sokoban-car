# 蜂鸣器报警速查表

> 适用版本：`main`，更新于 2026-07-13。报码定义以
> `Project/CODE/buzzer.h` 为唯一代码真源；本表按当前活动调用点整理。

## 读码规则

- `.` 为短音：150 ms；`-` 为长音：450 ms。
- 每个数字固定 5 段；持续错误码播完后间隔约 1.5 s，再循环播放。
- 新持续错误会覆盖旧持续错误。当前业务链没有主动清除持续错误码，故其会持续到被新码覆盖或设备重启。
- 按键等反馈使用 50 ms 短鸣，不属于下表莫斯错误码，鸣 1/2/3 声也不代表码 1/2/3；
  普通反馈短鸣由 `BUZZER_FEEDBACK_ENABLE` 独立控制（见下方“总开关”）。

## 数字报码

| 码 | 声音 | 当前状态 | 含义与活动触发条件 |
|---:|:---:|---|---|
| 0 | `-----` | 已定义，无活动调用 | 预留为关卡完成提示。当前固件不会主动播放码 0。 |
| 1 | `.----` | **活动，持续循环** | `omvmap` 启动后 5 s 内 UART8 未收到任何字节，优先检查全场 OpenART 供电、UART8 接线和脚本是否启动。 |
| 2 | `..---` | **活动，持续循环** | 二次发车 handoff 已进入 `ARMED_WAIT_NOMAP`，但 60 s 内未收到 `NOMAP`。 |
| 3 | `...--` | 已定义，无活动调用 | 保留的“求解器入口/内部失败”定义；当前没有活动触发点。 |
| 4 | `....-` | 已定义，无活动调用 | 保留的 `execute_plan_step_by_step()` 中途终止定义；当前没有活动触发点。 |
| 5 | `.....` | **预留** | 原运动卡死报码已下线；运动软超时当前不鸣码 5。 |
| 6 | `-....` | **活动，持续循环** | 视觉数据流故障。声音只能表示“码 6”，具体来源看 IPS200PRO 报警页的 S1-S5，或执行 `buzzer_status` / `visual_fault_status`。 |
| 7 | `--...` | **活动，持续循环** | 视觉引导段数超过 `VISUAL_GUIDE_MAX_ITERATIONS`；当前有限降级模式下报码后转入里程计兜底。 |
| 8 | `---..` | **活动，持续循环** | 系统/传感器故障。IPS200PRO 报警页按 S1-S8 显示 UART8、关键线程/互斥量、WiFi 或 IMU 的具体来源。 |
| 9 | `----.` | 已定义，无活动调用 | 保留的“求解死路/REMAP 超限”定义；当前没有活动触发点。 |

## 码 6 来源

| IPS200PRO | 内部来源 | 触发条件 | 首查方向 |
|---|---|---|---|
| `6:S1 ABS断流` | `runtime_abs_stale` | 曾收到有效 ABS，之后连续超过 3 s 没有新 ABS；一次连续断流只累计一次来源事件。 | OpenART 是否仍输出 ABS、UART8 字节是否继续增长、地图/定位是否失效。 |
| `6:S2 等新ABS超时` | `handoff_fresh_abs_timeout` | handoff 已拿到地图，但等待新 ABS 超过 30 s。 | `NOMAP/MAP_READY` 交接、ABS 序号是否推进、定位脚本是否卡在非 ABS 分支。 |
| `6:S3 引导总超时` | `guide_total_timeout` | 单次视觉引导超过 15 s，或同一目标跨重入重试超过 25 s。 | 目标附近定位质量、视觉引导是否反复失败、ABS 是否能及时更新。 |
| `6:S4 ABS快照无效` | `guide_invalid_snapshot` | ABS 快照读取失败、`valid/parse_ok` 无效并超过重试上限。 | CRC/字段解析、坏行、UART8 overrun、`parse_fail` 计数。 |
| `6:S5 ABS陈旧重试` | `guide_stale_retry` | ABS 快照年龄超过 3 s，并连续重试超过上限。 | 摄像头仍存活但未产出可用 ABS、帧序号停滞、定位识别失败。 |

`visual_fault_status` 会保留最近一次码 6 的 ABS 序号/年龄、UART8 字节数/年龄、解析失败、overrun、`$ABSBREAK$`、`CSTAT` 和 `ADIAG` 快照。`buzzer_status` 显示最后来源及 S1-S5 累计次数。

## 码 8 来源

| IPS200PRO | 内部来源 | 触发条件 | 首查方向 |
|---|---|---|---|
| `8:S1 UART8溢出` | `UART8_OVERRUN` | UART8 硬件 overrun 或接收 ring overflow；接收端丢弃积压并重新对齐行边界。 | OpenART 输出突发、UART8 消费是否停滞、硬件/ring overrun 计数。 |
| `8:S2 等ABS线程失败` | `HANDOFF_ABS_THREAD` | `handoff_abs` 等待新 ABS 的线程创建失败。 | RT-Thread heap、线程栈余量、`list_thread` / `list_memheap`。 |
| `8:S3 OMVWD线程失败` | `OMVWD_THREAD` | `OMVMAP_WATCHDOG_ENABLED=1` 时 `omvwd` watchdog 线程创建失败。 | RT-Thread heap、线程对象和 watchdog 编译配置。 |
| `8:S4 OMVMAP线程失败` | `OMVMAP_THREAD` | UART 初始化完成后 `omvmap` 消费线程创建失败。 | RT-Thread heap、8192 B 线程栈申请、已有同名线程。 |
| `8:S5 UART互斥量失败` | `UART_TX_MUTEX` | UART4/5/8 任一 TX mutex 创建失败；初始化回滚。 | RT-Thread IPC 对象/heap、重复初始化状态。 |
| `8:S6 WiFi线程失败` | `WIFI_INIT_THREAD` | `wifiinit` 线程创建失败。 | RT-Thread heap、WiFi 初始化线程状态。 |
| `8:S7 IMU1自检失败` | `IMU1_INIT` | 启用 IMU1 时初始化/自检失败。 | IMU1 SPI、供电、器件 ID 和接线。 |
| `8:S8 IMU2自检失败` | `IMU2_INIT` | `IMU_GYRO_SOURCE=IMU2_ONLY` 时 IMU2 初始化/自检失败；融合模式仍允许回退 IMU1。 | IMU2 SPI、供电、器件 ID 和当前 IMU 源配置。 |

## IPS200PRO 报警与识别事件页

- 当前 `BUZZER_IPS200PRO_DETAIL_ENABLED=1`、`IPS200PRO_ALARM_ONLY_ENABLED=1`：IPS200PRO 上电只创建一个“报警详情”页和 label 1-14，不创建系统信息、PID、表格、仪表、编码器等其他页面；该页同时承载报警与模型识别事件。
- 报警专用模式下 `display` 线程不受上电 `SWITCH2` 阻断；首次数字莫斯报警、码 6/8 来源报警或 omvmap watchdog 长鸣会在下一个 50 ms 周期写入页面。
- UART5 接受有效且匹配当前请求的物体 `A-J` 后追加 `物体识别: X`；UART4 接受数字 `0-9` 后追加 `数字识别: X`。`N`、`NONE`、CRC 错误、无 pending 请求、过期 request sequence 和非法 ID 均不显示。
- 页面固定 14 行，报警、物体识别和数字识别共用一个 FIFO，每条事件独占一行并按入列顺序从上到下显示；第 15 条起整体上滚，始终保留最新 14 条。按键 50 ms 短鸣不进入页面，HardFault 不从异常上下文操作屏幕。
- 事件出现前页面为空；页面不会自动退出，普通翻页请求被忽略。执行 `alarm_display_clear` 后清空全部 14 行报警/识别历史并继续停留在空白页，重启也会清空。
- 码 6 不再写 IPS_PHONE；报警和识别生产者只记录事件，IPS200PRO 只由 `display` 线程更新，UART、watchdog、IMU 或 WiFi 路径都不直接访问屏幕。
- `IPS200PRO_ALARM_ONLY_ENABLED=0` 可恢复原多页面和 SWITCH2 行为，新增识别事件追加接口在该配置下为空操作，不会因识别结果锁存旧报警覆盖层。报警专用模式与 `PWA_ENABLED=1` 互斥，编译器会拒绝两个显示线程同时启用。

## 非数字报警

| 声音 | 条件 | 状态与处理 |
|---|---|---|
| 持续高电平长鸣 | `OMVMAP_WATCHDOG_ENABLED=1` 且 `omvmap` 心跳超过 2 s 未更新 | 优先级高于所有短鸣和莫斯码；报警页追加 `LONG OMVMAP卡死`。故障恢复后仍保持锁存；确认现场后执行 `buzzer_alarm_clear`。若线程仍卡死，下一个 200 ms 监控周期会重新锁存。 |
| 约 1 s 长鸣 + 0.2 s 停顿，循环 | HardFault / `fault_monitor_halt()` | 绕过 RTOS 的 GPIO 兜底；只能通过复位退出。 |
| 50 ms 短鸣 1-3 声 | 按键、调试动作、普通成功/警告反馈 | 不是莫斯错误码，必须结合当时操作判断。 |

## 总开关

| 开关 | `0` 时行为 |
|---|---|
| `BUZZER_MORSE_ENABLE` | 关闭莫斯码/报警侧：数字莫斯码（一次性/持续循环）、omvmap watchdog 持续长鸣、HardFault GPIO bitbang 均静音。来源计数、日志和 IPS200PRO 详情由各自开关独立控制。 |
| `BUZZER_FEEDBACK_ENABLE` | 关闭普通反馈侧：`buzzer_try_send` 短鸣（按键、调试动作、普通成功/警告反馈）全部静音。 |
| `OMVMAP_WATCHDOG_ENABLED` | 编译删除 `omvwd` 线程、心跳写入、状态和相关 `uart_status` 输出；不影响码 6 五来源诊断。 |
| `BUZZER_IPS200PRO_DETAIL_ENABLED` | 编译删除报警/识别事件 FIFO、来源文本、单页显示线程轮询和 `alarm_display_clear`；识别显示调用变为空操作，码 8 typed 调用直接预处理为原码 8 setter，识别协议和蜂鸣行为不变。 |
| `IPS200PRO_ALARM_ONLY_ENABLED` | 恢复原多页面显示和 SWITCH2 启动条件；该开关为 `1` 时只创建报警主页面，在其中按顺序显示报警与识别结果，并要求报警详情总宏为 `1`。 |

`BUZZER_MORSE_ENABLE` 与 `BUZZER_FEEDBACK_ENABLE` 两个开关都设为 `0` 时，才是真正的物理输出总开关关闭：所有蜂鸣器物理输出完全静音，且不创建 `buzzer` 播放线程（任一为 `1` 都创建播放线程）。
`zf_device_key.c` 的 `key_scan_timer_init` 按键长鸣直写 `B11`（与 `BUZZER_PIN` 同引脚），同样受 `BUZZER_FEEDBACK_ENABLE` 编译期门控：关闭后该线程不再触碰 `B11`，不干扰莫斯/长鸣报警。
正式比赛若要求完全静音、删除 watchdog 心跳和删除报警详情开销，将两个蜂鸣开关及 `OMVMAP_WATCHDOG_ENABLED`、`BUZZER_IPS200PRO_DETAIL_ENABLED` 都设为 `0`。仅关闭报警专用页面但保留旧 IPS 多页面时，将 `IPS200PRO_ALARM_ONLY_ENABLED=0`；关闭全部报警详情时，必须同时将 `IPS200PRO_ALARM_ONLY_ENABLED=0` 和 `BUZZER_IPS200PRO_DETAIL_ENABLED=0`。
