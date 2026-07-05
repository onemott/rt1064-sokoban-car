# 链路测试 sdbg 自动捕获 (RTT_LOG=0 骨架)

**日期**: 2026-07-05
**目的**: 验证 RTT_LOG=0 静默固件下 sdbg 链路可用性,并在静默下打印真实(非膨胀) elapsed_ms/build_ms/core_ms 性能指标。

## 配置

- `RTT_LOG_ENABLED = 0` (源码 `My_all_headfile.h:84` 默认值改 0;`.uvprojx` v6 Define 双保险)
- `SDBG_ENABLED = 1` (保留, sdbg 链路需要)
- **性能指标改 `rt_kprintf`** (不受 RTT_LOG 开关影响, 见下"修复方案")

## 修复方案: 还原精简开关下的性能指标打印

### 问题
`semantic_solver_port.cpp` 的 `print_dry_run_timing` lambda (line 10374-10384) 用 `LOG_I` 打印性能指标:

```cpp
LOG_I("[SDBG] TOTAL elapsed_ms=%u (%s)\n", ...);   // line 10377
LOG_I("[SDBG]   build_ms=%u core_ms=%u (%s)\n", ...);
```

`SDBG_LOG` 宏 (line 222) = `LOG_I`。RTT_LOG=0 下 `LOG_I → ((void)0)`,性能指标全部消失。

### 修复
将 `print_dry_run_timing` 内 2 处 `LOG_I` 改为 `rt_kprintf`,使性能指标像 `solver_debug`/`fault_monitor` 一样不受 RTT_LOG 开关控制,始终打印:

```cpp
rt_kprintf("[SDBG] TOTAL elapsed_ms=%u (%s)\n", ...);
rt_kprintf("[SDBG]   build_ms=%u core_ms=%u (%s)\n", ...);
```

语义: `RTT_LOG_ENABLED` 作为"精简开关"精简业务日志(`LOG_I`),性能指标作为诊断信息(`rt_kprintf`)保留——与 `fault_monitor`/`solver_debug`/`paw3395` 等保留 `rt_kprintf` 的模块一致。

> 注: `.uvprojx` Keil Define 方式因 UV4 GUI 开着用内存配置而未生效 (Code 不变), 改源码默认值后生效。后续若用 Keil Define, 需先关 GUI。

## 编译 (UV4 -r 全编)

| 配置 | Code | RO-data | RW-data | ZI-data | Result |
|------|------|---------|---------|---------|--------|
| RTT_LOG=1 (调试全开) | 366020 | 60004 | 1168 | 2621296 | 0E0W |
| RTT_LOG=0 (修复前) | 349996 | 38224 | 1168 | 2621296 | 0E0W |
| **RTT_LOG=0 (修复后, rt_kprintf)** | **350084** | **38300** | 1168 | 2621296 | **0E0W** |

修复后 Code +88B / RO +76B (2 个 `rt_kprintf` 调用 + 字符串常量),可接受。

## 烧录

`UV4 -f` exit=0; `Erase Done. Programming Done. Application running ...` + `Flash Load finished`; 其后 `RDDI-DAP Error` 非致命。

## 捕获结果 (scripts/sdbg_capture.py, COM8@115200, 20 图全通)

| # | map | mode | elapsed_ms | build_ms | core_ms | frames | chars |
|---|-----|------|-----------|----------|---------|--------|-------|
| 1 | map_1 | Semantic | 1207 | 0 | 0 | 93 | 928 |
| 2 | map_2 | Semantic | 709 | 0 | 0 | 82 | 928 |
| 3 | map_3 | Semantic | 493 | 0 | 0 | 61 | 930 |
| 4 | map_4 | Semantic | 336 | 0 | 0 | 34 | 930 |
| 5 | map_5 | Semantic | 559 | 0 | 0 | 60 | 930 |
| 6 | map_6 | Semantic | 2005 | 0 | 0 | 95 | 930 |
| 7 | map_7 | Semantic | 767 | 0 | 0 | 82 | 928 |
| 8 | map_8 | Semantic | 807 | 0 | 0 | 66 | 928 |
| 9 | map_9 | Semantic | 724 | 0 | 0 | 97 | 930 |
| 10 | map_10 | Semantic | 398 | 0 | 0 | 103 | 933 |
| 11 | map_11 | Semantic | 261 | 0 | 0 | 85 | 935 |
| 12 | map_12 | Semantic | 293 | 0 | 0 | 78 | 935 |
| 13 | map_13 | Semantic | 407 | 0 | 0 | 35 | 937 |
| 14 | map_14 | Classic | 59 | 0 | 57 | 26 | 933 |
| 15 | map_15 | Classic | 228 | 0 | 224 | 44 | 935 |
| 16 | map_16 | Classic | 2710 | 0 | 2703 | 48 | 939 |
| 17 | map_17 | Classic | 2728 | 0 | 2722 | 45 | 939 |
| 18 | map_18 | Classic | 126 | 0 | 120 | 44 | 937 |
| 19 | map_19 | Classic | 136 | 0 | 130 | 20 | 935 |
| 20 | map_20 | Classic | 237 | 0 | 234 | 58 | 937 |

**日志精简**: 每张 ~928-939 chars; 对比 RTT_LOG=1 时 map_1 = 50K chars/1060+ 行 (记忆 `sdbg-serial-capture-pipeline`), 精简 ~98%。

## 关键发现: 膨胀消除

对比 RTT_LOG=1 (业务日志在 solve 计时区内打印, 膨胀 elapsed_ms) 与本实验 RTT_LOG=0 + rt_kprintf (真实算法耗时):

| map | RTT_LOG=1 (膨胀) | RTT_LOG=0 (真实) | 膨胀倍数 |
|-----|-----------------|------------------|---------|
| map_1 | 5404ms | 1207ms | 4.5× |
| map_6 | 13213ms | 2005ms | 6.6× |

真实值与历史基线吻合:
- map_1 = 1207ms ≈ 记忆 `sdbg-serial-capture-pipeline` "旧 O档基线 1232ms"
- map_16/17 = 2710/2728ms ≈ 记忆 `solver-bench-baseline-20-maps` "~2900ms (Classic + Hungarian 频次放大)"

印证记忆 `sdbg-serial-capture-pipeline` 警告: RTT_LOG=1 时 elapsed_ms 被串口打印膨胀 (50K chars @ 115200baud ≈ 4.3s 纯传输), 不能反映真实算法性能。本实验通过 RTT_LOG=0 + rt_kprintf 性能指标, 拿到真实非膨胀耗时。

## 语义说明

- **Semantic 图 (map_1-13)**: `build_ms=0 core_ms=0` — Semantic 路径不走 classic build/core, 仅 `TOTAL elapsed_ms` 有意义
- **Classic 图 (map_14-20)**: `core_ms` 有值 (Classic solve 核心耗时), `build_ms=0` (build 未单独计时)

## sdbg_solve 输出样本 (1.txt, map_1)

```
msh >sdbg_solve
msh >[SDBG] Solving map 0 in dry_run mode ...
[SDBG] Reusing shared semantic observation planner in dry_run solve ...
[SDBG] Solve ended. Replay frames: 93, moves: 92
[SDBG] Use 'sdbg_step' to step, 'sdbg_auto' to auto-play
[SDBG] TOTAL elapsed_ms=1207 (dry_run end)
[SDBG]   build_ms=0 core_ms=0 (N/A)
```

## 结论

RTT_LOG=0 骨架下 sdbg 链路功能正常, 性能指标 (elapsed_ms/build_ms/core_ms) 通过 `rt_kprintf` 保留打印, 拿到真实非膨胀算法耗时。`RTT_LOG_ENABLED` 作为精简开关精简业务日志, 性能诊断信息独立保留——与 `fault_monitor`/`solver_debug` 等模块的 `rt_kprintf` 策略一致。

## 相关记忆

- `sdbg-serial-capture-pipeline-20260705` — 脚本与 RTT_LOG=1 膨胀警告
- `rtt-log-enabled-unified-switch-20260704` — RTT_LOG_ENABLED 统一开关
- `keil-cli-build-flash` — UV4 命令行编译/烧录
- `solver-bench-baseline-20-maps-20260626` — 20-map 真实性能基线
- `diagnostics-via-frame-postprocess` — sdbg_info 后处理真实性能评估
