# 视觉 ABS col 方向 0.37 格系统偏差 — 调查笔记

## 1. 背景

- **发现时间**：2026-06-01
- **来源**：审查速度策略时分析 `一次完整的运行debug.log`（5/27 那次完整跑图）
- **关联 commit**：`0e96af7` chore(motion): 速度策略一轮清理

在视觉引导 N 段式闭环的 log 中观察到一次 force pass 失败，根因不在策略侧而
在视觉侧。先记下问题特征和候选排查路径，等下一轮专门处理。

## 2. 现象

### 2.1 触发场景

唯一一次 force pass 出现在 `target=(8, 11)` 的段 2：

```
[VIS_GUIDE] seg1: abs=(8.27,11.07) diff=(0.27,0.37)
[VIS_GUIDE] seg2: abs=(8.27,11.07) diff=(0.27,0.37)
[VIS_GUIDE] seg2: abs_pos=(221.40,165.40)cm scale=0.75 target=(215.85,161.35)cm
[VIS_GUIDE] seg2: seg_result=REACHED
[VIS_GUIDE] seg2 post-check sample1  seq=5100 diff=(0.27,0.37) hits=0/1
[VIS_GUIDE] seg2 post-check sample2  seq=5104 diff=(0.27,0.37) hits=0/1
[VIS_GUIDE] seg2 post-check sample3  seq=5106 diff=(0.27,0.37) hits=0/1
[VIS_GUIDE] seg2 post-check sample4  seq=5110 diff=(0.27,0.37) hits=0/1
[VIS_GUIDE] seg2 post-check sample5  seq=5112 diff=(0.27,0.37) hits=0/1
[VIS_GUIDE] seg2 post-check sample6  seq=5116 diff=(0.27,0.37) hits=0/1
[VIS_GUIDE] seg2 post-check sample7  seq=5120 diff=(0.18,0.37) hits=0/1
[VIS_GUIDE] seg2 post-check sample8  seq=5124 diff=(0.18,0.37) hits=0/1
[VIS_GUIDE] seg2 post-check sample9  seq=5130 diff=(0.46,0.37) hits=0/1
[VIS_GUIDE] seg2 post-check sample10 seq=5134 diff=(0.09,0.37) hits=0/1
[VIS_GUIDE] seg2 stable review result=NOT_REACHED ...
[VIS_GUIDE] seg2 done, no segment budget left after stable review, force pass
       remain=(0.09,0.37) valid=1
```

### 2.2 关键特征

- **row 偏差**在 0.09 ~ 0.46 之间正常波动（视觉噪声 + 编码器漂移正常范围）
- **col 偏差**恒定 0.37，10 帧内**纹丝不动**
- 这是**系统偏差**（bias），不是随机噪声
- 触发位置大致在地图 `(8, 11)` 附近（grid 坐标系），车体当前全局坐标 ≈ (221, 165) cm
- 段 2 scale = 0.75（旧值；当前 h 文件已改成 0.6）也无济于事 ——
  段 2 步长约 (−5.5, −4.0) cm，车到位后 ABS 仍然报 col 偏差 0.37

## 3. 为什么不是策略问题

| 候选 | 验证 | 结论 |
|---|---|---|
| 段 2 步长不够 → ARRIVAL_2 (0.25 旧) 仍超 | scale 0.75 步长 5cm+ | ❌ 步长已足够 |
| ARRIVAL_2 阈值过严 | 0.25 格即 5cm，col 0.37 ≈ 7.4cm | ❌ 不是阈值问题，是偏差本身 |
| cluster / jump 门限 | 0.37 在 cluster_max=1.5 内 | ❌ 不是门限问题 |
| 段数不够 | log 没触发 max iterations | ❌ 不是段数问题 |
| 视觉 ABS col 偏差系统性 = 0.37 | 10 帧每帧 col 误差恒定 | ✅ **这就是根因** |

任何 SCALE_/ARRIVAL_ 调参都修不了这个。这是视觉侧固定 offset 漏到了闭环里。

## 4. 候选原因（按概率排序）

### 4.1 OpenMV 标定偏差（最可能）
- ABS 用的是 OpenMV 视觉端给的绝对网格坐标
- 标定在某些相机角度 / 距离 / 光照下精度下降
- `(8, 11)` 位置可能正好处于 OpenMV 视野的某个边缘区域，标定残差大
- 验证方式：手动把车开到地图 `(8, 11)` 附近，**让车静止不动**连续采 100 帧 ABS，
  看 col 偏差的均值和标准差。如果均值 = 0.37、stddev < 0.05，是固定 bias
  （标定问题）；如果均值 = 0.37 但 stddev 也 ≈ 0.37，是噪声问题

### 4.2 AprilTag 中心点提取偏差
- 某些斜入射角下 AprilTag 角点检测有系统性偏移
- 与 4.1 区分：把车**原地旋转 90°** 看 col 偏差是否变成 row 偏差；
  如果是 → 相机坐标 vs 网格坐标的旋转变换有问题

### 4.3 视觉向量滤波带宽不足
- `VISUAL_VEC_FILTER_ALPHA = 0.40`（motion_model.h:69）
- 实现确实是**标准 EMA**：`err += α * (raw - err)` 等价于 `err = (1-α)*err + α*raw`（motion_model.c:349-361）
- 稳态行为：跟踪恒定 bias → 输出该 bias；跟踪白噪声 → 输出 noise × sqrt(α/(2-α))
- 时间常数 τ = -1/ln(1-α) ≈ 1/α（小 α 近似）—— **之前的 "≈ 2.5 帧 ≈ 50ms" 是错的**，
  那是按"τ = α * 帧时间"算的，正确的是 τ ≈ 1/α 帧；50ms 是假设视觉帧 20ms 的推算，
  实际视觉帧 dt 测出来再重新估算
- **关键事实：EMA 治不了系统偏差**——稳态输出 = bias。本 case 的 0.37 就算滤波到天荒地老也修不掉
- 治"缓慢漂移"需要 KF 或 2 阶低通（增加状态量或阶数），不是调 α 能解决的
- 验证方式：开 `VIS_GUIDE_DEBUG_PURE_MODE` 跑长距离，看 col 偏差是否随时间累积
  （如果恒定 0.37 → 4.1/4.2 仍最可能；如果随时间从 0.0 漂到 0.37 → 4.3 命中）

### 4.4 ABS 协议解析偏差（可能性低）
- 协议解析时 row/col 字段误读
- 验证方式：把 OpenMV 发的原始 ABS 帧 dump 出来手算

## 5. 排查计划（下一轮执行）

1. **静态偏差测试**（最先做，最便宜）
   - 让车**完全静止**在已知网格 `(R, C)` 上
   - 持续采 200 帧 ABS
   - 统计 row/col 偏差的 mean / stddev / max
   - 如果 mean 接近 0 → 4.1 排除；接近 0.37 → 4.1 确认

2. **方向旋转测试**
   - 同样的车体位姿，但让车**原地旋转 90° / 180°**
   - 看 col 偏差是否变成 row 偏差
   - 变 → 4.2 确认；不变 → 4.1 仍可能

3. **时间稳定性测试**
   - 持续让车在 (8, 11) 附近走 5 分钟
   - 看 col 偏差是恒定 0.37 还是随时间漂移
   - 漂移 → 4.3 确认；恒定 → 4.1 确认

4. **几何相关性测试**
   - 把车开到 (2,2), (5,5), (8,8), (12,12) 四个角点附近
   - 看 col 偏差是否随 (row, col) 位置变化
   - 随位置变 → 标定矩阵有问题；恒定 → 相机 mount offset 偏差

## 6. 修复方向（仅记录，暂不动手）

排查确定根因后再选：

| 根因 | 修复 |
|---|---|
| 4.1 标定偏差 | 在该工况附近重新标定 OpenMV；或在视觉引导里把偏差大的网格列出来降低 confidence |
| 4.2 AprilTag 角度 | 检查 tag_size / 相机分辨率 / 镜头畸变参数 |
| 4.3 视觉端缓慢漂移 | EMA 不够用，要上 KF 或 2 阶低通；纯调 α 没用（稳态输出 = bias） |
| 4.4 协议解析 | 走 OpenMV 端排查 |

兜底修复（与根因无关）：

- 视觉引导 stable review 接受门限放宽：把 `VIS_GUIDE_POSTCHECK_CLUSTER_MAX_GRID` 从 1.5 调到 2.0，
  让 0.37 的 col 偏差能容忍
- 单独写一个 `visual_col_bias_correction_cm` 全局变量，在该地图列做 col 单边补偿

## 7. 状态

- [ ] 静态偏差测试（排查 4.1）
- [ ] 方向旋转测试（排查 4.2）
- [ ] 时间稳定性测试（排查 4.3）
- [ ] 几何相关性测试（辅助定位）
- [ ] 根因确认
- [ ] 修复方案选定 + 上板验证

**Owner**: 下一轮
**Priority**: 中（不影响正常运行，仅在 (8, 11) 附近偶发 force pass）
**相关 log**: `一次完整的运行debug.log`（已存仓库根，未入库）
