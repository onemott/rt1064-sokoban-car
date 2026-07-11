# 相对跟踪删除与 Phase 3 Pending 吸收设计

## 目标

1. 物理删除未参与正式比赛控制的目标相对跟踪链：`TRACK/CHECK/CLEAR_TARGET`、独立 `CAR/VEC/TGT/DT`、MCU 相对观测融合及手机 `#CAR#`。
2. 完整保留全局定位链 `ABS:row,col;CAR:r,c;DT;CONF;CRC;SQ`，其中 ABS 是 1 基浮点格，内嵌 CAR 是 0 基整数格。
3. Phase 2 完成后，直接绝对返航吸收尚未执行的 margin recenter，不再先驶回旧整数格中心。

## 删除边界

保留：MAP、ABS、ABS 内嵌 CAR、CSTAT、ADIAG、ABSBREAK、分类 UART4/UART5、`#POS#`、视觉分段引导。

删除：OpenART 的目标状态和相对向量输出；MCU 的目标协议、相对快照、VEC 滤波、CHECK 回包、运行时相对开关；手机 `#CAR#` 协议与双定位模式。

## Phase 3 事务

当前直接返航使用 1 基浮点 dock 绝对目标，并从最新 ABS 计算运动，因此不依赖整数 `player` 作为物理起点。Phase 3 在直接返航前将有效且未失败的 pending 标记为被绝对目标吸收并清除，不执行回中心动作。若 pending 曾经 flush 失败，则继续中止，避免掩盖真实执行故障。

当 `ENABLE_RETURN_OBSTACLE_AVOID=1` 时，BFS 仍从整数 `player` 规划，必须保留物理回中心；吸收逻辑只用于当前 `ENABLE_RETURN_OBSTACLE_AVOID=0` 的直接绝对返航。

## 比赛前提

每关任务完成后，地图内墙体全部消失，因此正式 Phase 3 不需要对返航直线做墙体绕行。该规则写入项目比赛文档，避免后续把直接返航误判为缺少避障。

## 验证

- `rg` 确认正式源码不存在独立 CAR/VEC、TRACK/CHECK/CLEAR_TARGET、`#CAR#` 旧符号。
- `rg` 确认 ABS parser、ABS snapshot 和 ABS 内嵌 CAR 字段仍存在。
- 静态核对 Phase 3 直接分支先吸收 pending，再调用唯一 dock 绝对目标。
- `git diff --check`，OpenART Python 语法检查，Android debug 构建。
