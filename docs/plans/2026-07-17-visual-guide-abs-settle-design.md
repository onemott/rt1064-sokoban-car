# 视觉引导段前 ABS 判稳设计

## 目标

在 `VIS_GUIDE_POSTCHECK_ENABLED=0` 时，不把 `move_to_position_internal()` 返回
`MOVE_RESULT_REACHED` 等同于视觉地图坐标已经停稳。下一动作移动前先按新序号 ABS
判断视觉坐标连续稳定，再用最后一帧做视觉锚定；不执行目标命中、observer、jump、
cluster 或段后到位复检。

## 判稳状态机

段前循环每 `VIS_GUIDE_PREMOVE_ABS_SETTLE_POLL_MS=10ms` 轮询一次，但重复 `seq`
不计入判稳。第一份有效、解析成功且未超龄的快照只建立序号和坐标基线；后续仅处理
更大 `seq` 的合格快照。

相邻新帧 row/col 单轴差都不超过
`VIS_GUIDE_PREMOVE_ABS_SETTLE_DELTA_MAX_GRID=0.10格` 时保持当前稳定窗口；任一轴超限
时，以当前帧重新开始稳定窗口。连续达到
`VIS_GUIDE_PREMOVE_ABS_SETTLE_STABLE_MS=400ms` 后，锁存最后一帧并交给原目标计算、
`pose_observer_reset()` 和里程计移动链。

## 超时模式

`VIS_GUIDE_PREMOVE_FRESH_ABS_WAIT_FOREVER_ENABLED=0` 时，整个视觉判稳等待最多
`VIS_GUIDE_POSTCHECK_HARD_TIMEOUT_MS=1500ms`；超时不报复检失败，回到当前可用 ABS 的
原视觉锚定链。该宏设为 `1` 时删除 1500ms 截止，持续等待视觉 ABS 判稳。

`VIS_GUIDE_POSTCHECK_ENABLED=1` 时，段前判稳变量、循环、日志和计算全部由预处理器
删除，原完整段后 post-check 保持不变。

## 配置边界

最终配置包含用户当前未提交选择 `VIS_GUIDE_POSTCHECK_ENABLED=0`。本次新增的 10ms、
0.10格和 400ms 均为用户明确给定值，其中 400ms 使用独立宏，便于后续板测修改。
