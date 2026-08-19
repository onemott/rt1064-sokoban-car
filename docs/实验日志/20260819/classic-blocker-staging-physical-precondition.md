# Classic blocker staging 物理前置修复

日期：2026-08-19

分支：`codex/vision-cost-only`

定向地图：`map_m3` (registry index 27)

## 现象与根因

故障轨迹把同一箱从 `(4,4)` 推到 `(4,9)`，完成另一个 blocker 后又反推到
`(4,6)`，再经 `(2,6)` 绕行。板端定点探针确认这是 progress-prefix 候选：
staged box=3、target=1、blocker=4、blocker target=0。

候选几何认为 blocker `(5,9)` 移走后，箱可从 `(4,9)` 向 `(3,9)` 做一次
目标缩短推送；但 `(3,9)` 是墙。旧代码只验证曼哈顿方向，没有验证这一承诺
动作的物理目的格，因此把不可兑现的 staging 链纳入评分并优先执行。

## 通用修复

`classic_progress_staging_next_push_is_usable()` 统一验证 staging 后第一推：

- 目的格在地图内部；
- 目的格不是墙；
- 当前没有箱或炸弹占用；
- 非目标死角不可进入，目标死角仍合法。

检查放在全部 blocker staging 候选的统一生成点。未修改地图、固定坐标、权重、
搜索深度、Hungarian、运动参数、Bomb 语义或统一执行器。

## 最终路径审查

`map_m3` 最终 8 条箱轨迹：

```text
a (2,9)  -> (2,14)
b (3,7)  -> (3,8)
c (3,12) -> (1,12) -> (1,13)
d (4,4)  -> (4,3)  -> (8,3)  -> (8,9)
e (5,9)  -> (6,9)  -> (6,13) -> (5,13)
f (7,7)  -> (7,8)  -> (1,8)  -> (1,14)
g (8,12) -> (8,10)
h (9,12) -> (9,10)
```

逐帧确认 8 个不同目标全部消费，无反推折返、斜向 PUSH、多对象同帧、墙差分异常、
车辆不连续或同向 PUSH 拆分。最终为 104 格、41 次方向变化、42 moves、2359 ms；
故障版为 155 格、69 次方向变化、70 moves。

## 回归

- Classic 固定顺序 `0..12,24..28`：18/18 `YES`，全部活动箱清零，违规 0；
  总距离 2166、moves 870、方向变化 843，平均 4111.1 ms，最大 index 3 为 11650 ms。
- 对比同一修复前批次：17 图距离不变；只改善 index 27，`155 -> 104`。
- Semantic `map_44`：YES，128 格，71 moves，1 次合法爆炸，违规 0。
- Bomb `map_44`：YES，128 格，71 moves，1 次合法爆炸，违规 0。
- 一次随机固定 Semantic 样本：index 14 `map_t0`，YES，163 格，96 moves；
  canonical SHA 与既有基线相同。其 closure 批量推断仍触发检查器 5 条 observation
  标注提示，未重抽；本轮 Classic-only 分支没有改变该路径。

## 构建

```text
Program Size: Code=636516 RO-data=41652 RW-data=1632 ZI-data=14448868
0 Error(s), 0 Warning(s)
AXF SHA-256: 1CEE6D6FF9CD713B1F55FCF707993156C6815CE94666EA7912C9FB2C8C913D03
```

下载日志包含 `Erase Done`、`Programming Done`、`Application running` 和
`Flash Load finished`。20/20 C++ host tests、13 项源码检查及 `git diff --check`
通过。
