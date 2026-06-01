# Changelog

## 3046fcf — 2026-06-01

### 状态
解决意外出现的路径规划死锁问题(经典 + 语义模式的 caged box 链式锁死),`classic_try_buffer_unblock` 模式无关兜底上线。

### 表现
- Classic(无 bomb):表现良好,达到基本理想状态
- Semantic(无 bomb):表现良好,达到基本理想状态
- Bomb 元素地图:基本恢复到两天前原有水平,但仍未彻底完善

### 已知问题
- map_3(`#if 1` 块):推箱顺序有点奇怪,不是最优解,等用户后续修复
- map_4(Bomb):不懂推动第二个炸弹为剩余推箱子任务创造路径,待修复

### 相关 commit
- 3046fcf feat(solver): classic_try_buffer_unblock 兜底 caged box 链式锁死 + 启用经典地图
- 51d1d65 opt(semantic): A* best-g 重入队 + 语义闭包推断 + 运动参数整定
