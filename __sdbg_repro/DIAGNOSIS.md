# map_6 求解失败诊断

## 结论(先说)

**失败的根因不在 51d1d65 引入的 A* best-g 重入队/代价宏,而是在高层
classic_solve_greedy 缺少 "buffer move"(暂存推)能力**。

map_6 中 4 个箱子中两个 (6,6) 和 (6,7) 在初始状态下被完全锁死——
四周要么是墙要么是其他箱子,无法直接推向任何目标。它们的解法是:
先把 (6,7) 向上推到 (5,7) 作为"暂存位"(buffer),让出 (6,7) 这个格子,
(6,6) 才能向右推,最后 (5,7) 再推向 (3,8)。但 classic_solve_greedy 只
做"直接推箱到目标"的 Hungarian 分配,完全没有 buffer 推的兜底,所以
推完 2 个能直接推的箱子后,剩 2 个被卡的,1-step lookahead 报
"infeasible",随即 `CLS_ERR_NO_ASSIGNMENT` 退出。

> **重要**: 这个 bug 在 7e8e243(51d1d65 之前一版)就已经存在——`find_buffer_move`
> 一直被绑在 semantic 模式的 Phase 2 里(`game_mode != 0` 的分支,见
> `semantic_solver_port.cpp:7219`),classic 分支(`game_mode == 0` 走
> `classic_solve_phase2 → classic_solve_greedy`)从来没用过它。
> 所以"昨天还能跑"很可能是测了别的图(`debug5.log` 记录 map_2 是 GREEDY_OK 的),
> 那些图的箱子都不需要 buffer 推。

## 地图状态(0-indexed)

```
   0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5
0  # # # # # # # # # # # # # # # #
1  # - - - - - # # # # - - - # # #
2  # - - - - - # - - # - # - - - #
3  # - - - - - # - . - - # # - - #
4  # - # - - - - $ . - - # # # - #
5  # - - # # # # - . $ - # - - - #
6  # - - # - - $ $ . # # # - - @ #
7  # - - # - - - - - # - - - - - #
8  # - - # # # # # # # - - - - - #
9  # - - - - - - - - - - - - - # #
10 # - - - - - - - - - - - - - - #
11 # # # # # # # # # # # # # # # #
```

- Player: (6, 14)
- Boxes: (4, 7) (5, 9) (6, 6) (6, 7)
- Targets: (3, 8) (4, 8) (5, 8) (6, 8) — 列 8 的一条竖线

## 为什么 A* 跑得通但高层失败

我先把 A* 单跑了一遍(用 Python 复刻 best-g 新版和 visited bool 旧版,见
`__sdbg_repro/repro_a_star.py`),结果(每对 box→target 单独 A*):

```
Box (4, 7) → (3, 8): OK   (4, 7) → (4, 8): OK   (4, 7) → (5, 8): OK   (4, 7) → (6, 8): OK
Box (5, 9) → (3, 8): FAIL (5, 9) → (4, 8): FAIL (5, 9) → (5, 8): OK   (5, 9) → (6, 8): OK
Box (6, 6) → ANY:  FAIL(iters=1, max_open=1) ← 初始状态 4 个方向全被卡
Box (6, 7) → ANY:  FAIL
```

也就是说 A* 本身没坏——给定正确的 (box, target) 配对和正确顺序,它
能解。问题在于 Hungarian 在初始状态下不知道"先推 (6,7) 到 (5,7) 再
让 (6,6) 推 (6,8)"这种链式依赖。

我跑了一份 Python 全局解(纯 A* 不带 Hungarian,57 步),关键路径是:
- 推 (4,7) ←→ 来回搬到 (4,8) target
- 推 (6,7) 上 → (5,7) ← **buffer 推**
- 推 (6,6) 右 → (6,7) → (6,8) target
- 推 (5,7) 上 → (4,7) → (3,8) target
- 推 (5,9) 左 → (5,8) target

## C++ 侧日志如何对应

```
[SDBG] Subtask FAIL: iters=1, max_open=1  ← (6,6)/(6,7) 直接 A* 失败,无后继
[SDBG] Subtask OK: iters=14, max_open=9   ← (4,7) 推成功
...
[CLASSIC-LA] cand box=(5,8) tgt=(4,9) now=33 total=999999 best=999999
                                       ↑ cost_now 33 正常
                                              ↑ total=INF 因为 1-step lookahead
                                                推完这个箱子后剩下 3 个箱子仍
                                                含 (6,6)/(6,7) INF 项,Hungarian
                                                报 infeasible
```

## 修复方向(按推荐度排序)

### 方案 A:Classic 分支加 buffer 推兜底(最直接,推荐)

照搬 semantic 模式里 `find_buffer_move` 的逻辑:
1. 经典贪心循环结束、`best_b == -1` 时,先扫一遍 cost 矩阵找"所有目标
   都 INF"的"stuck box"。
2. 对每个 stuck box,扫它的 4 邻居:
   - 如果邻居被另一只箱子占着,尝试用 `solve_subtask_by_pos` 把那只
     箱子推到"既不是目标又不是死胡同"的中转格(buffer_pos)。
   - 推完一个 buffer 之后,continue 到主循环,代价矩阵会重建,stuck
     box 此时大概率就有解了。
3. 抗回环:用 `last_buffer_id / last_buffer_from` 抑制死循环。

伪代码:
```cpp
if (best_b == -1 || best_cost >= CLASSIC_INF_COST) {
    // 现有 bomb unblock / safety net 保持不变
    if (classic_try_buffer_unblock(box_indices, nb, tgt_indices, nt)) {
        continue;
    }
    g_classic_error_code = CLS_ERR_NO_ASSIGNMENT;
    return false;
}
```

`classic_try_buffer_unblock` 实现要点:
- 找 stuck box:遍历 `(b, t)` 对,记下全 INF 的行(箱子)。
- 拿到这只 stuck box 后,扫它的 4 邻居找被另一只箱子占的位置。
- 对那只"挡路的箱子",在它的 4 邻居里找一个"非目标、非死胡同、
  离 stuck box 较近"的 buffer_pos。
- 用 `solve_subtask_by_pos(blocker_pos, buffer_pos)` 验证 A* 真能推。
- 找到了就 `execute_plan_step_by_step`,更新 `set_box_pos`,让主
  循环重建 cost 矩阵。

实现上可以参考 semantic 的 `find_buffer_move`(行 4421)但要去掉
semantic-only 的 mapping/on_target 检查。

### 方案 B:2-step lookahead(收敛面大,不推荐优先)

把 1-step 变 2-step 匈牙利——能识别"先推 A 才让 B 可行"的链。但
状态空间会爆(`O(N!)` 数量级),不实用,除非 N≤3 时才安全。
map_6 恰好 N=4,4 箱 4 标——很可能超时,RT1064 上算力有限。

### 方案 C:预分析 push-order 偏序图(优雅但工程量略大)

进入主循环前:
1. 对每对 (box, target) 跑一遍 `solve_subtask_by_pos`,把 INF 项记下。
2. 建偏序图:若 box B 现在推不动、但 B 占用格(6,7) 阻挡了
   box A 推某方向,加边 B → A(B 必须先于 A)。
3. 拓扑排序得到合法 push 顺序;Hungarian 在此约束下做匹配。

工程量比方案 A 大,需要重写 Hungarian 的边权+约束,边际收益不如 A。

## 验证手段

短期(测本次修复):
- `sdbg_load 5` + `sdbg_solve` —— 应得 GREEDY_OK,Replay 帧 ~60 步
- 串口里 `Subtask FAIL: iters=1, max_open=1` 应大幅减少或消失
- 不应该再有 `[CLASSIC-LA] cand ... total=999999` 这种 1-step 报
  infeasible 的条目(2 个 box 推完 1-step 仍 infeasible 是正常,但
  最终应该走出 buffer 推让 Hungarian 重做)

中期:
- 把 `__sdbg_repro/check_map6.py` 的解法路径跟 sdbg 回放对比
- 跑 map_box ~ map_8 全套,确认不退化

## 我验证出来的"昨天的 commit 之前"是不是能用

不能。我对比过 7e8e243 和 51d1d65 的 `classic_solve_greedy` 主体
逻辑,以及 `any_stuck` 提前检测、bomb unblock、lookahead fallback
全部一致。51d1d65 的核心改动(best-g 重入队、PLAN_COST_* 宏、
闭包推断)只影响 A* 内部代价语义和 Semantic 模式分派,不影响
经典模式的高层分派。所以"昨天能跑"几乎肯定是测了别的图
(`debug5.log` 明确显示 map_2 走的就是 GREEDY_OK),或者当时 map_6
的箱子初始位置不同。
