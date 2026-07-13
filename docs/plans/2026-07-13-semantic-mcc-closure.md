# 语义 MCC 闭包完善（区赛布局自适应）

> 日期: 2026-07-13  
> 范围: Phase 1 语义观察闭包 + 目标布局启发  
> 原则: **轻量、安全、不降既有性能、不破坏既有功能**；感知噪声暂不建模（不存在 6/9 颠倒）。

---

## 0. 背景

当前 `apply_semantic_closure_inference()` 有两条路径：

1. **pair-count**：`sum(max(box_obs,tgt_obs)) == n` 时，对“只缺一个 slot 的一侧”批量补全 —— 正确但覆盖不全。
2. **residual pair**：意图补“最后 1 箱 + 1 目标”，但条件 `observed_total >= 2n-1` 与 `u_b=u_t=1` 互斥（此时 `observed=2n-2`），**死分支**。

`ENABLE_SEMANTIC_OBSERVE_SKIP` 文档写了“可省最后 1~2 点”，但 `skip_inference` 规划路径当前无写入点，实际只靠闭包函数补 ID。

区赛任务（见 `docs/competition-brief.md`）：

- 科目二：目的地**可能**并列一排，也可能随机摆。
- 箱 A–J ↔ 数字 0–9 固定配对；本局 n 箱 = n 目标，ID 集合可稀疏。
- 地图文本在发车后可得，**可从 targets[] 几何判断布局**。
- 错配 +30s/箱；闭包只允许**观测正确时在所有相容世界中成立**的强制。

---

## 1. 目标

| 目标 | 说明 |
|------|------|
| 正确 | 观测为真时，强制结论在所有相容完成中成立；冲突仍 reopen |
| 更全 | 覆盖 residual 最后一对、单侧全集钉死 M、既有 pair-count |
| 布局自适应 | 地图解析后检测目标是否共行/共列；并列时观察序偏向先扫目标 |
| 不降性能 | 闭包 O(n+10)；不引入搜索；不改变 Phase2/A*/执行器 |
| 不破功能 | Classic / Bomb / interleave 门控 / reopen / Phase2 硬闸保持 |

**明确不做**：未唯一时猜 ID；改运动参数；改感知重试策略。

---

## 2. 多重集合基数闭包（MCC）规则

记：

- `n` = active boxes = available (non-consumed) targets
- `b[k], t[k]` = 已 verified 的箱/目标 slot 计数（k=0..9，A↔0）
- `u_b, u_t` = 未 verified 的箱/目标数
- `min[k] = max(b[k], t[k])`

### R1 pair-count（保留）

若 `sum(min) == n`：本局 multiset `M[k]=min[k]` 已确定。  
若未验箱的缺口只落在**唯一** slot → 全部未验箱强制为该 slot。目标侧对称。

### R2 residual pair（修复）

若 `u_b == 1 && u_t == 1` 且对所有 k 有 `b[k] == t[k]`（已观察两侧平衡）：

- 最后一箱与最后一目标**必须互配**
- 合成同一未使用 slot（与现逻辑一致）
- **删除**错误的 `observed_total >= 2n-1` 门槛

若 `u_b==u_t==1` 但计数不平衡：不走 R2；若 `sum(min)==n` 则走 R1 分别补两侧。

### R3 单侧全集钉死 M（新增，安全）

若 `u_t == 0`（所有可用目标已 verified）：`M[k]=t[k]`。  
对箱侧：缺口只在唯一 slot 时批量强制未验箱。  
若 `u_b == 0` 对称处理目标侧。

> 注：当一侧已全观察时，`sum(min)` 未必立刻等于 n（另一侧可能还空），R3 补的是 R1 触发前的“M 已由一侧唯一决定”情形。

### 冲突

`sum(min) > n` 或 verified 后两侧 slot 计数不闭合 → 既有 `reopen_semantic_closure_conflicts()`，不改阈值语义。

### 门控（不改）

- Phase1 退出 / Phase2 入口：`semantic_verified_counts_closed()`
- interleave 推箱：闭包未闭 → defer
- `SEMANTIC_OBSERVE_MAX_RETRIES` reopen 上限

---

## 3. 目标布局检测与观察启发

### 3.1 检测（地图解析后一次计算）

对所有 `targets[i]`（含后续 consumed 前的初始集合）：

- 若 `target_count <= 1` → `SEMANTIC_TARGET_LAYOUT_TRIVIAL`（无特殊启发）
- 若全部 `pos.x` 相同 → `SEMANTIC_TARGET_LAYOUT_ROW`（并列横排）
- 若全部 `pos.y` 相同 → `SEMANTIC_TARGET_LAYOUT_COL`（并列竖排）
- 否则 → `SEMANTIC_TARGET_LAYOUT_RANDOM`

可用宽松判定：允许“至少 2 个目标且全部共行/共列”。

### 3.2 观察排序（仅 Phase1 `plan_rank` 轻权重）

**不改** BFS / enroute / current-observable 优先级结构，只在 `plan_rank` 加小偏置：

| 布局 | 当仍有未验目标 | 当目标已全部 verified |
|------|----------------|------------------------|
| ROW/COL | 目标候选 rank 优于箱（固定小偏置，不压过 path_cost 主项） | 恢复默认（可略偏箱，因推箱起点） |
| RANDOM / TRIVIAL | 保持现有：小权重偏箱 + path/object_cost | 不变 |

主排序键仍是：

```
object_path_cost * 1e6 + path_cost * 1e3 + retry_penalty + side_bias
```

布局偏置只动 `side_bias` 量级（0/1 或几十），**不得**改变可达性判定，不得跳过观察点。

---

## 4. 代码改动点

| 文件 | 改动 |
|------|------|
| `semantic_solver_port.h` | 更新 `ENABLE_SEMANTIC_OBSERVE_SKIP` 注释；声明布局 enum/成员与检测 helper；闭包相关注释对齐 MCC |
| `semantic_solver_port.cpp` | `parse_map` 后检测布局；重写/扩展 `apply_semantic_closure_inference`；`plan_rank` 布局偏置；日志 `[OBS-CLOSURE]` / `[OBS-LAYOUT]` |
| `docs/plans/2026-07-13-semantic-mcc-closure.md` | 本文 |
| `docs/competition-brief.md` | 科目二布局：区赛可能并列或随机，代码按地图检测 |
| `CHANGELOG.md` | 顶插一条 |

**禁止改动**：`*_PCT` / PID / `MAX_ACC_*` / 运动参数；`execute_plan_step_by_step` 控制流；Classic 主路径；Bomb 决策阈值。

---

## 5. 正确性核对

1. **R2**：n=3 看了 2 箱+2 目标且两侧计数平衡 → 第 3 对合成，Phase1 可结束。  
2. **R1**：重复类（如两箱 A）在 `sum(min)=n` 时仍只补唯一缺口 slot。  
3. **R3**：3 目标全看完、0 箱 → 不强制；看完 2 箱且缺口唯一 → 第 3 箱强制。  
4. **布局**：横排目标 map 上 Phase1 优先选目标（在 path 相近时）；随机 map 行为与改前一致（side_bias 同旧）。  
5. **冲突**：错 ID 导致 slot 不平衡 → reopen，不推箱。  
6. **Classic**：不进语义闭包路径。

---

## 6. 性能

- 闭包：O(box_count + target_count + 10)，每轮 Phase1 调用 1–2 次  
- 布局检测：parse 时 O(target_count) 一次  
- 无额外堆分配、无搜索、不增加 subtask A* 次数

---

## 7. 回滚

单一逻辑函数 + rank 偏置；`git revert` 即可。布局检测失败默认 RANDOM = 旧行为。

---

## 8. 实现落点 (2026-07-13)

| 项 | 位置 |
|----|------|
| MCC R1/R2/R3 | `semantic_solver_port.cpp::apply_semantic_closure_inference` |
| SKIP=0 关闭合成 | 同上函数顶部 `#if !ENABLE_SEMANTIC_OBSERVE_SKIP` |
| 布局检测 | `detect_semantic_target_layout()`，构造里 `parse_map` 后调用 |
| plan_rank 偏置 | `plan_next_semantic_observation` 内 `prefer_targets_for_layout` |
| 成员/enum | `SemanticSolver::SemanticTargetLayout target_layout` |
| 文档 | `competition-brief.md` §2.1/§6.5/§7；`CHANGELOG.md` 顶条 |

**Codex 备注**: 计划用 `codex exec -m gpt-5.6-sol` 代写,因上游 `401 Unauthorized` 未跑通;本实现由会话 agent 按同一设计文档落地。
