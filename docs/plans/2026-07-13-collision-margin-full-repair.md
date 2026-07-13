# 碰撞距离机制全面修复方案

> **日期:** 2026-07-13
> **状态:** 方案（未实施）
> **基线 HEAD:** `af7ddbd`（yizhi 覆盖后的执行器 + MOVE→PUSH 合并）
> **权威语义参考:** `2f5e927`（B/D 闸门、C 作用域、path guard）
> **权威事务参考:** `ed861c1`（pending arm-merge / commit / solve 出口）
> **Phase3 吸收参考:** `a721c56` 设计 + 对应实现思路
> **前置调研:** 本会话 Type A/B/C/D 全链路对照（应有行为 vs HEAD）

---

## 0. 一句话

在**不改四个补偿数值、不碰运动/PID/规划算法、不削弱已有 MOVE→PUSH 合并**的前提下，把 yizhi 覆盖后丢失/退化的 **语义闸门 + 路径护栏 + 残差事务** 迁回唯一执行器 `execute_plan_step_by_step`，使 A/B/C/D 重新符合「迷宫不碰墙 / 过目标合法 / ID 配对 / 箱消失」的比赛语义。

---

## 1. 刀刃在哪（做什么 / 不做什么）

### 1.1 必须修（刀刃 · P0）

| ID | 缺口 | 为何是刀刃 |
|----|------|------------|
| **G1** | B/D 统一语义闸门 | 错 ID、过目标、TNT 误压入 → 直接违规则 |
| **G2** | C 仅转折点 + 正交 | 整前缀 +0.75 是迷宫贴墙主因之一 |
| **G3** | path guard（墙/箱/TNT/越界 + corner/entry） | 无护栏的 offset = 虚拟越墙风险 |
| **G4** | pending 事务（arm / commit / flush / solve 出口） | A/C/D 残差无人收 → 下一段起点漂 |
| **G5** | 删除 A 的 `2×margin` 二次后退 | 与 pending 冲突，多一次无用物理段 |

### 1.2 应修但可同批轻量带上（P1，仍在刀刃上）

| ID | 缺口 | 理由 |
|----|------|------|
| **G6** | A clamp / guard 纳入 TNT | 关 3 成本极低、与 G3 同函数 |
| **G7** | 零格 PUSH + 非零 margin 仍运动 | 合并边角，几行，避免 D 静默跳过 |
| **G8** | Phase3 直接 dock 吸收 pending | 关卡结束残差进返航；`ENABLE_RETURN_OBSTACLE_AVOID=0` 默认路径 |

### 1.3 明确不在本方案（防范围膨胀）

| 不做 | 原因 |
|------|------|
| 改 `OBSERVE/ B/ C/ D` 四个 float | 项目规则：参数仅用户改；先修机制 |
| 改 PID / profile / `MAX_ACC_*` / 视觉阈值 | 无关 |
| 改 Classic/Semantic/Bomb **规划**（匈牙利、lookahead、PreID、炸墙决策） | 补偿是执行层 |
| 恢复 Pure Pursuit | 已物理删除；正式唯一入口是 step-by-step |
| 重写 MOVE→PUSH 合并 | **保留** HEAD `final_move_push_merge`，只接闸门 |
| 打开 `OBSERVE_RECALIBRATE` 换新算法 | **关掉/掏空** 二次后退即可 |
| 主机仿真 / 车上脚本 | 项目约定不生成 |
| 大面积格式化 / 重命名无关符号 | 降低 diff 噪声 |
| 把 B 调成非 0 并「调优」 | B 保持 0；只恢复**入口**使未来可配 |

### 1.4 性能与行为不变性契约

| 契约 | 说明 |
|------|------|
| **热路径** | 不新增每 tick 工作；仅 plan 执行期每 action O(1)～O(guard 跨格数≤1) 判定 |
| **B=0 时** | 非送达 PUSH **字节级等价**现状终点（无额外 offset、无额外运动） |
| **无 margin 的 MOVE** | 与现状同路径：`vis_target` 整数格心 → 同一 visual float |
| **合并段** | 同向 MOVE→PUSH 仍一段物理移；只修正「是否加 D」 |
| **规划输出** | `raw_plan` / `optimizePathNodes` / reshape **不改算法** |
| **宏数值** | 四值保持 HEAD 当前字面量 |

---

## 2. 架构落点（最小挂载面）

```text
                    ┌─────────────────────────────┐
  Phase0/1 观察      │ final_offset → 末步 MOVE     │
  Classic/Sem/Bomb  │                             │
  plan ───────────►│ execute_plan_step_by_step    │◄── 唯一挂载面
                    │  · prepare pending           │
                    │  · C/B/D 闸门 + guard        │
                    │  · MOVE↔PUSH 合并(保留)      │
                    │  · visual float 一步到位     │
                    │  · commit / defer pending    │
                    └──────────────┬──────────────┘
                                   │
              solve() 外层 ─────────┴── flush 未提交 pending
              Phase3 dock ──────────── consume/absorb pending
```

**原则:** 所有补偿逻辑只进 `semantic_solver_port.cpp/.h` 的执行层；
`motion_model` / `speed_control` / OpenART / phone-debugger **零改动**。

---

## 3. 权威行为规格（验收用）

### 3.1 Type A（观察 +0.5）

| 项 | 规格 |
|----|------|
| 应用 | Phase0/1 末步 `final_offset`（保持） |
| 安全 | past：墙/越界/活动箱/**TNT** → margin 0 |
| 善后 | 应用成功后 `defer(center=observe, dir=回格心, tag=observe)` |
| 删除 | `execute_observe_back_up` 调用路径；函数可留空壳返回 true 或 `#if 0` 保留符号避免大删调用点噪音，**行为必须 no-op** |
| 禁止 | 任何 `2×margin` 独立物理段 |

### 3.2 Type B / D（PUSH）

**唯一入口（恢复）:** `get_push_collision_margin_offset(plan, initial_player, index, …)`

```text
if action 非 PUSH → false
object = pushed_object_from_before_action(...)
if box_char == '*' 或 找不到活动普通箱:
    margin = PUSH_NORMAL   // TNT / 异常 → 永不 D
else if is_last_push_for_object
     and reaches_completion(box_idx, action.pos):
    margin = PUSH_DELIVER, tag=push_deliver
else:
    margin = PUSH_NORMAL, tag=push_normal
if margin == 0 → false（无 offset、无 pending）
else offset = (-push_dir) * margin
→ guard 失败则整段取消 offset（回 0）
```

**reaches_completion:**

| 模式 | 谓词 |
|------|------|
| Classic | `targets[t].pos == action.pos && !classic_target_occupied[t]` |
| Semantic | 现有 `box_reached_completion_target(box_idx, action.pos)`（ID verified + 未 consumed） |

**与 complete_box:** 同一谓词思想；禁止「物理 D、逻辑不 complete」或「逻辑 complete 用紧谓词、D 用松谓词」。

**替换:** 删除/停止使用 HEAD 的 `get_push_target_approach_margin_offset` + `push_action_reaches_target`（松判定）。

### 3.3 Type C（绕行 +0.75）

```text
get_move_reposition_margin_offset:
  kind == LATERAL_DETOUR
  AND compensation_move_index == move_index   // 仅转折点
  AND step_dir 单位轴
  AND step_dir 与 final_dir 正交
→ offset = step_dir * REPOSITION_LEAVE
→ guard 失败则取消
```

**禁止:** `move_index < final_segment_start` 的整前缀加 C。

### 3.4 Path guard（A 末 offset / C / D 共用）

从 `2f5e927` 迁回（可 static 成员或文件内 static）：

- `collision_margin_cell_blocked(cell, allowed_occupied)` — 墙/越界/箱/TNT；`allowed_occupied` 对 D 为目标箱格
- `collision_margin_offset_is_safe` — 沿 offset 方向跨入格 + 正交 corner
- `collision_margin_entry_is_safe` — 入弯侧格

**失败策略:** clamp 为「本 action 不加该 margin」（不 abort 整 plan），打 `[MARGIN-GUARD]` 日志。
→ 性能：每 action 最多数次格查询；相对 motor 可忽略。

### 3.5 Pending 事务（ed861c1 形）

| API | 行为 |
|-----|------|
| `defer_collision_margin_recenter(center, dir, tag)` | 登记；不同 center 先 flush 旧 |
| `prepare_pending_..._for_plan(plan, start, final_off…)` | 同向且 `center==player` → **`merge_armed=true` 不清**；异向 → flush |
| `commit_pending_..._merge(reason)` | 仅 armed 且运动允许继续后 clear |
| `flush_pending_...` | 显式回中心运动；失败记 `flush_failed` 防重入 |
| `clear_pending_...` | 仅成功路径 / commit |
| `solve()` 包装 | 主体任意 return 后统一 flush 未提交；已 flush_failed 不重复动 |

**登记时机:**

| 类型 | defer 时机 |
|------|------------|
| A | 观察段成功应用非零 final_offset 后 |
| C | 该 MOVE 成功应用非零 C 后 |
| D | PUSH（或合并段）成功应用非零 D 后 |
| B=0 | 不登记 |

**与 MOVE→PUSH 合并:**
`prepare` 看合并后**第一段真实运动方向**（含 merge 到 `player_to`）；
`commit` 在合并段 visual 成功后一次调用。

### 3.6 Phase3

- 默认 `ENABLE_RETURN_OBSTACLE_AVOID=0`：直接 dock 前
  `consume_pending_..._for_absolute_return("phase3_dock")` — 有效且未 flush_failed 则 clear（绝对目标吸收残差），**不**先回整数格。
- `=1` BFS 分支：保留先 flush 回中心再 BFS（与旧设计一致；默认关，改动面积极小）。

### 3.7 零格 PUSH

```text
move_needed = (dx!=0 || dy!=0 || push_margin_applied || final_offset_applied || move_repos_applied)
```

避免合并后离散位移 0 却需要 D 时整段跳过。

---

## 4. 实施切片（建议 4 个原子 commit）

> 原则：每 commit 可单独 Keil 编过 + 可回滚；不混 PID/文档大改。
> CHANGELOG 可在最后一切顶插一条，或每 commit 一行。

### Commit 1 — `fix(solver): 恢复 B/D 语义闸门与 C 作用域`

**范围:** 仅判定函数 + 调用点替换，**尚不**上 pending（行为：误 D 消失、C 变窄；B=0 无新运动）。

1. 从 `2f5e927` 移植（按 HEAD 类型/命名微调，禁止整文件覆盖）:
   - `push_action_is_last_for_object`（若 HEAD 已有等价，复用勿双份）
   - `pushed_object_from_before_action`（若已有）
   - `get_push_collision_margin_offset`（含 Classic/Semantic 完成分支）
2. 收紧 `get_move_reposition_margin_offset` 为 `compensation_move_index == i` + 正交。
3. `execute_plan_step_by_step` 内：用新入口替换 `get_push_target_approach_margin_offset`；删除死函数或保留未引用 static 待 Commit 2 后删。
4. **不动** `final_move_push_merge`；`effective_action` 继续喂给新入口的 action_index（合并时 index 用 PUSH 那格）。

**验收（静态）:**

- [ ] 过目标 / 非 last push / `*` / Semantic 未匹配 → 无 D offset
- [ ] Classic 空目标 last push → 有 D
- [ ] C 仅转折 index

**性能:** 多几次 O(plan 后缀) last-push 扫描；plan 长度通常 < 数十，可忽略。

---

### Commit 2 — `fix(solver): 碰撞 margin path guard`

**范围:** 安全函数 + 在 apply 前对 A final_offset / C / D 调用；失败清零该 margin。

1. 移植 `collision_margin_cell_blocked` / `offset_is_safe` / `entry_is_safe`。
2. A：`clamp_observe_margin_for_obstacles` 内 past 增加 TNT；或统一走 cell_blocked。
3. 执行器在构造 `vis_target` **之前** guard；与 `2f5e927` 9379 段同结构。
4. 日志：`[MARGIN-GUARD]` 仅 SDBG，默认不刷屏。

**验收:**

- [ ] 邻墙 C/D/A 被 guard 掉 → 退回整数格终点
- [ ] 安全空地 D 仍应用
- [ ] 无 margin 路径不调用 guard 热逻辑（可 early-out distance==0）

**性能:** 每补偿 action ≤ 数次 `is_wall`/箱循环；相对视觉引导可忽略。

---

### Commit 3 — `fix(solver): pending recenter 事务 + 去掉观察二次后退`

**范围:** 残差闭环；观察路径行为收敛。

1. 成员状态（`semantic_solver_port.h`）:
   - `pending_margin_recenter_valid/center/dir/tag`
   - `pending_margin_recenter_merge_armed`
   - `pending_margin_recenter_flush_failed`（若 ed861c1 有）
2. 实现 defer / prepare / commit / flush / clear（以 ed861c1 为准，**不要** 2f5e927 的「同向立刻 clear」旧形）。
3. `execute_plan_step_by_step` 入口 `prepare`；每个成功带 margin 的运动后 `commit` 再按需 `defer` 新残差。
4. 运动失败 / 手动暂停失败：**不** commit、**不** clear。
5. `solve()` → `solve_impl()` + 外层统一 flush（对照 ed861c1；注意 yizhi 的 solve 结构，**最小包装**，不重排 Phase0/1/2）。
6. Phase0/1：成功非零 A 后 `defer`；**去掉** `execute_observe_back_up` 调用。
7. `execute_observe_back_up`：固定 `return true`（或宏 0），避免遗漏调用点。

**验收:**

- [ ] 观察 + 异向下一 plan → 日志 flush 回中心再走
- [ ] 观察 + 同向下一 plan → arm-merge，无独立回中心运动
- [ ] 运动失败后仍有 pending；solve 出口尝试 flush
- [ ] 无任何 `[OBS-BACKUP]` 二次后退

**性能:** 异向多 1 次短回中心（正确性必需）；同向 **减少** 独立运动（合并吸收）。整体步数不劣于错误残差导致的纠偏。

---

### Commit 4 — `fix(solver): Phase3 吸收 pending + 零格 margin 运动`

**范围:** 收口。

1. Phase3 直接 dock 分支：`consume_pending...("phase3_dock")` 后再 `execute_return_target_visual_guided_float`。
2. `flush_failed` 时拒绝吸收、中止/上报（对照既有板测计划关键字）。
3. `move_needed` 含 margin 标志，修零格 D。
4. `CHANGELOG.md` 顶插；可选一行 `AGENTS.md` §5 备忘「pending 已恢复」——**仅当用户要求写 AGENTS**，默认只 CHANGELOG。

**验收:**

- [ ] 关卡完成带 D/A 残差 → dock 一次到位，无先回旧格
- [ ] 零格 + D 仍发 visual 目标

---

## 5. 与 MOVE→PUSH 合并的显式接口（防回归）

| 步骤 | 要求 |
|------|------|
| 打标 | 保持现 `final_move_push_merge` 条件（含 Semantic pending 观察点禁止合并） |
| 闸门 | D/B 用 **PUSH 的 plan index**（`i+1`），不是 MOVE index |
| 终点 | `target_pos = player_to` +（guard 后）D offset |
| C | 合并段是最终逼近+推，**本段不加 C**（本就 `>= final_segment_start`） |
| pending | prepare 方向 = 合并后整段位移方向；成功一次 commit |
| 状态机 | 保持现箱子接触点 `player_before_state = action.pos` 逻辑 |

**禁止:** 为接 pending 拆掉合并或改成两段物理移。

---

## 6. 文件与符号清单

| 文件 | 改动 |
|------|------|
| `Project/CODE/semantic_solver_port.h` | pending 成员；可选 guard/push API 声明；**四宏数值不动** |
| `Project/CODE/semantic_solver_port.cpp` | 闸门/guard/pending/执行器挂载/Phase0·1·3；删松判定 |
| `CHANGELOG.md` | 顶插 |
| **不改** | `motion_model.*`、`speed_control.*`、`main.c`、OpenART、phone-debugger、maps、规划 Phase2 主体（除 solve 包装） |

**移植源（只摘函数，不 checkout 整文件）:**

- `git show 2f5e927:Project/CODE/semantic_solver_port.cpp` — guard、get_push_collision、C 收紧、apply 前 guard 块
- `git show ed861c1:Project/CODE/semantic_solver_port.cpp` — pending 事务、solve 包装

**HEAD 保留锚点:**

- `final_move_push_merge` / `[PATH-MERGE]`
- `semantic_execute_visual_guided_float`
- `handle_pose_sync_after_motion` 的 offset skip
- `analyze_push_reposition_path`

---

## 7. 提交前 4 项核对（项目强制）

每个 commit 顶部自检：

1. **决策块数值** — D offset 方向仍为 `push_dir * |D|` 压入；A 仍为 `observe-object` 后退；C 仍为离开段 step_dir。
2. **helper 选档** — 不碰 profile/bucket 数值；合并段 bucket 仍按合并后 `dx,dy` 欧氏判定（现状逻辑保留）。
3. **global 残留** — pending / merge_armed / flush_failed 在 commit、flush 成功、solve 出口清理；失败路径不误 clear。
4. **流程对称** — 只维护 step-by-step 一条执行器；不在 if 内散落第二套日志/IPS；新日志用既有 SDBG 宏。

口诀：**改前 byte-by-byte 不动的控制流（规划、合并打标、电机）改后也不动；只加闸门与善后。**

---

## 8. 验证计划（按项目边界）

### 8.1 每 commit 必做（agent）

- [ ] `git diff --check`
- [ ] 符号扫描：无残留 `push_action_reaches_target` 用于 D；有 `get_push_collision_margin_offset`
- [ ] C 条件含 `compensation_move_index == move_index`
- [ ] 无 `execute_observe_back_up` 有效调用（或函数恒 true）
- [ ] 用户 Keil ARMCLANG 全量 0 Error（agent 不代烧）

### 8.2 板测矩阵（用户，最小集）

| # | 场景 | 期望串口/现象 |
|---|------|----------------|
| T1 | 关1 长推**经过**目标再推走 | 无 deliver margin；箱不消失 |
| T2 | 关1 最后一推入空目标 | `[…] push_deliver` 或等价；箱消失；可有 pending |
| T3 | 窄道侧向绕箱 | 至多转折点 C；邻墙时 `[MARGIN-GUARD] reposition` |
| T4 | 关2 观察数字后**异向**走开 | flush 回中心再走；无 OBS-BACKUP |
| T5 | 关2 观察后**同向**逼近 | arm-merge / commit；无独立回中心 |
| T6 | 关2 错 ID 推到目标格 | **无** D；箱仍 active |
| T7 | 关2/3 正确 ID 送达 | D + complete + consumed |
| T8 | TNT 推/贴目标 | **无** D |
| T9 | 合并同向 MOVE→PUSH 送达 | 一段物理移 + 正确 D |
| T10 | 关末 Phase3 dock | 无先回旧整数格；dock REACHED |

**回归基线:** 既有 map 通过集不要求本方案扩大；优先 T1–T4、T9 防区赛翻车。

### 8.3 性能回归观察（板上主观即可）

- 同向衔接：独立停车次数 **不增加**（应减少）
- 异向：多 1 次短回中心（预期）
- 无补偿直线走：段数、耗时与修前同级

---

## 9. 风险与回滚

| 风险 | 缓解 |
|------|------|
| yizhi solve 结构与 ed861c1 包装冲突 | 只包最外层 `solve()`，不重排 Phase 内部 |
| 双重 last-push / 双重 complete | 先 grep 复用 HEAD 已有 helper |
| pending flush 与手动 KEY 暂停死锁 | flush 走既有 visual float；失败只记 flag |
| guard 过严导致从不 D | 日志统计；allowed_occupied=目标格；仅不安全 cancel |
| 移植时误带旧宏数值 | **禁止**从旧 commit 拷贝四宏；以 HEAD 宏为准 |
| 大 diff 误伤合并 | Commit 1 diff 审查必含 `final_move_push_merge` 无删除 |

**回滚:** 四 commit 逆序 `git revert`；P0 未完成不进区赛刷机包。

---

## 10. 工作量与顺序

| 顺序 | Commit | 预估 | 区赛价值 |
|------|--------|------|----------|
| 1 | G1+G2 闸门/C | 中 | 立刻消误压入与乱 C |
| 2 | G3+G6 guard | 中 | 立刻降贴墙 |
| 3 | G4+G5 pending + 去二次后退 | 中高 | 关2 连续观察稳定 |
| 4 | G7+G8 Phase3/零格 | 低 | 返航与边角 |

**建议:** 1→2 连续做完再板测 T1–T3；3 后测 T4–T5；4 后测 T10。
不在中途改宏数值。

---

## 11. 成功定义

1. **语义:** D 仅真正完成送达；过目标/错 ID/TNT 为 B（0）。
2. **几何:** C 仅 lateral 转折点；A/C/D 经 guard。
3. **残差:** 非零 margin 后必有 pending 或同向吸收；无 2× 观察后退。
4. **兼容:** MOVE→PUSH 合并仍在；四宏不变；规划/运动层零改。
5. **性能:** 无补偿路径等价；同向不增段；仅异向必要回中心。

---

## 12. 实施启动清单（给执行 session）

```text
1. 读本文件 + Agents.md §4 参数/commit 规则
2. git show 2f5e927 / ed861c1 相关函数到临时对照，禁止整文件覆盖 yizhi
3. 按 Commit 1→4 实施；每 commit 跑 §8.1
4. 用户 Keil 编 + 板测 §8.2
5. 不改四宏；用户 uncommitted 调参一并提交时标明
```

---

## 13. 修订记录

| 日期 | 说明 |
|------|------|
| 2026-07-13 | 初版：基于全链路调研，收敛为 4 commit 最小爆破修复 |
