// =====================================================================
// PATCH (B) — 1-step lookahead 退化为纯贪心
// 在 1-step lookahead 报"全部 infeasible"时,退而求其次,挑 cost_now
// 最小的一对直接推。主循环下一轮重建 cost 矩阵,被卡的箱子很可能
// 就在下一轮被解锁——这正是 map_6 的真实解法路径。
//
// 适用条件: 整张图无炸弹(否则优先 bomb unblock 兜底),
//            1-step lookahead 全部候选的 total = INF。
// 行为类比: 跟 semantic 模式里"找不到正常 task → find_buffer_move"
//            兜底是同一思路——"全局最优的 1 步做不到,退到 1 步局部最优"。
//
// 用法: 在 classic_solve_greedy 中,line ~9119 的 `if (best_b == -1 ...)`
// 之前,加入下面的 fall-back 块。
// =====================================================================

// 现有 line 9087-9089:
if (total >= CLASSIC_INF_COST) {
    continue;
}
...
// 现有 line 9119:
if (best_b == -1 || best_cost >= CLASSIC_INF_COST) {
    if (bomb_count > 0) {
        ...  // bomb 兜底保持不变
    }
    ...
}

// 建议改成:
if (best_b == -1 || best_cost >= CLASSIC_INF_COST) {
    if (bomb_count > 0) {
        ...  // bomb 兜底保持不变
    }

    // --- NEW: 1-step 全部 infeasible → 退到纯贪心 ------------------
    // 选 cost_now 最小的一对直接推(不模拟下一轮 Hungarian)。
    // 主循环下一轮 cost 矩阵会基于推完后的新状态重建,多数被卡
    // 死的箱子会被"间接解锁"(map_6 的真实解法就是这种链式解锁)。
    if (nb > 0 && nt > 0 && bomb_count == 0) {
        // 在 cands 数组中找 cost_now 最小且 best_b 仍为 -1 的(说明
        // 之前 1-step 全部失败)
        int min_cost = CLASSIC_INF_COST;
        int min_idx = -1;
        for (int k = 0; k < nc; ++k) {
            if (cands[k].cost_now < min_cost) {
                min_cost = cands[k].cost_now;
                min_idx = k;
            }
        }
        if (min_idx >= 0) {
            int t_assigned = assignment[cands[min_idx].b];
            if (t_assigned >= 0 && t_assigned < nt) {
                int bi = box_indices[cands[min_idx].b];
                int ti = tgt_indices[t_assigned];
                point box_pos = boxes[bi].pos;
                point tgt_pos = targets[ti].pos;

                // 再做一次 A* 拿到可执行路径
                SubtaskResult res = solve_subtask_by_pos(box_pos, tgt_pos);
                if (res.success) {
                    classic_apply_enroute_target_truncate(&res);
                    int cost_now2 = score_subtask_result(res);
                    if (bi == phase0_observed_box_idx && phase0_observed_box_idx >= 0) {
                        cost_now2 -= 3;
                        if (cost_now2 < 0) cost_now2 = 0;
                    }
                    solver_log("Classic: 1-step infeasible, fall back to greedy push box=(%d,%d)->(%d,%d) cost=%d",
                               box_pos.x + 1, box_pos.y + 1,
                               tgt_pos.x + 1, tgt_pos.y + 1,
                               cost_now2);
                    if (debug_stats) {
                        SDBG_LOG("[CLASSIC-LA-FALLBACK] all 1-step infeasible, greedy push box=(%d,%d)->(%d,%d) cost=%d\n",
                                 box_pos.x + 1, box_pos.y + 1,
                                 tgt_pos.x + 1, tgt_pos.y + 1,
                                 cost_now2);
                    }
                    best_b = cands[min_idx].b;
                    best_cost = cost_now2;
                    best_t = t_assigned;
                    best_total = cost_now2;
                    // 不 return,继续走到下面的执行路径
                }
            }
        }
    }

    if (best_b == -1 || best_cost >= CLASSIC_INF_COST) {
        solver_log("Classic Greedy: no feasible assignment");
        g_classic_error_code = CLS_ERR_NO_ASSIGNMENT;
        return false;
    }
}


// 另一个变体(Patch C):完全不修改 lookahead 逻辑,只在
// 9119 行兜底加 buffer 推。这才是更通用的方案,因为它能处理
// 类似 map_7/map_8 里更复杂的链式锁死。Patch B 适合"我只要
// map_6 能跑"这种最低目标。
//
// 推荐: Patch B + Patch A 一起打,先 B 修 90% 的简单被卡场景,
// 再 A 兜住真正需要 buffer 推的极端情形。
