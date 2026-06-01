// =====================================================================
// PATCH PROPOSAL — classic_try_buffer_unblock
// 在 classic_solve_greedy 兜底分支加 buffer 推,让被卡死的箱子能被
// 别的箱子 "暂存" 到中转格让路,主循环重建 cost 矩阵后即可解开。
//
// 用法:在 classic_solve_greedy 中,9119 行(CLS_ERR_NO_ASSIGNMENT 之前)
// 的 bomb 兜底之后,插入本函数的尝试。
// =====================================================================

// --- 1. .h 声明 (semantic_solver_port.h,line ~550 附近) -------------------
// 仿 classic_try_bomb_unblock_assignment 风格,加入:
bool classic_try_buffer_unblock(const int* box_indices, int nb,
                                const int* target_indices, int nt);


// --- 2. .cpp 实现 (semantic_solver_port.cpp,建议放在 classic_try_bomb_unblock
//        相关函数附近,例如 line 8500 之前) -------------------------------
//
// 设计要点:
//   1) 扫描 cost 矩阵,找"所有 target 都不通"的全 INF 行(stuck box)
//   2) 扫这只 stuck box 的 4 邻居,被别的箱子占的就是 blocker
//   3) 给 blocker 找一个非目标、非死胡同的 buffer 推位(优先选最
//      接近 stuck box 邻居格的格子,这样推过去之后 stuck box 解锁
//      程度最大)
//   4) 用 solve_subtask_by_pos(blocker_pos, buffer_pos) 验证 A* 真能推
//   5) execute_plan_step_by_step + 更新 blocker 位置,return true 让主
//      循环 continue 重建 cost 矩阵
//   6) 用 last_buffer_id / last_buffer_from 抗回环

bool SemanticSolver::classic_try_buffer_unblock(const int* box_indices, int nb,
                                                const int* target_indices, int nt) {
    if (nb <= 0 || nt <= 0) return false;

    // --- Step 1: 重新扫一遍 cost 矩阵,找全 INF 的"stuck"箱子 --------
    int stuck_local_idx[MAX_BOXES];
    int stuck_count = 0;
    for (int b = 0; b < nb; ++b) {
        bool all_inf = true;
        for (int t = 0; t < nt; ++t) {
            if (classic_compute_raw_cost(box_indices[b], target_indices[t]) <
                CLASSIC_INF_COST) {
                all_inf = false;
                break;
            }
        }
        if (all_inf) {
            stuck_local_idx[stuck_count++] = b;
        }
    }
    if (stuck_count == 0) return false;

    if (debug_stats) {
        SDBG_LOG("[CLASSIC-BUF] %d stuck box(es) detected, trying buffer move\n",
                  stuck_count);
    }

    // --- Step 2-5: 逐个 stuck box 找可用 buffer 推 -------------------
    const int bdr[4] = {-1, 1, 0, 0};
    const int bdc[4] = {0, 0, -1, 1};

    for (int s = 0; s < stuck_count; ++s) {
        int sb = stuck_local_idx[s];
        int sbi = box_indices[sb];
        point sbox = boxes[sbi].pos;
        if (sbox.x < 0) continue;

        // 扫 stuck box 的 4 邻居,找被另一只活跃箱子占的格子(blocker)
        for (int d = 0; d < 4; ++d) {
            point nb_pos(sbox.x + bdr[d], sbox.y + bdc[d]);
            if (nb_pos.x < 0 || nb_pos.x >= rows ||
                nb_pos.y < 0 || nb_pos.y >= cols) continue;
            if (is_wall(nb_pos.x, nb_pos.y)) continue;

            // 找哪只箱子占了 nb_pos
            int blocker_idx = -1;
            for (int b2 = 0; b2 < box_count; ++b2) {
                if (!boxes[b2].active) continue;
                if (boxes[b2].pos == nb_pos) {
                    blocker_idx = b2;
                    break;
                }
            }
            if (blocker_idx < 0) continue;

            // 抗回环:同一只箱子不能反复 buffer 到同一格
            if (boxes[blocker_idx].id == last_buffer_id &&
                boxes[blocker_idx].pos == last_buffer_from) {
                continue;
            }

            // 找 blocker 的 buffer 推位:扫 blocker 的 4 邻居,要求
            //   - 非墙
            //   - 非其他箱子(只用单 box A*,允许有目标空位)
            //   - 非死胡同(避免把 blocker 也推死)
            //   - 不等于 blocker 当前位置
            //   - 离 nb_pos 越近越好(让 stuck box 解锁受益最大)
            point best_buf(-1, -1);
            int best_dist = 9999;
            for (int d2 = 0; d2 < 4; ++d2) {
                point cand(boxes[blocker_idx].pos.x + bdr[d2],
                           boxes[blocker_idx].pos.y + bdc[d2]);
                if (cand.x < 0 || cand.x >= rows ||
                    cand.y < 0 || cand.y >= cols) continue;
                if (is_wall(cand.x, cand.y)) continue;
                if (cand == boxes[blocker_idx].pos) continue;
                if (is_occupied(cand)) continue;
                if (is_dead_end(cand)) continue;
                if (cand == last_buffer_from &&
                    boxes[blocker_idx].id == last_buffer_id) continue;

                int dist = abs(cand.x - nb_pos.x) + abs(cand.y - nb_pos.y);
                if (dist < best_dist) {
                    best_dist = dist;
                    best_buf = cand;
                }
            }
            if (best_buf.x < 0) continue;

            // --- 用 A* 验证能不能真推 --------------------------------
            SubtaskResult try_move =
                solve_subtask_by_pos(boxes[blocker_idx].pos, best_buf);
            if (!try_move.success) continue;

            if (debug_stats) {
                SDBG_LOG("[CLASSIC-BUF] pushing blocker %c (%d,%d) -> buffer (%d,%d) "
                         "to free stuck box (%d,%d)\n",
                         boxes[blocker_idx].id,
                         boxes[blocker_idx].pos.x + 1, boxes[blocker_idx].pos.y + 1,
                         best_buf.x + 1, best_buf.y + 1,
                         sbox.x + 1, sbox.y + 1);
            }

            // --- 真正推过去 -----------------------------------------
            if (!execute_plan_step_by_step(try_move.path)) {
                solver_log("Classic buffer move exec failed: %s", last_action_status);
                return false;
            }
            set_box_pos(boxes[blocker_idx].id, best_buf);
            player = try_move.new_player_pos;
            last_buffer_id = boxes[blocker_idx].id;
            last_buffer_from = boxes[blocker_idx].pos;

            capture_replay_frame();
            return true;   // 让主循环 continue 重建 cost 矩阵
        }
    }

    return false;
}


// --- 3. 调用点 (semantic_solver_port.cpp,line 9119 附近) -----------------
//
// 把原来的:
//     if (best_b == -1 || best_cost >= CLASSIC_INF_COST) {
//         // Safety net: bomb unblock ...
//         if (bomb_count > 0) {
//             ... bomb 兜底 ...
//         }
//         solver_log("Classic Greedy: no feasible assignment");
//         g_classic_error_code = CLS_ERR_NO_ASSIGNMENT;
//         return false;
//     }
//
// 改为:
//     if (best_b == -1 || best_cost >= CLASSIC_INF_COST) {
//         // Safety net: bomb unblock ...
//         if (bomb_count > 0) {
//             ... bomb 兜底 ...
//         }
//         // --- NEW: buffer 推兜底,处理被锁死的箱子 ---
//         if (classic_try_buffer_unblock(box_indices, nb, tgt_indices, nt)) {
//             continue;  // 重建 cost 矩阵,大概率 stuck box 解锁
//         }
//         solver_log("Classic Greedy: no feasible assignment");
//         g_classic_error_code = CLS_ERR_NO_ASSIGNMENT;
//         return false;
//     }
