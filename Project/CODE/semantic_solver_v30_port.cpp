// =============================================================================
// semantic_solver_v30_port.cpp - C2/8 基础函数
// =============================================================================
// 移植自 route_plan_solver_ahead.cpp:
//   - classifyCell (L213)
//   - canMerge (L226)
//   - pushAllowed (L233)
//   - buildGraph (L245)
//   - shortestPath (L328)
//   - reachableNodes (L364)
//
// 内部 helper (C2 内联, C3+ 也会用):
//   - cellsForNodes (L384)  static
//   - newCellCount (L397)    static
//
// 风格: C 风格, 避开 STL (vector -> 固定数组 + count, set -> bool seen[] + int[])
//      简单循环队列替代 std::queue, 线性扫描去重替代 addUnique/find
//      省略 ahead.cpp L311/L322 sort (canonical 输出, 非功能性, v30 移植不强调)
//
// 整个文件包在 #if V30_ENABLED, V30_ENABLED=0 时 0 字节码.
// =============================================================================

#include "semantic_solver_v30_port.h"

#if V30_ENABLED

#include <stdio.h>      // snprintf (v30_run_on_map / dump_graph / dump_bomb_table 用)
#include <string.h>
#include <stdbool.h>

// =============================================================================
// v30-graph-heap-fix: 大结构体 (V30Graph ~100KB) 改 SDRAM 堆分配, 避免爆栈
// =============================================================================
//   V30Graph 含 nodes[64] (单个 ~1.5KB) ≈ 100KB; 若作为函数局部放栈上, 单个
//   就超过 FINSH 栈 48KB / main 栈 96KB -> sdbg_v30_test 一调到建图函数即 HardFault。
//   solver_malloc/solver_free 定义在 semantic_solver_port.cpp, 走专用 30MB SDRAM
//   堆 (rt_memheap), 与 SimpleVector 同一分配器。这里只声明, 不引整个 solver 头。
//   单线程 sdbg 调用, 每次建图函数入口分配 / 所有 return 前释放, 峰值仅 1-2 个图。
extern "C" {
    void* solver_malloc(size_t size);
    void  solver_free(void* ptr);
}

// =============================================================================
// 4 邻方向 (跟 ahead.cpp L191-192 一致)
// =============================================================================
static const int V30_DR[4] = {-1, 1, 0, 0};
static const int V30_DC[4] = {0, 0, -1, 1};

// =============================================================================
// 内部 helpers (C3-C5 也会用)
// =============================================================================
// point 是 C++ class (Project/CODE/point.h), 只含 x/y 两个 int8 字段.
// 之前误把 paw3395.h 的 A_point 字段 (x/y/local/use) 当成 point, 修.
// =============================================================================
static point v30_make_point(int r, int c)
{
    return point((int8_t)r, (int8_t)c);
}

// linear scan 找 out[] 是否已含 id (替代 ahead.cpp addUnique + std::find)
static int v30_out_contains(const V30Node* n, int id)
{
    for (int i = 0; i < n->out_count; ++i) {
        if (n->out[i] == id) return 1;
    }
    return 0;
}

static int v30_in_contains(const V30Node* n, int id)
{
    for (int i = 0; i < n->in_count; ++i) {
        if (n->in[i] == id) return 1;
    }
    return 0;
}

// cellsForNodes: 把节点集转成格子集 (ahead.cpp L384-395)
static int v30_cells_for_nodes(const V30Graph* g, const int* node_ids, int node_count,
                                point* out_cells, int max_out)
{
    int count = 0;
    for (int i = 0; i < node_count && count < max_out; ++i) {
        int id = node_ids[i];
        if (id < 0 || id >= g->node_count) continue;
        const V30Node* n = &g->nodes[id];
        for (int ci = 0; ci < n->cell_count && count < max_out; ++ci) {
            out_cells[count++] = n->cells[ci];
        }
    }
    return count;
}

// newCellCount: 统计 after 里有但 before 里没有的格子数 (ahead.cpp L397-404)
static int v30_new_cell_count(const point* after, int after_count,
                               const point* before, int before_count)
{
    int count = 0;
    for (int i = 0; i < after_count; ++i) {
        int found = 0;
        for (int j = 0; j < before_count; ++j) {
            if (after[i].x == before[j].x && after[i].y == before[j].y) {
                found = 1;
                break;
            }
        }
        if (!found) ++count;
    }
    return count;
}

// =============================================================================
// 格子分类 (ahead.cpp L213-224 classifyCell)
// =============================================================================
int v30_classify_cell(const V30Graph* g, int r, int c)
{
    if (g->grid[r][c] == '#') return V30_CELL_WALL;

    int up    = (r > 0              && g->grid[r - 1][c] == '#') ? 1 : 0;
    int down  = (r + 1 < g->rows    && g->grid[r + 1][c] == '#') ? 1 : 0;
    int left  = (c > 0              && g->grid[r][c - 1] == '#') ? 1 : 0;
    int right = (c + 1 < g->cols    && g->grid[r][c + 1] == '#') ? 1 : 0;

    int up_down   = up   || down;
    int left_right = left || right;

    if (up_down && left_right) return V30_CELL_TRAP;
    if (up_down)              return V30_CELL_HORIZ;
    if (left_right)            return V30_CELL_VERT;
    return V30_CELL_FREE;
}

// =============================================================================
// 方向性合并 (ahead.cpp L226-231 canMerge)
// =============================================================================
int v30_can_merge(int type, int dr, int dc)
{
    switch (type) {
        case V30_CELL_FREE:  return 1;
        case V30_CELL_HORIZ: return (dc != 0) ? 1 : 0;
        case V30_CELL_VERT:  return (dr != 0) ? 1 : 0;
        case V30_CELL_TRAP:  return 0;
        default:             return 0;
    }
}

// =============================================================================
// 建边规则 (ahead.cpp L233-239 pushAllowed)
// =============================================================================
int v30_push_allowed(int type, int dr, int dc)
{
    switch (type) {
        case V30_CELL_FREE:  return 1;
        case V30_CELL_HORIZ: return (dc != 0) ? 1 : 0;
        case V30_CELL_VERT:  return (dr != 0) ? 1 : 0;
        case V30_CELL_TRAP:  return 0;
        default:             return 0;
    }
}

// =============================================================================
// 构建节点图 G_base (ahead.cpp L245-326 buildGraph)
// 流程: 1) 全图 cell_type  2) 方向性 BFS 合并  3) 建出边  4) 推导入边
// 简化: 省略 ahead.cpp L311/L322 sort (canonical 输出, 非功能性)
// =============================================================================
void v30_build_graph(V30Graph* g)
{
    // 1) 全图 cell_type
    for (int r = 0; r < g->rows; ++r) {
        for (int c = 0; c < g->cols; ++c) {
            if (g->grid[r][c] == '#') {
                g->cell_type[r][c] = V30_CELL_WALL;
            } else {
                g->cell_type[r][c] = v30_classify_cell(g, r, c);
            }
            g->cell_node[r][c] = -1;
        }
    }

    // 2) 方向性 BFS 合并
    g->node_count = 0;
    for (int r = 0; r < g->rows && g->node_count < V30_MAX_NODES; ++r) {
        for (int c = 0; c < g->cols; ++c) {
            if (g->cell_type[r][c] == V30_CELL_WALL) continue;
            if (g->cell_node[r][c] != -1) continue;
            // v30-node-overflow-fix: 外层 r 循环有 node_count<MAX 守卫, 但内层 c 循环
            //   缺守卫 -> 一行内 node_count 冲到 V30_MAX_NODES 后仍创建 nodes[64+], 写穿
            //   V30Graph (栈上时踩栈被掩盖; 改 SDRAM 堆后破坏相邻块 magic -> memheap 断言)。
            //   碎图 (节点数 > 64) 时此处停止建新节点, 剩余格 cell_node 保持 -1 (不可达),
            //   退化为该 box 不可解, 不再越界崩溃。
            if (g->node_count >= V30_MAX_NODES) break;

            int new_id = g->node_count;
            V30Node* node = &g->nodes[new_id];
            node->id = new_id;
            node->type = g->cell_type[r][c];
            node->cell_count = 0;
            node->out_count = 0;
            node->in_count = 0;

            // 简单循环队列 (n 小, 容量 = 节点数 * 平均格子数 + 余量)
            int qr[V30_MAX_NODES * 8];
            int qc[V30_MAX_NODES * 8];
            int qhead = 0, qtail = 0;
            qr[qtail] = r;
            qc[qtail] = c;
            ++qtail;
            g->cell_node[r][c] = new_id;
            node->cells[node->cell_count++] = v30_make_point(r, c);

            while (qhead < qtail) {
                int cr = qr[qhead];
                int cc = qc[qhead];
                ++qhead;
                for (int k = 0; k < 4; ++k) {
                    int nr = cr + V30_DR[k];
                    int nc = cc + V30_DC[k];
                    if (nr < 0 || nr >= g->rows || nc < 0 || nc >= g->cols) continue;
                    if (g->cell_type[nr][nc] != node->type) continue;
                    if (g->cell_node[nr][nc] != -1) continue;
                    if (!v30_can_merge(node->type, V30_DR[k], V30_DC[k])) continue;

                    g->cell_node[nr][nc] = new_id;
                    if (node->cell_count < V30_MAX_NODE_CELLS) {
                        node->cells[node->cell_count++] = v30_make_point(nr, nc);
                    }
                    qr[qtail] = nr;
                    qc[qtail] = nc;
                    ++qtail;
                }
            }
            ++(g->node_count);
        }
    }

    // 3) 建出边 (pushAllowed 双向检查)
    for (int ni = 0; ni < g->node_count; ++ni) {
        V30Node* node = &g->nodes[ni];
        for (int ci = 0; ci < node->cell_count; ++ci) {
            int cr = node->cells[ci].x;
            int cc = node->cells[ci].y;
            for (int k = 0; k < 4; ++k) {
                int nr = cr + V30_DR[k];
                int nc = cc + V30_DC[k];
                if (nr < 0 || nr >= g->rows || nc < 0 || nc >= g->cols) continue;
                if (g->grid[nr][nc] == '#') continue;   // 跳过墙 (对应 ahead.cpp isWall)
                int to = g->cell_node[nr][nc];
                if (to == -1 || to == node->id) continue;
                if (v30_push_allowed(node->type, V30_DR[k], V30_DC[k])) {
                    if (!v30_out_contains(node, to) && node->out_count < V30_MAX_EDGES) {
                        node->out[node->out_count++] = to;
                    }
                }
            }
        }
    }

    // 4) 推导出边 -> 入边 (ahead.cpp L314-320)
    for (int ni = 0; ni < g->node_count; ++ni) {
        V30Node* node = &g->nodes[ni];
        for (int j = 0; j < node->out_count; ++j) {
            int to = node->out[j];
            if (to < 0 || to >= g->node_count) continue;
            V30Node* target = &g->nodes[to];
            if (!v30_in_contains(target, ni) && target->in_count < V30_MAX_EDGES) {
                target->in[target->in_count++] = ni;
            }
        }
    }
}

// =============================================================================
// 沿 out_edges 正向 BFS (ahead.cpp L328-362 shortestPath)
// =============================================================================
int v30_shortest_path(const V30Graph* g, int start, int target, V30PathResult* out)
{
    out->ok = false;
    out->dist = -1;
    out->node_count = 0;

    if (start < 0 || target < 0 ||
        start >= g->node_count || target >= g->node_count) {
        return -1;
    }

    int dist[V30_MAX_NODES];
    int parent[V30_MAX_NODES];
    int queue[V30_MAX_NODES];
    int qhead = 0, qtail = 0;

    for (int i = 0; i < g->node_count; ++i) {
        dist[i] = -1;
        parent[i] = -1;
    }

    dist[start] = 0;
    queue[qtail++] = start;

    while (qhead < qtail) {
        int u = queue[qhead++];
        if (u == target) break;
        const V30Node* nu = &g->nodes[u];
        for (int vi = 0; vi < nu->out_count; ++vi) {
            int v = nu->out[vi];
            if (v < 0 || v >= g->node_count) continue;
            if (dist[v] != -1) continue;
            dist[v] = dist[u] + 1;
            parent[v] = u;
            queue[qtail++] = v;
        }
    }

    if (dist[target] == -1) return 0;  // 不可达, out->ok 保持 false

    // 重构 path (从 target 沿 parent 反推到 start, 再 reverse)
    int path[V30_MAX_NODES];
    int path_count = 0;
    for (int cur = target; cur != -1; cur = parent[cur]) {
        if (path_count < V30_MAX_NODES) {
            path[path_count++] = cur;
        } else {
            break;
        }
    }
    for (int i = 0; i < path_count; ++i) {
        out->nodes[i] = path[path_count - 1 - i];
    }
    out->node_count = path_count;
    out->dist = dist[target];
    out->ok = true;
    return 0;
}

// =============================================================================
// 可达节点集 (ahead.cpp L364-382 reachableNodes, reverse=false 正向 / true 反向)
// =============================================================================
int v30_reachable_nodes(const V30Graph* g, int start, int reverse,
                        int* out_nodes, int max_out)
{
    if (start < 0 || start >= g->node_count) return 0;
    if (max_out <= 0 || out_nodes == ((void*)0)) return 0;

    bool seen[V30_MAX_NODES];
    int queue[V30_MAX_NODES];
    int qhead = 0, qtail = 0;
    for (int i = 0; i < g->node_count; ++i) seen[i] = false;

    seen[start] = true;
    queue[qtail++] = start;
    int count = 0;

    while (qhead < qtail) {
        int u = queue[qhead++];
        if (count < max_out) {
            out_nodes[count++] = u;
        }
        const V30Node* nu = &g->nodes[u];
        const int* edges = reverse ? nu->in : nu->out;
        int edge_count = reverse ? nu->in_count : nu->out_count;
        for (int vi = 0; vi < edge_count; ++vi) {
            int v = edges[vi];
            if (v < 0 || v >= g->node_count) continue;
            if (!seen[v]) {
                seen[v] = true;
                queue[qtail++] = v;
            }
        }
    }
    return count;
}

// =============================================================================
// 解析 (ahead.cpp L406-482 splitMap + parseProblem)
// =============================================================================
// 字符约定: '#' 墙 / '-' '.' 空 / '*' 炸弹 / 'A'-'Z' 箱 / '0'-'9' 目标
// 比赛规则: A-J 一一对应 0-9 (A=0, B=1, ..., J=9), id>=10 报 -4 错
// =============================================================================

// 拆 "##\r\n#-#\r\n..." -> char grid[ROWS][COLS]
// 返回: 0=成功, -1=空参数, -2=行宽不一致
int v30_split_map(const char* text, char grid[V30_MAX_ROWS][V30_MAX_COLS],
                  int* out_rows, int* out_cols)
{
    if (text == ((void*)0) || grid == ((void*)0) ||
        out_rows == ((void*)0) || out_cols == ((void*)0)) {
        return -1;
    }

    char cur[V30_MAX_COLS + 1];
    int cur_len = 0;
    int rows = 0;
    int cols = 0;

    for (const char* p = text; *p; ++p) {
        if (*p == '\r') continue;
        if (*p == '\n') {
            if (cur_len > 0) {
                if (rows == 0) {
                    cols = cur_len;
                } else if (cur_len != cols) {
                    return -2;  // 行宽不一致
                }
                if (rows < V30_MAX_ROWS && cur_len <= V30_MAX_COLS) {
                    for (int i = 0; i < cur_len; ++i) {
                        grid[rows][i] = cur[i];
                    }
                    ++rows;
                }
                cur_len = 0;
            }
        } else {
            if (cur_len < V30_MAX_COLS) {
                cur[cur_len++] = *p;
            }
        }
    }
    if (cur_len > 0) {
        if (rows == 0) cols = cur_len;
        else if (cur_len != cols) return -2;
        if (rows < V30_MAX_ROWS && cur_len <= V30_MAX_COLS) {
            for (int i = 0; i < cur_len; ++i) {
                grid[rows][i] = cur[i];
            }
            ++rows;
        }
    }

    *out_rows = rows;
    *out_cols = cols;
    return 0;
}

// 解析完整 Problem (ahead.cpp L422-482)
// 返回: 0=成功, -1=空, -2=行宽, -3=未知字符, -4=字母>J, -5=缺 box, -6=缺 goal
int v30_parse_problem(const char* text, V30Problem* p)
{
    if (text == ((void*)0) || p == ((void*)0)) return -1;
    memset(p, 0, sizeof(*p));

    char raw[V30_MAX_ROWS][V30_MAX_COLS];
    int rows = 0, cols = 0;
    int ret = v30_split_map(text, raw, &rows, &cols);
    if (ret < 0) return ret;

    // 复制 walls (默认 = raw, 遇到箱/炸会变 '-')
    for (int r = 0; r < rows && r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < cols && c < V30_MAX_COLS; ++c) {
            p->walls[r][c] = raw[r][c];
        }
    }

    point boxes_tmp[26];
    point goals_tmp[10];
    bool has_box[26] = {false};
    bool has_goal[10] = {false};
    memset(boxes_tmp, 0, sizeof(boxes_tmp));
    memset(goals_tmp, 0, sizeof(goals_tmp));

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            char ch = raw[r][c];
            if (ch == '#') {
                p->walls[r][c] = '#';
            } else if (ch == '-' || ch == '.') {
                p->walls[r][c] = '-';
            } else if (ch == '*') {
                if (p->bomb_count < V30_MAX_BOMBS) {
                    p->bombs[p->bomb_count++] = v30_make_point(r, c);
                }
                p->walls[r][c] = '-';
            } else if (ch >= 'A' && ch <= 'Z') {
                int id = ch - 'A';
                boxes_tmp[id] = v30_make_point(r, c);
                has_box[id] = true;
                p->walls[r][c] = '-';
            } else if (ch >= '0' && ch <= '9') {
                int id = ch - '0';
                goals_tmp[id] = v30_make_point(r, c);
                has_goal[id] = true;
                p->walls[r][c] = '-';
            } else if (ch == '@') {
                // v30-port-parse-at-fix: 玩家位置字符, 1:1 ahead.cpp parseProblem 漏 (mao 那份
                // ahead.cpp L457 同样会报 'unknown map char: @', 但 ahead.cpp 测试用例无 @ 所以不暴露)
                // ahead.cpp 自身 Problem struct 没 player 字段, 我们 V30Problem 也没, 所以 @ 当空地
                // 跟 ahead.cpp 行为一致; v23 solver (semantic_solver_port.cpp L1764) 单独记录 player
                p->walls[r][c] = '-';
            } else {
                return -3;  // 未知字符
            }
        }
    }

    // n = max(box, goal) prefix count (A-J 一一对应 0-9)
    int n = 0;
    for (int i = 0; i < 10; ++i) {
        if (has_box[i] || has_goal[i]) n = i + 1;
    }
    // 错误检查: 字母 id 超过 9 (K-Z) 不允许 (v30 限制 A-J)
    for (int i = 10; i < 26; ++i) {
        if (has_box[i]) return -4;
    }
    // 一一对应
    for (int i = 0; i < n; ++i) {
        if (!has_box[i]) return -5;
        if (!has_goal[i]) return -6;
        p->boxes[i] = boxes_tmp[i];
        p->goals[i] = goals_tmp[i];
    }
    p->box_count = n;
    return 0;
}

// =============================================================================
// 障碍物修改 (ahead.cpp L506-535)
// =============================================================================

// 把指定 box / bomb 位置变墙 (其他不变), 返回新 grid
int v30_with_dynamic_obstacles(const V30Problem* p,
                                const int* box_ids, int box_count,
                                const int* bomb_ids, int bomb_count,
                                char out_grid[V30_MAX_ROWS][V30_MAX_COLS])
{
    if (p == ((void*)0) || out_grid == ((void*)0)) return -1;

    // 复制 walls
    for (int r = 0; r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < V30_MAX_COLS; ++c) {
            out_grid[r][c] = p->walls[r][c];
        }
    }

    // box -> 墙 (inBounds 等价)
    for (int i = 0; i < box_count; ++i) {
        int id = box_ids[i];
        if (id < 0 || id >= p->box_count) continue;
        int r = (int)p->boxes[id].x;
        int c = (int)p->boxes[id].y;
        if (r >= 0 && r < V30_MAX_ROWS && c >= 0 && c < V30_MAX_COLS) {
            out_grid[r][c] = '#';
        }
    }
    // bomb -> 墙
    for (int i = 0; i < bomb_count; ++i) {
        int id = bomb_ids[i];
        if (id < 0 || id >= p->bomb_count) continue;
        int r = (int)p->bombs[id].x;
        int c = (int)p->bombs[id].y;
        if (r >= 0 && r < V30_MAX_ROWS && c >= 0 && c < V30_MAX_COLS) {
            out_grid[r][c] = '#';
        }
    }
    return 0;
}

// bitmask -> 未推箱子 ID 列表 (排除 current_box, 排除已推)
int v30_obstacle_ids_for_mask(int n, int delivered_mask, int current_box,
                              int* out, int max_out)
{
    if (out == ((void*)0) || max_out <= 0) return 0;
    int count = 0;
    for (int i = 0; i < n; ++i) {
        if (i == current_box) continue;
        if ((delivered_mask & (1 << i)) == 0) {
            if (count < max_out) {
                out[count++] = i;
            }
        }
    }
    return count;
}

// =============================================================================
// 爆炸 (ahead.cpp L634-657, 沿用当前 BOMB_BLAST_RADIUS=0 即 1x1 模式)
// =============================================================================

// 内部 helper: 检查 (r,c) 是不是内部墙 (ahead.cpp L206-211)
static int v30_is_internal_wall(const char grid[V30_MAX_ROWS][V30_MAX_COLS],
                                int rows, int cols,
                                int r, int c)
{
    if (r <= 0 || r >= rows - 1) return 0;
    if (c <= 0 || c >= cols - 1) return 0;
    if (r >= V30_MAX_ROWS || c >= V30_MAX_COLS) return 0;
    if (grid[r][c] != '#') return 0;
    return 1;
}

// 爆炸影响内墙列表 (BOMB_BLAST_RADIUS=0 -> 仅中心 1 格, 跟当前 cpp 1x1 一致)
int v30_explosion_removed_walls(const char grid[V30_MAX_ROWS][V30_MAX_COLS],
                                 int rows, int cols,
                                 point center, point* out_removed, int max_out)
{
    if (out_removed == ((void*)0) || max_out <= 0) return 0;
    if (!v30_is_internal_wall(grid, rows, cols, (int)center.x, (int)center.y)) return 0;

    // 当前设计: 1x1 模式, 只炸中心 1 格 (即 wall 自身)
    // 改成 3x3 模式: 把这段替换为
    //   int radius = 1;
    //   for dr in [-1,0,1], for dc in [-1,0,1]: 检查角格 + 收集
    if (max_out > 0) {
        out_removed[0] = center;
    }
    return 1;
}

// 复制 grid + 把爆炸影响内墙变空 (ahead.cpp L649-657)
void v30_apply_explosion(const char in[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
                          point center, char out[V30_MAX_ROWS][V30_MAX_COLS])
{
    if (in == ((void*)0) || out == ((void*)0)) return;
    for (int r = 0; r < rows && r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < cols && c < V30_MAX_COLS; ++c) {
            out[r][c] = in[r][c];
        }
    }
    point removed[V30_MAX_REMOVED];
    int n = v30_explosion_removed_walls(in, rows, cols, center, removed, V30_MAX_REMOVED);
    for (int i = 0; i < n; ++i) {
        int r = (int)removed[i].x;
        int c = (int)removed[i].y;
        if (r >= 0 && r < rows && c >= 0 && c < cols) {
            out[r][c] = '-';
        }
    }
}

// =============================================================================
// bomb_table 预处理 (v30 文档 §一.2, ahead.cpp 没独立函数, 本移植新写)
// =============================================================================
// 简化版: 只填 wall / removed_walls / affected_cells
//   new_nodes / new_edges 留 0 (ahead.cpp chooseBombForBox 现场算, 不预存)
//   后续性能优化可补: 对每面墙临时重建 G_base_temp, 对比 G_base 找 new_edges
// 跟当前 cpp BOMB_BLAST_RADIUS=0 (1x1) 一致: 每面墙 1 个 removed = 中心 1 格
// =============================================================================
int v30_build_bomb_table(V30BombTable* table,
                          const char grid[V30_MAX_ROWS][V30_MAX_COLS],
                          int rows, int cols)
{
    if (table == ((void*)0) || grid == ((void*)0)) return -1;
    memset(table, 0, sizeof(*table));

    int count = 0;
    for (int r = 1; r < rows - 1 && r < V30_MAX_ROWS; ++r) {
        for (int c = 1; c < cols - 1 && c < V30_MAX_COLS; ++c) {
            if (grid[r][c] != '#') continue;
            if (count >= V30_MAX_WALLS || count >= V30_MAX_BOMB_DELTAS) break;

            V30BombDelta* d = &table->deltas[count];
            d->wall = v30_make_point(r, c);
            // 1x1 模式: 仅中心 1 格
            d->removed_walls[0] = d->wall;
            d->removed_count = 1;
            // affected_cells: 爆炸影响的格子 = removed_walls
            for (int i = 0; i < d->removed_count; ++i) {
                d->affected_cells[i][0] = d->removed_walls[i].x;
                d->affected_cells[i][1] = d->removed_walls[i].y;
            }
            d->affected_count = d->removed_count;
            // new_nodes / new_edges 留 0 (ahead.cpp 没这俩字段)
            table->wall_list[count] = count;
            ++count;
        }
    }
    table->wall_count = count;
    return count;
}

// =============================================================================
// 桥接炸弹: 3 段启发式 (ahead.cpp L659-786)
// =============================================================================

// 内部 helper: 检查 cell (r,c) 在 movement_grid 上是否空 (不是墙/越界)
static int v30_cell_passable(const char grid[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
                              int r, int c)
{
    if (r < 0 || r >= rows || c < 0 || c >= cols) return 0;
    if (r >= V30_MAX_ROWS || c >= V30_MAX_COLS) return 0;
    if (grid[r][c] == '#') return 0;
    return 1;
}

// 从 bomb_start 出发沿 out_edges BFS, 找所有可推到 (car 站位合法) 的内墙
// (ahead.cpp L659-694 pushableWallsForBomb)
int v30_pushable_walls_for_bomb(
    const char walls[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
    const char movement_grid[V30_MAX_ROWS][V30_MAX_COLS],
    point bomb_start, point* out_walls, int max_out)
{
    if (walls == ((void*)0) || movement_grid == ((void*)0) ||
        out_walls == ((void*)0) || max_out <= 0) {
        return 0;
    }

    // 1) 在 movement_grid 上 build graph + 找 bomb_start 所属节点 + 可达集
    // v30-graph-heap-fix: V30Graph 改 SDRAM 堆分配, 引用别名 g 保持下方代码不变
    V30Graph* v30_graph_buf = (V30Graph*)solver_malloc(sizeof(V30Graph));
    if (v30_graph_buf == ((void*)0)) return 0;
    V30Graph& g = *v30_graph_buf;
    memset(&g, 0, sizeof(g));
    for (int r = 0; r < rows && r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < cols && c < V30_MAX_COLS; ++c) {
            g.grid[r][c] = movement_grid[r][c];
        }
    }
    g.rows = (rows < V30_MAX_ROWS) ? rows : V30_MAX_ROWS;
    g.cols = (cols < V30_MAX_COLS) ? cols : V30_MAX_COLS;
    v30_build_graph(&g);

    int start = g.cell_node[(int)bomb_start.x][(int)bomb_start.y];
    if (start < 0) { solver_free(v30_graph_buf); return 0; }

    int reachable[V30_MAX_NODES];
    int reachable_count = v30_reachable_nodes(&g, start, 0, reachable, V30_MAX_NODES);
    // 加速: bool 标记
    bool reach_mark[V30_MAX_NODES] = {false};
    for (int i = 0; i < reachable_count; ++i) {
        if (reachable[i] >= 0 && reachable[i] < V30_MAX_NODES) {
            reach_mark[reachable[i]] = true;
        }
    }

    // 2) 遍历所有 internal wall, 检查 4 邻: adj 可达 + stand 合法 -> car 站位合法
    int out_count = 0;
    for (int r = 1; r < rows - 1 && r < V30_MAX_ROWS; ++r) {
        for (int c = 1; c < cols - 1 && c < V30_MAX_COLS; ++c) {
            if (walls[r][c] != '#') continue;  // 不是内墙

            int can_push = 0;
            for (int k = 0; k < 4; ++k) {
                int adj_r = r - V30_DR[k];
                int adj_c = c - V30_DC[k];
                if (!v30_cell_passable(movement_grid, rows, cols, adj_r, adj_c)) continue;
                int adj_node = g.cell_node[adj_r][adj_c];
                if (adj_node < 0 || !reach_mark[adj_node]) continue;

                int stand_r = adj_r - V30_DR[k];
                int stand_c = adj_c - V30_DC[k];
                if (!v30_cell_passable(movement_grid, rows, cols, stand_r, stand_c)) continue;

                can_push = 1;
                break;
            }
            if (can_push) {
                if (out_count < max_out) {
                    out_walls[out_count++] = v30_make_point(r, c);
                }
            }
        }
    }
    solver_free(v30_graph_buf);
    return out_count;
}

// 评分排序 (ahead.cpp L696-710 betterBombChoice)
// 返回 1 表示 b 比 a 优, 0 表示 a 保持
int v30_better_bomb_choice(const V30BombChoice* a, const V30BombChoice* b)
{
    if (!a->valid) return 1;   // a 无效, b 优
    if (!b->valid) return 0;   // b 无效, a 优

    if (a->direct != b->direct) {
        return a->direct ? 0 : 1;  // direct=true 优
    }
    if (a->direct && b->direct) {
        if (a->after_dist != b->after_dist) return a->after_dist < b->after_dist;
        if (a->removed_count != b->removed_count) return a->removed_count < b->removed_count;
        if (a->bomb_id != b->bomb_id) return a->bomb_id < b->bomb_id;
        // wall 字典序: 跟 ahead.cpp Pos operator< 一致 (先 r=x 再 c=y)
        if (a->wall.x != b->wall.x) return a->wall.x < b->wall.x;
        return a->wall.y < b->wall.y;
    }
    // 都非 direct: score 大的优
    if (a->score != b->score) return a->score > b->score;
    if (a->removed_count != b->removed_count) return a->removed_count < b->removed_count;
    if (a->bomb_id != b->bomb_id) return a->bomb_id < b->bomb_id;
    if (a->wall.x != b->wall.x) return a->wall.x < b->wall.x;
    return a->wall.y < b->wall.y;
}

// 3 段启发式选最佳桥接炸弹 (ahead.cpp L712-786 chooseBombForBox)
V30BombChoice v30_choose_bomb_for_box(const V30Problem* p,
                                       int delivered_mask, int box_id,
                                       const int* unused_bombs, int unused_count)
{
    V30BombChoice best;
    memset(&best, 0, sizeof(best));
    best.valid = false;

    if (p == ((void*)0) || box_id < 0 || box_id >= p->box_count) return best;

    // 算 obstacles (未推 box, 排除 current_box)
    int obstacles[V30_MAX_BOXES];
    int obstacles_count = v30_obstacle_ids_for_mask(p->box_count, delivered_mask, box_id,
                                                     obstacles, V30_MAX_BOXES);

    // base_g = G_base 跟其他未推 box + unused bombs 当墙
    // v30-graph-heap-fix: base_g/after_g 改 SDRAM 堆分配 (两图各 ~100KB, 不能放栈),
    //   各只分配一次, 函数所有 return 前释放; after_g 在下方循环内复用同一缓冲。
    V30Graph* v30_base_buf  = (V30Graph*)solver_malloc(sizeof(V30Graph));
    V30Graph* v30_after_buf = (V30Graph*)solver_malloc(sizeof(V30Graph));
    if (v30_base_buf == ((void*)0) || v30_after_buf == ((void*)0)) {
        if (v30_base_buf)  solver_free(v30_base_buf);
        if (v30_after_buf) solver_free(v30_after_buf);
        return best;  // best.valid=false (分配失败安全退回)
    }
    V30Graph& base_g = *v30_base_buf;
    {
        char obs_grid[V30_MAX_ROWS][V30_MAX_COLS];
        v30_with_dynamic_obstacles(p, obstacles, obstacles_count,
                                    unused_bombs, unused_count, obs_grid);
        memset(&base_g, 0, sizeof(base_g));
        for (int r = 0; r < V30_MAX_ROWS; ++r) {
            for (int c = 0; c < V30_MAX_COLS; ++c) {
                base_g.grid[r][c] = obs_grid[r][c];
            }
        }
        base_g.rows = V30_MAX_ROWS;
        base_g.cols = V30_MAX_COLS;
        v30_build_graph(&base_g);
    }

    int base_start = base_g.cell_node[(int)p->boxes[box_id].x][(int)p->boxes[box_id].y];
    int base_target = base_g.cell_node[(int)p->goals[box_id].x][(int)p->goals[box_id].y];

    // 如果直接可达, 不需要炸弹
    V30PathResult base_path;
    if (base_start >= 0 && base_target >= 0) {
        v30_shortest_path(&base_g, base_start, base_target, &base_path);
        if (base_path.ok) { solver_free(v30_base_buf); solver_free(v30_after_buf); return best; }
    }

    // 算 old_box_cells (S_box) + old_target_cells (S_target)
    point old_box_cells[V30_MAX_GRID_CELLS];
    int old_box_count = 0;
    point old_target_cells[V30_MAX_GRID_CELLS];
    int old_target_count = 0;
    {
        int nodes_buf[V30_MAX_NODES];
        if (base_start >= 0) {
            int n = v30_reachable_nodes(&base_g, base_start, 0, nodes_buf, V30_MAX_NODES);
            old_box_count = v30_cells_for_nodes(&base_g, nodes_buf, n,
                                                  old_box_cells, V30_MAX_GRID_CELLS);
        }
        if (base_target >= 0) {
            int n = v30_reachable_nodes(&base_g, base_target, 1, nodes_buf, V30_MAX_NODES);
            old_target_count = v30_cells_for_nodes(&base_g, nodes_buf, n,
                                                     old_target_cells, V30_MAX_GRID_CELLS);
        }
    }

    // 遍历 unused_bombs
    for (int bi = 0; bi < unused_count; ++bi) {
        int bomb_id = unused_bombs[bi];
        if (bomb_id < 0 || bomb_id >= p->bomb_count) continue;

        // other_bombs = unused_bombs \ {bomb_id}
        int other_bombs[V30_MAX_BOMBS];
        int other_count = 0;
        for (int i = 0; i < unused_count; ++i) {
            if (unused_bombs[i] != bomb_id) {
                other_bombs[other_count++] = unused_bombs[i];
            }
        }
        // all_remaining_boxes: 未推所有 box (包括 current_box 自身, 因为 bomb 当作要推开这些)
        int all_remaining[V30_MAX_BOXES];
        int all_remaining_count = 0;
        for (int i = 0; i < p->box_count; ++i) {
            if ((delivered_mask & (1 << i)) == 0) {
                all_remaining[all_remaining_count++] = i;
            }
        }

        // bomb_movement_grid: walls + all_remaining 当墙 + other_bombs 当墙
        char bomb_movement_grid[V30_MAX_ROWS][V30_MAX_COLS];
        v30_with_dynamic_obstacles(p, all_remaining, all_remaining_count,
                                    other_bombs, other_count, bomb_movement_grid);

        // candidates: bomb 可推到的内墙 (考虑 car 站位)
        point wall_cands[V30_MAX_WALLS];
        int wall_cand_count = v30_pushable_walls_for_bomb(
            p->walls, V30_MAX_ROWS, V30_MAX_COLS,
            bomb_movement_grid, p->bombs[bomb_id],
            wall_cands, V30_MAX_WALLS);

        for (int wi = 0; wi < wall_cand_count; ++wi) {
            point wall = wall_cands[wi];

            // 1) 爆炸影响列表 (1x1 模式: 仅自身)
            point removed[V30_MAX_REMOVED];
            int removed_count = v30_explosion_removed_walls(
                p->walls, V30_MAX_ROWS, V30_MAX_COLS,
                wall, removed, V30_MAX_REMOVED);
            if (removed_count == 0) continue;

            // 2) 炸后地图
            char after_walls[V30_MAX_ROWS][V30_MAX_COLS];
            v30_apply_explosion(p->walls, V30_MAX_ROWS, V30_MAX_COLS,
                                  wall, after_walls);

            // 3) 炸后 G_base (考虑 obstacles + other_bombs)
            // v30-graph-heap-fix: 复用预分配的 after 缓冲, 每轮 memset 重置 (见下)
            V30Graph& after_g = *v30_after_buf;
            {
                char after_obs[V30_MAX_ROWS][V30_MAX_COLS];
                v30_with_dynamic_obstacles(p, obstacles, obstacles_count,
                                            other_bombs, other_count, after_obs);
                // 在 after_obs 上炸 (但 after_walls 已经炸了, 所以用 after_walls + obstacles)
                // 实际: after_walls 已经是炸后 walls, 直接把 obstacles 叠加
                for (int i = 0; i < obstacles_count; ++i) {
                    int id = obstacles[i];
                    if (id < 0 || id >= p->box_count) continue;
                    int rr = (int)p->boxes[id].x;
                    int cc = (int)p->boxes[id].y;
                    if (rr >= 0 && rr < V30_MAX_ROWS && cc >= 0 && cc < V30_MAX_COLS) {
                        after_walls[rr][cc] = '#';
                    }
                }
                for (int i = 0; i < other_count; ++i) {
                    int id = other_bombs[i];
                    if (id < 0 || id >= p->bomb_count) continue;
                    int rr = (int)p->bombs[id].x;
                    int cc = (int)p->bombs[id].y;
                    if (rr >= 0 && rr < V30_MAX_ROWS && cc >= 0 && cc < V30_MAX_COLS) {
                        after_walls[rr][cc] = '#';
                    }
                }
                memset(&after_g, 0, sizeof(after_g));
                for (int r = 0; r < V30_MAX_ROWS; ++r) {
                    for (int c = 0; c < V30_MAX_COLS; ++c) {
                        after_g.grid[r][c] = after_walls[r][c];
                    }
                }
                after_g.rows = V30_MAX_ROWS;
                after_g.cols = V30_MAX_COLS;
                v30_build_graph(&after_g);
            }

            int after_start = after_g.cell_node[(int)p->boxes[box_id].x][(int)p->boxes[box_id].y];
            int after_target = after_g.cell_node[(int)p->goals[box_id].x][(int)p->goals[box_id].y];

            V30PathResult after_path;
            bool path_ok = false;
            if (after_start >= 0 && after_target >= 0) {
                v30_shortest_path(&after_g, after_start, after_target, &after_path);
                path_ok = after_path.ok;
            }

            V30BombChoice cand;
            memset(&cand, 0, sizeof(cand));
            cand.valid = true;
            cand.bomb_id = bomb_id;
            cand.box_id = box_id;
            cand.wall = wall;
            for (int k = 0; k < removed_count && k < V30_MAX_REMOVED; ++k) {
                cand.removed_walls[k] = removed[k];
            }
            cand.removed_count = removed_count;

            if (path_ok) {
                cand.direct = true;
                cand.after_dist = after_path.dist;
                cand.score = 1000000 - after_path.dist;
            } else {
                // 算 S_box 扩展 + S_target 扩展
                point new_box_cells[V30_MAX_GRID_CELLS];
                int new_box_count = 0;
                point new_target_cells[V30_MAX_GRID_CELLS];
                int new_target_count = 0;
                int nodes_buf[V30_MAX_NODES];
                if (after_start >= 0) {
                    int n = v30_reachable_nodes(&after_g, after_start, 0, nodes_buf, V30_MAX_NODES);
                    new_box_count = v30_cells_for_nodes(&after_g, nodes_buf, n,
                                                          new_box_cells, V30_MAX_GRID_CELLS);
                }
                if (after_target >= 0) {
                    int n = v30_reachable_nodes(&after_g, after_target, 1, nodes_buf, V30_MAX_NODES);
                    new_target_count = v30_cells_for_nodes(&after_g, nodes_buf, n,
                                                             new_target_cells, V30_MAX_GRID_CELLS);
                }
                int box_gain = v30_new_cell_count(new_box_cells, new_box_count,
                                                    old_box_cells, old_box_count);
                int target_gain = v30_new_cell_count(new_target_cells, new_target_count,
                                                       old_target_cells, old_target_count);
                cand.score = box_gain * 2 + target_gain;
                if (cand.score <= 0) cand.valid = false;
            }

            if (v30_better_bomb_choice(&cand, &best)) {
                best = cand;
            }
        }
    }

    solver_free(v30_base_buf);
    solver_free(v30_after_buf);
    return best;
}

// =============================================================================
// 多箱推箱 (ahead.cpp L537-632 solveStep + solveMultiBox)
// =============================================================================

// 单 box 推箱 (ahead.cpp L537-557 solveStep)
V30StepPlan v30_solve_step(const V30Problem* p, int delivered_mask, int box_id,
                            const int* blocking_bombs, int blocking_count)
{
    V30StepPlan step;
    memset(&step, 0, sizeof(step));
    step.box = box_id;
    step.dist = -1;
    if (p == ((void*)0) || box_id < 0 || box_id >= p->box_count) return step;

    int obstacles[V30_MAX_BOXES];
    int obstacles_count = v30_obstacle_ids_for_mask(p->box_count, delivered_mask, box_id,
                                                     obstacles, V30_MAX_BOXES);

    char obs_grid[V30_MAX_ROWS][V30_MAX_COLS];
    v30_with_dynamic_obstacles(p, obstacles, obstacles_count,
                                blocking_bombs, blocking_count, obs_grid);

    V30Graph* v30_graph_buf = (V30Graph*)solver_malloc(sizeof(V30Graph));
    if (v30_graph_buf == ((void*)0)) return step;  // step.dist=-1 (不可达)
    V30Graph& g = *v30_graph_buf;
    memset(&g, 0, sizeof(g));
    for (int r = 0; r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < V30_MAX_COLS; ++c) {
            g.grid[r][c] = obs_grid[r][c];
        }
    }
    g.rows = V30_MAX_ROWS;
    g.cols = V30_MAX_COLS;
    v30_build_graph(&g);

    int start = g.cell_node[(int)p->boxes[box_id].x][(int)p->boxes[box_id].y];
    int target = g.cell_node[(int)p->goals[box_id].x][(int)p->goals[box_id].y];

    V30PathResult path;
    if (start >= 0 && target >= 0) {
        v30_shortest_path(&g, start, target, &path);
    }
    if (path.ok) {
        step.dist = path.dist;
        step.node_path_count = path.node_count;
        for (int i = 0; i < path.node_count; ++i) step.node_path[i] = path.nodes[i];
    }
    solver_free(v30_graph_buf);
    return step;
}

// n! 排列 bitmask DP (ahead.cpp L559-632 solveMultiBox)
V30MultiPlan v30_solve_multi_box(const V30Problem* p,
                                  const int* blocking_bombs, int blocking_count)
{
    V30MultiPlan plan;
    memset(&plan, 0, sizeof(plan));
    if (p == ((void*)0)) {
        snprintf(plan.reason, sizeof(plan.reason), "null problem");
        return plan;
    }

    int n = p->box_count;
    if (n == 0) {
        plan.ok = true;
        plan.total_dist = 0;
        return plan;
    }
    if (n > V30_MAX_BOXES) {
        snprintf(plan.reason, sizeof(plan.reason), "too many boxes for bitmask DP");
        return plan;
    }
    // RT1064 SRAM 限制: cache 大小限制 5 箱比赛 (1<<5=32 states max)
    // 旧 (1<<10=1024) -> 2.7MB 装不下 RT1064 DTCM 256KB + OCRAM 768KB
    // 新 (32) -> 32 * 10 * 268B = 86KB, 装得下
    if (n > 5) {
        snprintf(plan.reason, sizeof(plan.reason),
                 "n=%d > 5 (RT1064 SRAM limit, cache[32][V30_MAX_BOXES])", n);
        return plan;
    }

    int states = 1 << n;
    // 栈上分配 (4KB * 3) + 静态分配 cache (86KB .bss 段, RT1064 OCRAM 装得下,
    // 避免栈爆). static 数组跨调用残留, 函数内 memset 0 解决.
    int dp[1 << V30_MAX_BOXES];
    int prev_mask[1 << V30_MAX_BOXES];
    int prev_box[1 << V30_MAX_BOXES];
    for (int i = 0; i < states; ++i) {
        dp[i] = 0x7FFFFFFF;  // INF
        prev_mask[i] = -1;
        prev_box[i] = -1;
    }
    dp[0] = 0;

    // 缓存 (state, box) -> StepPlan, 避免重复算 solveStep
    // RT1064 SRAM 限制: 限制到 32 states (= 1<<5, 5 箱比赛上限)
    //   cache[32][V30_MAX_BOXES] = 32 * 10 * 268B = 86KB, 装得下
    // 旧 (cache[1<<10=1024][10]) -> 2.7MB 装不下 RT1064 SRAM
    // 安全: n>5 已在上面早退, mask 永远 <= 31, cache 索引安全
    static V30StepPlan cache[32][V30_MAX_BOXES];
    static bool cache_ready[32][V30_MAX_BOXES];
    memset(cache_ready, 0, sizeof(cache_ready));

    for (int mask = 0; mask < states; ++mask) {
        if (dp[mask] == 0x7FFFFFFF) continue;
        for (int box_id = 0; box_id < n; ++box_id) {
            if (mask & (1 << box_id)) continue;
            if (!cache_ready[mask][box_id]) {
                cache[mask][box_id] = v30_solve_step(p, mask, box_id,
                                                      blocking_bombs, blocking_count);
                cache_ready[mask][box_id] = true;
            }
            V30StepPlan step = cache[mask][box_id];
            if (step.dist < 0) continue;  // INF / 不可达
            int next_mask = mask | (1 << box_id);
            int next_cost = dp[mask] + step.dist;
            if (next_cost < dp[next_mask]) {
                dp[next_mask] = next_cost;
                prev_mask[next_mask] = mask;
                prev_box[next_mask] = box_id;
            }
        }
    }

    int full = states - 1;
    if (dp[full] == 0x7FFFFFFF) {
        snprintf(plan.reason, sizeof(plan.reason), "no box order can reach every paired target");
        return plan;
    }

    plan.ok = true;
    plan.total_dist = dp[full];

    // 反推 order
    int reverse_order[V30_MAX_BOXES];
    int reverse_count = 0;
    for (int mask = full; mask != 0; mask = prev_mask[mask]) {
        int box_id = prev_box[mask];
        if (box_id >= 0 && box_id < n) {
            reverse_order[reverse_count++] = box_id;
        } else {
            break;
        }
    }
    for (int i = 0; i < reverse_count; ++i) {
        plan.order[i] = reverse_order[reverse_count - 1 - i];
    }
    plan.order_count = reverse_count;

    // 沿 order 收集 steps
    int mask = 0;
    for (int i = 0; i < plan.order_count; ++i) {
        int box_id = plan.order[i];
        if (!cache_ready[mask][box_id]) {
            cache[mask][box_id] = v30_solve_step(p, mask, box_id,
                                                  blocking_bombs, blocking_count);
            cache_ready[mask][box_id] = true;
        }
        plan.steps[i] = cache[mask][box_id];
        ++plan.step_count;
        mask |= (1 << box_id);
    }
    return plan;
}

// =============================================================================
// searchStatePlan (ahead.cpp L888-985) - 状态空间 DFS 搜索
// =============================================================================
// 当前 C5 实现: 退化到 v30_solve_multi_box (即不用炸弹)
// 完整迭代版 (ahead.cpp 递归) 需要 snapshot 字段 + 死状态回退机制,
// 留 v30 后续跟进 (v30.1 任务).
// 简化: dead_states 池 + 显式栈 + V30SearchFrame 结构已写好, 但
// v30_solve_with_bombs 当前不调用它们 (直接走 multi_box).
// =============================================================================

// =============================================================================
// searchStatePlan (ahead.cpp L888-985) - 状态空间 DFS 搜索 (v30.1 完整版)
// =============================================================================
// 完整版 1:1 移植 ahead.cpp searchStatePlan + solveWithBombs (L987-1018):
//   - DFS 推 + 炸, dead_states 剪枝 (rejected_actions/rejected_plans 比赛不用)
//   - 真 C 递归 (ahead.cpp 也是真 C++ 递归, 函数局部 walls 拷贝, 不需显式栈)
//   - 死状态池 static V30StateKey[1024] (RT1064 SRAM 装得下, 见下)
//   - fallback: 失败时调 v30_solve_multi_box (跟 ahead.cpp L1001 1:1)
// 替代 C5 退化版 v30_solve_with_bombs (L1177 旧, 调 v30_solve_multi_box 不调 searchStatePlan)
// 比赛最大 5 箱 (1<<5=32 states) + 5 炸 (10 步), 递归深度 ~10, 任务栈 64KB 装得下
//
// 静态 .bss 预算 (跟 v30_solve_multi_box cache 一起算, 见 L1054 注释):
//   V30_MAX_DEAD_STATES=1024 * V30StateKey(300B) = 307KB
//   cache[32][V30_MAX_BOXES] = 86KB
//   总 v30 静态 .bss = 393KB (RT1064 DTCM 448K + OCRAM 512K = 960K 装得下)
// v30.1-link-fix-retry: 1024 * 300B = 307KB 装不下 DTCM (DTCM 431K - v23 159K - 其他 22K ≈ 250K)
// 比赛 max 5 箱 = 1<<5=32 states × 4 branches = 128 entries 够, 128*300B = 38400B ≈ 37.5KB
#define V30_MAX_DEAD_STATES     128
#define V30_MAX_STACK_DEPTH     64      // 留 (ahead.cpp 真递归不需, v30.2 备选)
#define V30_MAX_HASH_LEN        300     // 16*16 + 16'\n' = 272, 留余量 (旧 1024 装不下 .bss)

// 状态键 (dead_states 去重用, 简化版只存 make_state_key 输出的 string)
// 完整版 delivered/used/walls 字段 (C5 留的 4 字段版) 不需要 — dead_states 用 strcmp 去重
typedef struct {
    char key[V30_MAX_HASH_LEN];
} V30StateKey;

// 显式栈 (留 v30.2 备选, ahead.cpp 是真递归, 当前不用)
#if 0
typedef struct {
    int delivered_mask;
    int used_bomb_mask;
    char walls[V30_MAX_ROWS][V30_MAX_COLS];
    int push_cursor;
    int bomb_cursor;
    V30BombAction bomb_action;
    bool bomb_in_progress;
} V30SearchFrame;
#endif

// dead_states 池 (函数内 static, 跨调用保留, 每次 v30_solve_with_bombs 入口 v30_dead_clear 重置)
static V30StateKey s_v30_dead_keys[V30_MAX_DEAD_STATES];
static int s_v30_dead_count = 0;

static void v30_dead_clear(void) { s_v30_dead_count = 0; }

// 检查 key 是否在 dead_states 池中
static bool v30_dead_contains(const char* key) {
    for (int i = 0; i < s_v30_dead_count; ++i) {
        if (strcmp(s_v30_dead_keys[i].key, key) == 0) {
            return true;
        }
    }
    return false;
}

// 插入 key 到 dead_states 池 (满了就丢, 比赛 max 5 箱 ~160 states visited, 1024 够)
static void v30_dead_insert(const char* key) {
    if (s_v30_dead_count >= V30_MAX_DEAD_STATES) return;
    strncpy(s_v30_dead_keys[s_v30_dead_count].key, key, V30_MAX_HASH_LEN - 1);
    s_v30_dead_keys[s_v30_dead_count].key[V30_MAX_HASH_LEN - 1] = '\0';
    s_v30_dead_count++;
}

// 编码 walls 到 char[] (C5 留, ahead.cpp encodeWalls L788-794 1:1 移植, 加 max_out 边界检查)
static int v30_encode_walls(const char walls[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
                             char* out, int max_out)
{
    if (out == ((void*)0) || max_out <= 0) return 0;
    int pos = 0;
    for (int r = 0; r < rows && r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < cols && c < V30_MAX_COLS; ++c) {
            if (pos < max_out - 2) {
                out[pos++] = walls[r][c];
            }
        }
        if (pos < max_out - 1) out[pos++] = '\n';
    }
    out[pos] = '\0';
    return pos;
}

// makeStateKey: walls 编码 + delivered/used mask 拼成 1 个 char[] (ahead.cpp L797-801 1:1)
static void v30_make_state_key(const char walls[V30_MAX_ROWS][V30_MAX_COLS], int rows, int cols,
                                int delivered_mask, int used_bomb_mask,
                                char* out, int max_out)
{
    if (out == ((void*)0) || max_out <= 0) return;
    int pos = snprintf(out, max_out, "%d|%d\n", delivered_mask, used_bomb_mask);
    if (pos < 0 || pos >= max_out) return;
    v30_encode_walls(walls, rows, cols, out + pos, max_out - pos);
}

// bombIdsByUsedMask (ahead.cpp L828-835 1:1): 取 used 或 unused 炸弹 ID 列表
static int v30_bomb_ids_by_used_mask(const V30Problem* p, int used_bomb_mask,
                                      bool want_used, int* out, int max_out)
{
    int n = 0;
    if (p == ((void*)0) || out == ((void*)0) || max_out <= 0) return 0;
    for (int i = 0; i < p->bomb_count; ++i) {
        bool used = (used_bomb_mask & (1 << i)) != 0;
        if (used == want_used) {
            if (n < max_out) out[n++] = i;
        }
    }
    return n;
}

// remainingBoxIds (ahead.cpp L498-504 1:1): 取 delivered_mask=0 的箱 ID 列表
static int v30_remaining_box_ids(int n, int delivered_mask, int* out, int max_out)
{
    int cnt = 0;
    if (out == ((void*)0) || max_out <= 0) return 0;
    for (int i = 0; i < n; ++i) {
        if ((delivered_mask & (1 << i)) == 0) {
            if (cnt < max_out) out[cnt++] = i;
        }
    }
    return cnt;
}

// makePushActionId (ahead.cpp L803-807 1:1): "P:0" / "P:1" / ...
static void v30_make_push_action_id(int box_id, char* out, int max_out)
{
    if (out == ((void*)0) || max_out <= 0) return;
    snprintf(out, max_out, "P:%d", box_id);
}

// makeBombActionId (ahead.cpp L809-813 1:1): "B:0:r,c"
static void v30_make_bomb_action_id(int bomb_id, point wall, char* out, int max_out)
{
    if (out == ((void*)0) || max_out <= 0) return;
    snprintf(out, max_out, "B:%d:%d,%d", bomb_id, (int)wall.x, (int)wall.y);
}

// pushStepsToPlan (ahead.cpp L837-847 1:1): V30StepPlan[] -> V30MultiPlan
static void v30_push_steps_to_plan(const V30StepPlan* steps, int step_count,
                                    V30MultiPlan* out)
{
    if (out == ((void*)0)) return;
    memset(out, 0, sizeof(*out));
    out->ok = true;
    out->total_dist = 0;
    for (int i = 0; i < step_count && i < V30_MAX_BOXES; ++i) {
        out->steps[i] = steps[i];
        out->order[i] = steps[i].box;
        if (steps[i].dist != 0x7FFFFFFF /* INF */) {
            out->total_dist += steps[i].dist;
        }
    }
    out->step_count = step_count;
    out->order_count = step_count;
}

// pushActionText (ahead.cpp L849-855 1:1): "push A -> 0, dist=N, nodes=[0,1,2]"
static void v30_push_action_text(const V30StepPlan* step, char* out, int max_out)
{
    if (out == ((void*)0) || max_out <= 0 || step == ((void*)0)) return;
    int pos = snprintf(out, max_out, "push %c -> %d, dist=%d, nodes=[",
                       'A' + step->box, step->box, step->dist);
    if (pos < 0 || pos >= max_out) { out[max_out - 1] = '\0'; return; }
    for (int i = 0; i < step->node_path_count && i < V30_MAX_NODES; ++i) {
        int n = snprintf(out + pos, max_out - pos, "%s%d", (i == 0 ? "" : ","), step->node_path[i]);
        if (n < 0 || pos + n >= max_out) break;
        pos += n;
    }
    snprintf(out + pos, max_out - pos, "]");
}

// bombActionText (ahead.cpp L857-865 1:1): "bomb 0 (r,c) -> wall (r,c), removed ..."
static void v30_bomb_action_text(const V30BombAction* action, const V30Problem* p,
                                  char* out, int max_out)
{
    if (out == ((void*)0) || max_out <= 0 || action == ((void*)0) || p == ((void*)0)) return;
    int pos = snprintf(out, max_out, "bomb %d %d,%d -> wall %d,%d, removed",
                       action->bomb_id,
                       (int)p->bombs[action->bomb_id].x, (int)p->bombs[action->bomb_id].y,
                       (int)action->wall.x, (int)action->wall.y);
    if (pos < 0 || pos >= max_out) { out[max_out - 1] = '\0'; return; }
    for (int i = 0; i < action->removed_count && i < V30_MAX_REMOVED; ++i) {
        int n = snprintf(out + pos, max_out - pos, " %d,%d",
                         (int)action->removed_walls[i].x, (int)action->removed_walls[i].y);
        if (n < 0 || pos + n >= max_out) break;
        pos += n;
    }
}

// v30.1 searchStatePlan 内部推 1 步 (ahead.cpp solveStep L537-557 1:1 移植, 接 walls)
// 跟 v30_solve_step (L963) 区别: 接 current walls 参数 (递归中可变), 不用 p->walls
// 不破 C3-C5: v30_solve_step 仍保留 (fallback 路径用), v30_search_solve_step 是 v30.1 专属
static V30StepPlan v30_search_solve_step(
    const char walls[V30_MAX_ROWS][V30_MAX_COLS],
    const V30Problem* p,
    int delivered_mask, int box_id,
    const int* blocking_bombs, int blocking_count)
{
    V30StepPlan step;
    memset(&step, 0, sizeof(step));
    step.box = box_id;
    step.dist = -1;
    if (p == ((void*)0) || box_id < 0 || box_id >= p->box_count) return step;

    int obstacles[V30_MAX_BOXES];
    int obstacles_count = v30_obstacle_ids_for_mask(p->box_count, delivered_mask, box_id,
                                                     obstacles, V30_MAX_BOXES);

    // 1:1 ahead.cpp withDynamicObstacles L506-526: 复制 walls (current), box/bomb 当墙
    char obs_grid[V30_MAX_ROWS][V30_MAX_COLS];
    for (int r = 0; r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < V30_MAX_COLS; ++c) {
            obs_grid[r][c] = walls[r][c];
        }
    }
    for (int i = 0; i < obstacles_count; ++i) {
        int id = obstacles[i];
        int r = (int)p->boxes[id].x;
        int c = (int)p->boxes[id].y;
        if (r >= 0 && r < V30_MAX_ROWS && c >= 0 && c < V30_MAX_COLS) {
            obs_grid[r][c] = '#';
        }
    }
    for (int i = 0; i < blocking_count; ++i) {
        int id = blocking_bombs[i];
        int r = (int)p->bombs[id].x;
        int c = (int)p->bombs[id].y;
        if (r >= 0 && r < V30_MAX_ROWS && c >= 0 && c < V30_MAX_COLS) {
            obs_grid[r][c] = '#';
        }
    }

    V30Graph* v30_graph_buf = (V30Graph*)solver_malloc(sizeof(V30Graph));
    if (v30_graph_buf == ((void*)0)) return step;  // step.dist=-1 (不可达)
    V30Graph& g = *v30_graph_buf;
    memset(&g, 0, sizeof(g));
    for (int r = 0; r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < V30_MAX_COLS; ++c) {
            g.grid[r][c] = obs_grid[r][c];
        }
    }
    g.rows = V30_MAX_ROWS;
    g.cols = V30_MAX_COLS;
    v30_build_graph(&g);

    int start = g.cell_node[(int)p->boxes[box_id].x][(int)p->boxes[box_id].y];
    int target = g.cell_node[(int)p->goals[box_id].x][(int)p->goals[box_id].y];

    V30PathResult path;
    if (start >= 0 && target >= 0) {
        v30_shortest_path(&g, start, target, &path);
    }
    if (path.ok) {
        step.dist = path.dist;
        step.node_path_count = path.node_count;
        for (int i = 0; i < path.node_count && i < V30_MAX_NODES; ++i) {
            step.node_path[i] = path.nodes[i];
        }
    }
    solver_free(v30_graph_buf);
    return step;
}

// v30.1 searchStatePlan 主体 (ahead.cpp L888-985 1:1 移植, C 风格真递归)
// rejected_actions/rejected_plans 比赛不用 (mao 同学 interactive review 用), 留空
static bool v30_search_state_plan(
    const V30Problem* p,
    char walls[V30_MAX_ROWS][V30_MAX_COLS],  // current walls (递归修改, base case 时回退)
    int delivered_mask,
    int used_bomb_mask,
    V30FullPlan* current)
{
    int box_count = p->box_count;
    int full_box_mask = (1 << box_count) - 1;

    // base case: 全部箱子推到目标 (L900-910 1:1)
    if (delivered_mask == full_box_mask) {
        // v30.1: rejected_plans 不用, 跳过
        current->ok = true;
        memcpy(current->final_walls, walls, sizeof(current->final_walls));
        current->delivered_mask = delivered_mask;
        current->used_bomb_mask = used_bomb_mask;
        v30_push_steps_to_plan(current->push_steps, current->push_step_count, &current->push_plan);
        return true;
    }

    // dead_state check (L912-913 1:1)
    char key[V30_MAX_HASH_LEN];
    v30_make_state_key(walls, V30_MAX_ROWS, V30_MAX_COLS,
                       delivered_mask, used_bomb_mask, key, sizeof(key));
    if (v30_dead_contains(key)) return false;

    // 未用炸弹 (L915 1:1)
    int unused_bombs[V30_MAX_BOMBS];
    int unused_bomb_count = v30_bomb_ids_by_used_mask(p, used_bomb_mask, false,
                                                      unused_bombs, V30_MAX_BOMBS);

    // ---- 分支 1: 推箱 (L917-943 1:1) ----
    // v30-static-cand-fix (修 v30-tshell-stack-fix 引入的递归共享 bug):
    //   旧实现把候选数组声明为 `static V30StepPlan push_candidates[]` 以省栈,
    //   但本函数是真递归 —— static 数组被所有递归层共享。本层 for 循环里
    //   第 i 次调 v30_search_state_plan 递归后, 深层会用它自己的候选覆写整个
    //   static 数组; 回溯到本层继续读 push_candidates[i+1] 时拿到的已是深层
    //   残留 (推错箱 / 漏解, 只在"每步仅 1 个可推箱"的地图上碰巧不暴露)。
    //   旧注释"count 每次重置 0 残留不被访问安全"只保证了 count 正确,
    //   没保证 [i] 数据跨递归后仍有效。
    //   新实现: 本地只存 (dist, box) 排序键 (2*int*10 = 80B/层, 仍远低于
    //   full V30StepPlan 2.7K/层, 不重新引入栈压力), 循环内对选中 box 重新调
    //   v30_search_solve_step 还原完整 step —— 推箱分支内 walls/delivered_mask/
    //   unused_bombs 均不变, v30_search_solve_step 是纯函数, 结果与 gather 阶段
    //   1:1 一致。
    struct PushCand { int dist; int box; };
    PushCand push_candidates[V30_MAX_BOXES];
    int push_candidate_count = 0;
    for (int box_id = 0; box_id < box_count; ++box_id) {
        if (delivered_mask & (1 << box_id)) continue;
        V30StepPlan step = v30_search_solve_step(walls, p, delivered_mask, box_id,
                                                  unused_bombs, unused_bomb_count);
        if (step.dist != -1) {  // v30_solve_step/solveStep 用 -1 表示不可达
            push_candidates[push_candidate_count].dist = step.dist;
            push_candidates[push_candidate_count].box  = step.box;
            push_candidate_count++;
        }
    }
    // sort by (dist, box) - ahead.cpp PushCandidateCmp L868-873 1:1
    for (int i = 0; i < push_candidate_count; ++i) {
        for (int j = i + 1; j < push_candidate_count; ++j) {
            if (push_candidates[j].dist < push_candidates[i].dist ||
                (push_candidates[j].dist == push_candidates[i].dist &&
                 push_candidates[j].box < push_candidates[i].box)) {
                PushCand tmp = push_candidates[i];
                push_candidates[i] = push_candidates[j];
                push_candidates[j] = tmp;
            }
        }
    }

    for (int i = 0; i < push_candidate_count; ++i) {
        // 还原完整 step (walls / delivered_mask / unused_bombs 在本 push 分支内不变,
        // v30_search_solve_step 纯函数, 结果与上面 gather 阶段一致)。
        V30StepPlan step = v30_search_solve_step(walls, p, delivered_mask,
                                                 push_candidates[i].box,
                                                 unused_bombs, unused_bomb_count);
        if (step.dist == -1) continue;  // 防御: gather 时可达, 理论不会发生
        char action_id[64];
        v30_make_push_action_id(step.box, action_id, sizeof(action_id));
        // v30.1: rejected_actions 不用
        if (current->push_step_count >= V30_MAX_BOXES) return false;  // 溢出保护
        current->push_steps[current->push_step_count++] = step;
        char log[128];
        v30_push_action_text(&step, log, sizeof(log));
        if (current->action_log_count < V30_MAX_BOXES + V30_MAX_BOMBS) {
            strncpy(current->action_log[current->action_log_count], log,
                    sizeof(current->action_log[0]) - 1);
            current->action_log[current->action_log_count][sizeof(current->action_log[0]) - 1] = '\0';
            current->action_log_count++;
        }
        if (current->action_id_count < V30_MAX_BOXES + V30_MAX_BOMBS) {
            strncpy(current->action_ids[current->action_id_count], action_id,
                    sizeof(current->action_ids[0]) - 1);
            current->action_ids[current->action_id_count][sizeof(current->action_ids[0]) - 1] = '\0';
            current->action_id_count++;
        }
        // 推箱不改变 walls (L935 1:1)
        if (v30_search_state_plan(p, walls, delivered_mask | (1 << step.box),
                                   used_bomb_mask, current)) {
            return true;
        }
        // pop_back (L939-942 1:1)
        current->action_id_count--;
        current->action_log_count--;
        current->push_step_count--;
    }

    // ---- 分支 2: 炸墙 (L945-981 1:1) ----
    int remaining_boxes[V30_MAX_BOXES];
    int remaining_box_count = v30_remaining_box_ids(box_count, delivered_mask,
                                                      remaining_boxes, V30_MAX_BOXES);
    for (int bi = 0; bi < unused_bomb_count; ++bi) {
        int bomb_id = unused_bombs[bi];
        int other_bombs[V30_MAX_BOMBS];
        int other_bomb_count = 0;
        for (int bj = 0; bj < unused_bomb_count; ++bj) {
            if (bj != bi) other_bombs[other_bomb_count++] = unused_bombs[bj];
        }
        // 注: v30_with_dynamic_obstacles 用 p->walls (跟 ahead.cpp L949 1:1)
        //     "炸弹推墙" 验证不需要 current walls
        char movement_grid[V30_MAX_ROWS][V30_MAX_COLS];
        v30_with_dynamic_obstacles(p, remaining_boxes, remaining_box_count,
                                    other_bombs, other_bomb_count, movement_grid);
        // 注: v30_pushable_walls_for_bomb 第 1 参数 walls (传入的 current walls)
        //     跟 ahead.cpp L950 1:1
        point wall_set[V30_MAX_WALLS];
        int wall_set_count = v30_pushable_walls_for_bomb(walls, V30_MAX_ROWS, V30_MAX_COLS,
                                                          movement_grid, p->bombs[bomb_id],
                                                          wall_set, V30_MAX_WALLS);
        point walls_to_try[V30_MAX_WALLS];
        int walls_to_try_count = 0;
        for (int i = 0; i < wall_set_count && i < V30_MAX_WALLS; ++i) {
            walls_to_try[walls_to_try_count++] = wall_set[i];
        }
        // sort by (explosion area desc, position) - ahead.cpp WallToTryCmp L877-886 1:1
        for (int i = 0; i < walls_to_try_count; ++i) {
            for (int j = i + 1; j < walls_to_try_count; ++j) {
                point ar[V30_MAX_REMOVED];
                int ar_count = v30_explosion_removed_walls(walls, V30_MAX_ROWS, V30_MAX_COLS,
                                                            walls_to_try[i], ar, V30_MAX_REMOVED);
                point br[V30_MAX_REMOVED];
                int br_count = v30_explosion_removed_walls(walls, V30_MAX_ROWS, V30_MAX_COLS,
                                                            walls_to_try[j], br, V30_MAX_REMOVED);
                if (br_count > ar_count ||
                    (br_count == ar_count &&
                     (walls_to_try[j].x < walls_to_try[i].x ||
                      (walls_to_try[j].x == walls_to_try[i].x &&
                       walls_to_try[j].y < walls_to_try[i].y)))) {
                    point tmp = walls_to_try[i];
                    walls_to_try[i] = walls_to_try[j];
                    walls_to_try[j] = tmp;
                }
            }
        }

        for (int wi = 0; wi < walls_to_try_count; ++wi) {
            point wall = walls_to_try[wi];
            point removed[V30_MAX_REMOVED];
            int removed_count = v30_explosion_removed_walls(walls, V30_MAX_ROWS, V30_MAX_COLS,
                                                            wall, removed, V30_MAX_REMOVED);
            if (removed_count == 0) continue;

            V30BombAction action;
            memset(&action, 0, sizeof(action));
            action.bomb_id = bomb_id;
            action.wall = wall;
            for (int i = 0; i < removed_count && i < V30_MAX_REMOVED; ++i) {
                action.removed_walls[i] = removed[i];
            }
            action.removed_count = removed_count;

            char next_walls[V30_MAX_ROWS][V30_MAX_COLS];
            v30_apply_explosion(walls, V30_MAX_ROWS, V30_MAX_COLS, wall, next_walls);

            char action_id[64];
            v30_make_bomb_action_id(bomb_id, wall, action_id, sizeof(action_id));
            // v30.1: rejected_actions 不用
            if (current->bomb_count >= V30_MAX_BOMBS) return false;  // 溢出保护
            current->bombs[current->bomb_count++] = action;
            char log[128];
            v30_bomb_action_text(&action, p, log, sizeof(log));
            if (current->action_log_count < V30_MAX_BOXES + V30_MAX_BOMBS) {
                strncpy(current->action_log[current->action_log_count], log,
                        sizeof(current->action_log[0]) - 1);
                current->action_log[current->action_log_count][sizeof(current->action_log[0]) - 1] = '\0';
                current->action_log_count++;
            }
            if (current->action_id_count < V30_MAX_BOXES + V30_MAX_BOMBS) {
                strncpy(current->action_ids[current->action_id_count], action_id,
                        sizeof(current->action_ids[0]) - 1);
                current->action_ids[current->action_id_count][sizeof(current->action_ids[0]) - 1] = '\0';
                current->action_id_count++;
            }
            // 炸墙后递归 (L972 1:1)
            if (v30_search_state_plan(p, next_walls, delivered_mask,
                                       used_bomb_mask | (1 << bomb_id), current)) {
                return true;
            }
            // pop_back (L976-979 1:1)
            current->action_id_count--;
            current->action_log_count--;
            current->bomb_count--;
        }
    }

    // dead state insert (L983 1:1)
    v30_dead_insert(key);
    return false;
}

// v30.1 solveWithBombs (ahead.cpp L1014-1018 1:1 移植, 比赛用 const Problem& p 简单版)
// 替代 C5 退化版 (L1177 旧, 调 v30_solve_multi_box 不调 searchStatePlan)
// 流程 (跟 ahead.cpp L987-1018 一致):
//   1. 调 v30_search_state_plan (DFS 推 + 炸 + dead_states 剪枝)
//   2. 失败 fallback 调 v30_solve_multi_box (无 bomb, 推箱 bitmask DP)
V30FullPlan v30_solve_with_bombs(const V30Problem* p)
{
    V30FullPlan result;
    memset(&result, 0, sizeof(result));
    if (p == ((void*)0)) return result;

    int n = p->box_count;

    // ahead.cpp solveWithBombs(p) L1014-1018 1:1
    char start_walls[V30_MAX_ROWS][V30_MAX_COLS];
    memcpy(start_walls, p->walls, sizeof(start_walls));
    int start_used_bomb_mask = 0;
    // v30.1: rejected_actions/rejected_plans 空 set, 不参与 (比赛不用 interactive review)

    // dead_states 重置 (跨调用残留, 函数入口清)
    v30_dead_clear();

    bool found = v30_search_state_plan(p, start_walls, 0, start_used_bomb_mask, &result);
    if (!found) {
        // fallback: 走 multi_box (跟 ahead.cpp L1001 1:1)
        int unused_bombs[V30_MAX_BOMBS];
        int unused_bomb_count = v30_bomb_ids_by_used_mask(p, 0, false,
                                                          unused_bombs, V30_MAX_BOMBS);
        result.push_plan = v30_solve_multi_box(p, unused_bombs, unused_bomb_count);
        if (result.push_plan.ok) {
            result.ok = true;
            result.delivered_mask = (1 << n) - 1;
            result.used_bomb_mask = 0;
            memcpy(result.final_walls, start_walls, sizeof(result.final_walls));
            for (int i = 0; i < result.push_plan.step_count && i < V30_MAX_BOXES; ++i) {
                result.push_steps[i] = result.push_plan.steps[i];
            }
            result.push_step_count = result.push_plan.step_count;
        } else {
            // fallback 也失败, 维持 result.ok=false
            result.delivered_mask = 0;
            result.used_bomb_mask = 0;
            result.push_step_count = 0;
            result.bomb_count = 0;
        }
    }
    return result;
}

// =============================================================================
// 包装 (sdbg/接入点用)
// =============================================================================

// 入口: 接 sdbg 地图字符串 -> 内部解析 -> 跑 v30 -> 输出 plan + 调试日志
int v30_run_on_map(const char* map_text, V30FullPlan* out_plan, char log_out[V30_MAX_LOG_LEN])
{
    if (map_text == ((void*)0) || out_plan == ((void*)0)) return -1;
    if (log_out != ((void*)0)) log_out[0] = '\0';

    V30Problem p;
    int ret = v30_parse_problem(map_text, &p);
    if (ret < 0) {
        if (log_out != ((void*)0)) {
            snprintf(log_out, V30_MAX_LOG_LEN, "[V30] parse_problem failed: %d\n", ret);
        }
        return ret;
    }

    if (log_out != ((void*)0)) {
        snprintf(log_out, V30_MAX_LOG_LEN,
                 "[V30] parsed: rows=%d boxes=%d bombs=%d\n",
                 V30_MAX_ROWS, p.box_count, p.bomb_count);
    }

    *out_plan = v30_solve_with_bombs(&p);
    return 0;
}

// dump V30Graph 到 log_out (sdbg_graph 调试用)
int v30_dump_graph(const V30Graph* g, char log_out[V30_MAX_LOG_LEN])
{
    if (g == ((void*)0)) return -1;
    if (log_out == ((void*)0)) return -2;

    int pos = 0;
    pos += snprintf(log_out + pos, V30_MAX_LOG_LEN - pos,
                    "[V30 Graph] rows=%d cols=%d nodes=%d\n",
                    g->rows, g->cols, g->node_count);
    for (int i = 0; i < g->node_count && pos < V30_MAX_LOG_LEN - 100; ++i) {
        const V30Node* n = &g->nodes[i];
        pos += snprintf(log_out + pos, V30_MAX_LOG_LEN - pos,
                        "  node[%d] type=%d cells=%d out=%d in=%d\n",
                        n->id, n->type, n->cell_count, n->out_count, n->in_count);
    }
    return pos;
}

// dump V30BombTable 到 log_out (sdbg_bomtable 调试用)
int v30_dump_bomb_table(const V30BombTable* table, char log_out[V30_MAX_LOG_LEN])
{
    if (table == ((void*)0)) return -1;
    if (log_out == ((void*)0)) return -2;

    int pos = 0;
    pos += snprintf(log_out + pos, V30_MAX_LOG_LEN - pos,
                    "[V30 BombTable] wall_count=%d\n", table->wall_count);
    for (int i = 0; i < table->wall_count && pos < V30_MAX_LOG_LEN - 100; ++i) {
        const V30BombDelta* d = &table->deltas[i];
        pos += snprintf(log_out + pos, V30_MAX_LOG_LEN - pos,
                        "  wall[%d]=(%d,%d) removed=%d affected=%d new_nodes=%d new_edges=%d\n",
                        i, (int)d->wall.x, (int)d->wall.y,
                        d->removed_count, d->affected_count,
                        d->new_node_count, d->new_edge_count);
    }
    return pos;
}

#endif /* V30_ENABLED */
