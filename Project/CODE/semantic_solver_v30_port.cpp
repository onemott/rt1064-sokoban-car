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
    V30Graph g;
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
    if (start < 0) return 0;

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
    V30Graph base_g;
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
        if (base_path.ok) return best;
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
            V30Graph after_g;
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

    V30Graph g;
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

#define V30_MAX_DEAD_STATES     1024
#define V30_MAX_STACK_DEPTH      64
#define V30_MAX_HASH_LEN         1024

// 完整 searchStatePlan 需要的辅助结构 - 当前 C5 不用, #if 0 包住避免 unused warning
// v30.1 跟进时把 #if 0 改 #if 1 即可启用
#if 0
// 状态键 (dead_states 去重用)
typedef struct {
    int delivered_mask;
    int used_bomb_mask;
    char walls[V30_MAX_ROWS][V30_MAX_COLS];
    bool used;
} V30StateKey;

// DFS 帧 (显式栈)
typedef struct {
    int delivered_mask;
    int used_bomb_mask;
    char walls[V30_MAX_ROWS][V30_MAX_COLS];
    int push_cursor;
    int bomb_cursor;
    V30BombAction bomb_action;
    bool bomb_in_progress;
} V30SearchFrame;

// 内部 helper: encode walls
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
#endif /* unused 完整版辅助, v30.1 启用 */

// v30_solve_with_bombs: 当前 C5 退化版, 调 v30_solve_multi_box
// 完整 searchStatePlan (dead_states 剪枝 + 显式栈) 留 v30.1 跟进
V30FullPlan v30_solve_with_bombs(const V30Problem* p)
{
    V30FullPlan result;
    memset(&result, 0, sizeof(result));
    if (p == ((void*)0)) return result;

    int n = p->box_count;
    int bomb_n = p->bomb_count;

    // 当前: 不用炸弹 (all blocking = 0), 走 multi_box 找最简推箱顺序
    int blocking_bombs_arr[V30_MAX_BOMBS];
    int blocking_count = 0;
    // 简化: 不用任何 bomb -> all bombs 是 "blocking"? 错.
    // ahead.cpp solveWithBombs(p) L1014: start_used_bomb_mask=0 -> 所有 bomb 未用 -> 没 blocking
    (void)bomb_n;
    V30MultiPlan plan = v30_solve_multi_box(p, blocking_bombs_arr, blocking_count);

    result.ok = plan.ok;
    result.delivered_mask = plan.ok ? ((1 << n) - 1) : 0;
    result.used_bomb_mask = 0;
    for (int r = 0; r < V30_MAX_ROWS; ++r) {
        for (int c = 0; c < V30_MAX_COLS; ++c) {
            result.final_walls[r][c] = p->walls[r][c];
        }
    }
    for (int i = 0; i < plan.step_count && i < V30_MAX_BOXES; ++i) {
        result.push_steps[i] = plan.steps[i];
    }
    result.push_step_count = plan.step_count;
    result.push_plan = plan;
    result.bomb_count = 0;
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
