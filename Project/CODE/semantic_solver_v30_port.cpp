// =============================================================================
// semantic_solver_v30_port.cpp - C2/8 基础函数
// =============================================================================
// 移植自 mao 同学 route_plan_solver_ahead.cpp:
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

#endif /* V30_ENABLED */
