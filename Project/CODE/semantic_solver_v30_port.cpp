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
static point v30_make_point(int r, int c)
{
    point p;
    p.x = (int8_t)r;
    p.y = (int8_t)c;
    p.local = 0;
    p.use = false;
    return p;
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

#endif /* V30_ENABLED */
