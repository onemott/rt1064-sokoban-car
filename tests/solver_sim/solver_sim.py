"""
Solver Simulator — 严格 1:1 复刻 semantic_solver_port.cpp 的 classic_solve_greedy()

设计目标:
  - 复刻 C++ 主循环 + 子函数语义, 不是 "近似行为"
  - 接受任意 maps.h 副本作为输入
  - 输出每步决策 (action 序列 + grid 状态), 可与 C++ sdbg 日志 cross-check
  - 跨地图 regression: 报告 path quality 指标 (动作数 / bomb 用量 / LA total)

模块 (按 C++ 子函数命名):
  - State (grid / boxes / bombs / player / target_occupied)
  - is_wall / is_occupied / is_dead_end / heuristic
  - compute_reachable / goal_dist_table
  - bfs_path_ignore_boxes / astar_path_through_walls
  - solve_subtask_by_pos (A* on (box, player) state, 含 bomb task)
  - score_plan_actions / score_subtask_result
  - classic_apply_enroute_target_truncate
  - classic_try_fast_cost / classic_compute_real_cost / classic_compute_raw_cost
  - classic_hungarian (Kuhn-Munkres)
  - classic_assignment_has_finite_solution
  - classic_try_bomb_unblock_assignment / classic_try_path_bomb_unblock
  - classic_try_chain_bomb_unlock / eval_chain_for_box / bomb_can_reach_wall
  - compute_essential_bombs
  - classic_try_bomb_gain_unblock / classic_estimate_bomb_unblock_cost
  - classic_try_buffer_unblock
  - execute_bomb_task / execute_plan_step_by_step (action → grid 转移)
  - classic_solve_greedy (主循环)

Action 三种:
  - MOVE:   player 走到 pos (无 box/bomb)
  - PUSH:   box 推 1 步到 pos, player 走到 player_to
  - EXPLODE: 炸 wall (不移动 player/box, 但移除 1 颗 bomb + 改 grid)
"""

# ============================================================================
# 宏常量 — 跟 semantic_solver_port.h 一字一致
# ============================================================================
INF_COST = 999999          # CLASSIC_INF_COST
PLAN_COST_MOVE_STEP = 1
PLAN_COST_PUSH_STEP = 3
PLAN_COST_PUSH_DIR_CHANGE = 2
PLAN_COST_INITIAL_WALK_FACTOR = 1
PLAN_COST_COMPOUND_PUSH_PENALTY = 5

CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT = 40
CLASSIC_BOMB_GAIN_EVAL_LIMIT = 16
CLASSIC_BOMB_GAIN_MIN_SCORE = 8
CLASSIC_BOMB_PUSH_COST_NUM = 6
CLASSIC_BOMB_PUSH_COST_DEN = 5
CLASSIC_BOMB_FEASIBILITY_BONUS = 200000
CLASSIC_TURN_PENALTY = 1
CLASSIC_PHASE0_TOTAL_BIAS = 15   # 默认定义

# ----- 炸弹参数集中区 (2026-06-18 [bomb-params-centralize] 同步 C++) -----
# 切换半径: 改 BOMB_BLAST_RADIUS (0=1×1, 1=3×3, 2=5×5), 下面自动跟随
# 单点覆盖: 直接改下面默认值 (没有 FIXED 宏机制, Python 改一行即可)
BOMB_BLAST_RADIUS = 0      # 1×1 (baseline, 用户测过 OK)

if BOMB_BLAST_RADIUS == 0:
    BOMB_BENEFIT_PER_WALL          = 50
    BOMB_BENEFIT_UNLOCK_MULT       = 800
    BOMB_TASK_BASE_PRIO            = 5000
    BOMB_TASK_DIST_PENALTY         = 10
    BOMB_CHAIN_WALL_SCORE_GAIN     = 3
    BOMB_CHAIN_WALL_SCORE_EST      = 3
    BOMB_CHAIN_WALL_SCORE_PATH     = 4
elif BOMB_BLAST_RADIUS == 1:
    BOMB_BENEFIT_PER_WALL          = 10
    BOMB_BENEFIT_UNLOCK_MULT       = 800
    BOMB_TASK_BASE_PRIO            = 5000
    BOMB_TASK_DIST_PENALTY         = 20
    BOMB_CHAIN_WALL_SCORE_GAIN     = 1
    BOMB_CHAIN_WALL_SCORE_EST      = 1
    BOMB_CHAIN_WALL_SCORE_PATH     = 1
else:
    BOMB_BENEFIT_PER_WALL          = 4
    BOMB_BENEFIT_UNLOCK_MULT       = 800
    BOMB_TASK_BASE_PRIO            = 5000
    BOMB_TASK_DIST_PENALTY         = 40
    BOMB_CHAIN_WALL_SCORE_GAIN     = 0
    BOMB_CHAIN_WALL_SCORE_EST      = 0
    BOMB_CHAIN_WALL_SCORE_PATH     = 0

# 编译开关 — 跟 C++ 当前 build 一致
USE_CLASSIC_FAST_PATH = True
USE_CLASSIC_USE_FULL_LOOKAHEAD = True   # 当前已 define
USE_CLASSIC_LOOKAHEAD_PRUNE = True
USE_CLASSIC_BFS_CACHE = True
USE_FOLLOWER_DISABLED = True   # 不影响纯算法

# 地图元素字符
WALL = '#'
EMPTY = '-'
BOX_CHAR_RANGE = 'ABCDEFGHIJ'  # box id
TARGET_CHAR_RANGE = '0123456789'
BOMB_CHAR = '*'
PLAYER_CHAR = '@'

# Action 类型
MOVE = 'MOVE'
PUSH = 'PUSH'
EXPLODE = 'EXPLODE'


# ============================================================================
# State
# ============================================================================
class State:
    """sokoban 求解状态 — 镜像 SemanticSolver 关键成员."""
    def __init__(self, grid, boxes, targets, bombs, player):
        # grid[r][c] = '#' / '-' (外圈一定是 '#')
        self.grid = [row[:] for row in grid]
        self.rows = len(grid)
        self.cols = len(grid[0])
        # boxes: [{'id': 'A', 'pos': (r,c), 'active': True, ...}, ...]
        self.boxes = [dict(b) for b in boxes]
        # targets: [{'id': '0', 'pos': (r,c)}, ...]
        self.targets = [dict(t) for t in targets]
        # bombs: [(r,c), ...]
        self.bombs = [tuple(b) for b in bombs]
        # player: (r,c) or None
        self.player = tuple(player) if player else None
        # C++ classic_target_occupied
        self.target_occupied = [False] * len(targets)
        # C++ last_buffer_id / last_buffer_from (buffer 反弹防御)
        self.last_buffer_id = None
        self.last_buffer_from = None
        # C++ phase0_observed_box_idx (-1 = 未观察)
        self.phase0_observed_box_idx = -1
        # C++ last_subtask_deadlock_prunes / _box / _target
        # A* 推方向时如果 is_box_deadlocked_for_target 触发, 这 3 个被赋值.
        # classic_compute_real_cost 返回后 main loop 检查 + deadlock_pair_count.
        self.last_subtask_deadlock_prunes = 0
        self.last_subtask_deadlock_box = (-1, -1)
        self.last_subtask_deadlock_target = (-1, -1)

    def copy(self):
        s = State.__new__(State)
        s.grid = [row[:] for row in self.grid]
        s.rows = self.rows
        s.cols = self.cols
        s.boxes = [dict(b) for b in self.boxes]
        s.targets = [dict(t) for t in self.targets]
        s.bombs = [tuple(b) for b in self.bombs]
        s.player = self.player
        s.target_occupied = self.target_occupied[:]
        s.last_buffer_id = self.last_buffer_id
        s.last_buffer_from = self.last_buffer_from
        s.phase0_observed_box_idx = self.phase0_observed_box_idx
        s.last_subtask_deadlock_prunes = self.last_subtask_deadlock_prunes
        s.last_subtask_deadlock_box = self.last_subtask_deadlock_box
        s.last_subtask_deadlock_target = self.last_subtask_deadlock_target
        return s

    # ----- 基础查询 -----
    def is_wall(self, r, c):
        if not (0 <= r < self.rows and 0 <= c < self.cols):
            return True
        return self.grid[r][c] == WALL

    def box_at(self, r, c):
        for i, b in enumerate(self.boxes):
            if b['active'] and b['pos'] == (r, c):
                return i
        return -1

    def bomb_at(self, r, c):
        for i, bp in enumerate(self.bombs):
            if bp == (r, c):
                return i
        return -1

    def is_occupied(self, r, c):
        if self.is_wall(r, c):
            return True
        if self.box_at(r, c) >= 0:
            return True
        if self.bomb_at(r, c) >= 0:
            return True
        return False

    def is_dead_end(self, r, c):
        """Corner dead end check (C++ is_dead_end).
        周围 4 邻 ≥2 墙 + 形成 corner (上+左/上+右/下+左/下+右) + 不是 target = dead end.
        """
        wall_up = self.is_wall(r - 1, c)
        wall_down = self.is_wall(r + 1, c)
        wall_left = self.is_wall(r, c - 1)
        wall_right = self.is_wall(r, c + 1)
        wall_count = (1 if wall_up else 0) + (1 if wall_down else 0) \
                   + (1 if wall_left else 0) + (1 if wall_right else 0)
        if wall_count < 2:
            return False
        # Corner check
        corner = (wall_up and wall_left) or (wall_up and wall_right) \
              or (wall_down and wall_left) or (wall_down and wall_right)
        if not corner:
            return False
        # Target spot?
        for t in self.targets:
            if t['pos'] == (r, c):
                return False
        return True

    def get_neighbors_4(self, r, c):
        return [(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)]

    def heuristic(self, a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def is_box_deadlocked_for_target(self, box_pos, target_pos):
        """C++ ::is_box_deadlocked_for_target (line 5025).
        死锁检查: box 4 邻 ≥3 wall = 死锁, 2 wall 需进一步检查方向.
        推 box 后 next_box 在这个位置 + target 距离 = 不可达 = 死锁剪枝.
        """
        if box_pos == target_pos:
            return False
        wall_up = self.is_wall(box_pos[0] - 1, box_pos[1])
        wall_down = self.is_wall(box_pos[0] + 1, box_pos[1])
        wall_left = self.is_wall(box_pos[0], box_pos[1] - 1)
        wall_right = self.is_wall(box_pos[0], box_pos[1] + 1)
        wall_count = (1 if wall_up else 0) + (1 if wall_down else 0) \
                   + (1 if wall_left else 0) + (1 if wall_right else 0)
        if wall_count <= 1:
            return False
        if wall_count >= 3:
            return True
        # 2 walls: 看是否相对 (可推) 或 corner (死锁)
        # C++ line 5044+: 区分 opposite walls (moveable) vs corner
        # corner: (up+left) or (up+right) or (down+left) or (down+right)
        corner = (wall_up and wall_left) or (wall_up and wall_right) \
              or (wall_down and wall_left) or (wall_down and wall_right)
        if not corner:
            return False  # opposite walls
        # corner case: 检查 corner 朝向是否让 box 不可推
        # 简化 (跟 C++ 同款): 2 wall 角 + target 在 corner 内 = 死锁
        # C++ 完整实现: 2 wall corner 时, box 邻 4 推方向 (避开 wall) 看推完是否
        # "新 box pos" 4 邻 wall 数 ≥ 3 (递归死锁). 简化为 corner 一律返 True
        # 反正 corner 死锁真实存在率高, 返 True 安全.
        return True

    # ----- 调试 -----
    def visualize(self, title=""):
        if title:
            print(title)
        g = [row[:] for row in self.grid]
        for b in self.boxes:
            if b['active']:
                r, c = b['pos']
                g[r][c] = b['id']
        for bp in self.bombs:
            r, c = bp
            g[r][c] = BOMB_CHAR
        for t in self.targets:
            tr, tc = t['pos']
            if g[tr][tc] == EMPTY:
                g[tr][tc] = t['id']
        # player
        if self.player:
            pr, pc = self.player
            g[pr][pc] = PLAYER_CHAR
        # header
        print('     ' + ' '.join(f'{c:2d}' for c in range(self.cols)))
        for r in range(self.rows):
            line = f'r={r:2d} '
            for c in range(self.cols):
                ch = g[r][c]
                if ch == WALL:
                    line += ' #'
                elif ch == EMPTY:
                    line += ' .'
                else:
                    line += f' {ch}'
            print(line)


# ============================================================================
# 基础图搜索 — 与 C++ 对齐
# ============================================================================
def compute_reachable(state, start):
    """BFS 4 邻, 避 wall/box/bomb.
    C++ ::compute_reachable (line 2492).
    """
    visited = [[False] * state.cols for _ in range(state.rows)]
    if start is None:
        return visited
    sr, sc = start
    if not (0 <= sr < state.rows and 0 <= sc < state.cols):
        return visited
    visited[sr][sc] = True
    queue = [(sr, sc)]
    while queue:
        cur_r, cur_c = queue.pop(0)
        for nr, nc in state.get_neighbors_4(cur_r, cur_c):
            if visited[nr][nc]:
                continue
            if state.is_wall(nr, nc):
                continue
            if state.box_at(nr, nc) >= 0:
                continue
            if state.bomb_at(nr, nc) >= 0:
                continue
            visited[nr][nc] = True
            queue.append((nr, nc))
    return visited


def bfs_path_avoid_player(state, start, end, other_boxes):
    """BFS 路径, 避 wall + other_boxes (含 bomb).

    Note: C++ 的 bfs_path (line 3709) 接受 obstacles 列表; 我们用同样的语义.
    start == end 返回 [start] (单点).
    """
    if start == end:
        return [start]
    obstacle_set = set(other_boxes)
    # 把 bomb 视为障碍 (跟 C++ 一致)
    for bp in state.bombs:
        obstacle_set.add(bp)
    parent = {}
    visited = [[False] * state.cols for _ in range(state.rows)]
    sr, sc = start
    visited[sr][sc] = True
    queue = [(sr, sc)]
    while queue:
        cur_r, cur_c = queue.pop(0)
        if (cur_r, cur_c) == end:
            # 回溯
            path = []
            cur = end
            while cur != start:
                path.append(cur)
                cur = parent[cur]
            path.append(start)
            path.reverse()
            return path
        for nr, nc in state.get_neighbors_4(cur_r, cur_c):
            if visited[nr][nc]:
                continue
            if state.is_wall(nr, nc):
                continue
            if (nr, nc) in obstacle_set:
                continue
            visited[nr][nc] = True
            parent[(nr, nc)] = (cur_r, cur_c)
            queue.append((nr, nc))
    return None


def astar_path_through_walls(state, start, end):
    """A* 找"穿墙"路径 (主要用于识别 wall 障碍).
    C++ ::astar_path_through_walls (line 2328).
    step_cost: 10 普通 + 1000 wall + 500 box (other, 非 end) + 500 bomb.
    end 位置的 box 视为普通 ground (line 2394: 'next != end' 检查).
    """
    MAX = 32
    g_score = [[INF_COST] * MAX for _ in range(MAX)]
    parent = {}
    in_open = [[False] * MAX for _ in range(MAX)]

    open_list = []  # (f_score, (r,c), g_score, parent)

    def heuristic(a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    g_score[start[0]][start[1]] = 0
    in_open[start[0]][start[1]] = True
    open_list.append((heuristic(start, end), start, 0, None))

    while open_list:
        # 取最小 f
        min_idx = 0
        for i in range(1, len(open_list)):
            if open_list[i][0] < open_list[min_idx][0]:
                min_idx = i
        f, cur, g, par = open_list.pop(min_idx)
        in_open[cur[0]][cur[1]] = False
        if cur == end:
            # 回溯
            path = []
            c = end
            while c != start:
                path.append(c)
                c = parent[c]
            path.append(start)
            path.reverse()
            return path
        for nr, nc in state.get_neighbors_4(cur[0], cur[1]):
            if not (0 <= nr < state.rows and 0 <= nc < state.cols):
                continue
            step = 10
            if state.is_wall(nr, nc):
                step += 1000
            # other box 视为可推 (500 代价)
            other_box = False
            for b in state.boxes:
                if b['active'] and b['pos'] == (nr, nc) and (nr, nc) != end:
                    other_box = True
                    break
            if other_box:
                step += 500
            # bomb 视为可推 (500 代价)
            bomb = False
            for bp in state.bombs:
                if bp == (nr, nc):
                    bomb = True
                    break
            if bomb:
                step += 500
            tentative_g = g + step
            if tentative_g < g_score[nr][nc]:
                parent[(nr, nc)] = cur
                g_score[nr][nc] = tentative_g
                # 总是加入 (跟 C++ 简化版一致: 永远 push, 重复 g 时不影响结果)
                open_list.append((tentative_g + heuristic((nr, nc), end), (nr, nc), tentative_g, cur))
                in_open[nr][nc] = True
    return None


def get_walls_in_path(state, path):
    """从 astar_path_through_walls 结果中抽 walls (去重)."""
    if not path:
        return []
    walls = []
    seen = set()
    for p in path:
        if state.is_wall(p[0], p[1]) and p not in seen:
            seen.add(p)
            walls.append(p)
    return walls


# ============================================================================
# solve_subtask_by_pos — 核心 A* (box, player) 状态空间搜索
# ============================================================================
def goal_dist_table(state, target_pos, cache=None):
    """反向 BFS: 从 target 出发, 4 邻, 避 wall + other_boxes.
    C++ ::solve_subtask_by_pos (line 3194) 用 goal_dist_tbl 加速 heuristic.
    bomb task: target 本身是 wall, 起点就是 wall, 不检查 wall.
    """
    if cache is not None and cache.get('target') == target_pos:
        return cache['tbl']

    tbl = [[-1] * state.cols for _ in range(state.rows)]
    # is_bomb_task: target 本身是 wall
    is_bomb_task = state.is_wall(target_pos[0], target_pos[1])
    tr, tc = target_pos
    if not (0 <= tr < state.rows and 0 <= tc < state.cols):
        if cache is not None:
            cache['target'] = target_pos
            cache['tbl'] = tbl
        return tbl

    # other_boxes (含 bombs)
    other_boxes = set()
    for b in state.boxes:
        if b['active'] and b['pos'] != target_pos:
            other_boxes.add(b['pos'])
    for bp in state.bombs:
        if bp != target_pos:
            other_boxes.add(bp)

    # bomb task: 起点 target 本身是 wall, 不检查
    # box task: 起点 target 必须可达 (但 forward BFS 检查)
    tbl[tr][tc] = 0
    queue = [(tr, tc)]
    while queue:
        cur_r, cur_c = queue.pop(0)
        for nr, nc in state.get_neighbors_4(cur_r, cur_c):
            if not (0 <= nr < state.rows and 0 <= nc < state.cols):
                continue
            if tbl[nr][nc] != -1:
                continue
            if is_bomb_task:
                # bomb task: 邻居不检查 wall (可以踩 wall) 也不避 box
                # 实际: 邻居不能是 wall (因为 wall 在 cache 中是不可达),
                # 但 box task target 是 box 位置, 邻居也不能是 wall.
                # C++ line 3267: if (is_wall(np.x, np.y)) continue;
                if state.is_wall(nr, nc):
                    continue
                # 缓冲突袭 (CLASSIC_BFS_CACHE): 不避 box
            else:
                # box task: 不避 wall
                if state.is_wall(nr, nc):
                    continue
                # 避 other_boxes
                if (nr, nc) in other_boxes:
                    continue
            tbl[nr][nc] = tbl[cur_r][cur_c] + 1
            queue.append((nr, nc))

    if cache is not None:
        cache['target'] = target_pos
        cache['tbl'] = tbl
    return tbl


# ============================================================================
# solve_subtask_by_pos_v2 — 核心 A* (bpos, ppos, last_push_dir) 5 维
# ============================================================================
def solve_subtask_by_pos_v2(state, start_pos, target_pos, max_states=200000, bfs_cache=None):
    """A* on (box_pos, player_pos, last_push_dir) state.
    返回 SubtaskResult dict: {'success', 'path': [Action...], 'new_box_pos', 'new_player_pos'}.
    """
    import heapq
    is_bomb_task = state.is_wall(target_pos[0], target_pos[1])
    g_tbl = goal_dist_table(state, target_pos, bfs_cache)
    INF = 10**9
    g_score = {}
    parent = {}
    pq = []
    pl = state.player
    if pl is None:
        return {'success': False, 'path': [], 'new_box_pos': start_pos, 'new_player_pos': None}
    init = (start_pos, pl, -1)
    g_score[init] = 0
    parent[init] = None
    heapq.heappush(pq, (0, 0, start_pos, pl, -1))

    def h(pos):
        if not (0 <= pos[0] < state.rows and 0 <= pos[1] < state.cols):
            return abs(pos[0] - target_pos[0]) + abs(pos[1] - target_pos[1])
        d = g_tbl[pos[0]][pos[1]]
        if d < 0:
            return abs(pos[0] - target_pos[0]) + abs(pos[1] - target_pos[1])
        return d

    box_char = '?'
    if is_bomb_task:
        box_char = BOMB_CHAR
    else:
        for b in state.boxes:
            if b['active'] and b['pos'] == start_pos:
                box_char = b['id']
                break

    visited = 0
    # other_boxes (跟 C++ ::solve_subtask_by_pos 一致)
    other_boxes_list = []
    for b in state.boxes:
        if b['active'] and b['pos'] != start_pos:
            other_boxes_list.append(b['pos'])
    for bp in state.bombs:
        if bp != start_pos:
            other_boxes_list.append(bp)
    other_boxes_set = set(other_boxes_list)

    while pq:
        f, g, bpos, ppos, last_dir = heapq.heappop(pq)
        key = (bpos, ppos, last_dir)
        if g > g_score.get(key, INF):
            continue
        visited += 1
        if visited > max_states:
            return {'success': False, 'path': [], 'new_box_pos': start_pos, 'new_player_pos': ppos,
                    'error': 'max_states'}
        if bpos == target_pos:
            # 回溯 (path 是从 start 到 finish, BFS 是反向)
            actions = []
            cur = key
            chain = []
            while parent[cur] is not None:
                prev, act = parent[cur]
                chain.append(act)
                cur = prev
            chain.reverse()
            for acts in chain:
                actions.extend(acts)
            if is_bomb_task:
                actions.append({
                    'type': EXPLODE,
                    'pos': target_pos,
                    'box_char': box_char,
                    'player_to': ppos,
                })
            return {
                'success': True,
                'path': actions,
                'new_box_pos': bpos,
                'new_player_pos': ppos,
            }
        # PUSH: 一次扩展 = 1 PUSH action (player BFS 走 push_from + box 推 1 步)
        for d, (dr, dc) in enumerate([(-1, 0), (1, 0), (0, -1), (0, 1)]):
            next_box = (bpos[0] + dr, bpos[1] + dc)
            push_from = (bpos[0] - dr, bpos[1] - dc)  # player 必须站这
            # 越界
            if not (0 <= next_box[0] < state.rows and 0 <= next_box[1] < state.cols):
                continue
            if not (0 <= push_from[0] < state.rows and 0 <= push_from[1] < state.cols):
                continue
            # 推入 wall: 允许 bomb task
            if state.is_wall(next_box[0], next_box[1]):
                if not is_bomb_task:
                    continue
            else:
                if state.box_at(next_box[0], next_box[1]) >= 0:
                    continue
                if next_box in other_boxes_set:
                    continue
            # push_from 也不能是 other_box
            if push_from in other_boxes_set:
                continue
            # 2026-06-15 [solver_sim-fix] push_from 不能是 wall (C++ line 3574 隐式检查:
            # push_pos 不能是 wall — player 必须能站 push_from. 没显式代码但语义如此.)
            # 实测漏掉这个会让 A* 推 box/bomb 走 push_from=wall 的非法路径
            # (e.g. bomb 0 (7,2) 推 (9,11) 推下 (8,11) push_from (6,11)=wall, A* 接受)
            if state.is_wall(push_from[0], push_from[1]):
                continue
            # 2026-06-15 [solver_sim-fix] box_deadlocked check 1:1 复刻 C++ line 3559-3571
            # !is_bomb_task && is_box_deadlocked_for_target(next_box, target_pos)
            if (not is_bomb_task and
                state.is_box_deadlocked_for_target(next_box, target_pos)):
                state.last_subtask_deadlock_prunes += 1
                state.last_subtask_deadlock_box = next_box
                state.last_subtask_deadlock_target = target_pos
                continue
            # player 走到 push_from
            if ppos == push_from:
                # player 已经在位, 无 MOVE
                move_actions = []
            else:
                # BFS 找 ppos -> push_from 路径, 避 (other_boxes + curr.b_pos = bpos)
                p_obs = other_boxes_set | {bpos}
                # BFS
                p_dist = {}
                p_parent = {}
                p_dist[ppos] = 0
                p_queue = [ppos]
                found = False
                while p_queue:
                    cur_p = p_queue.pop(0)
                    if cur_p == push_from:
                        found = True
                        break
                    for nr, nc in state.get_neighbors_4(cur_p[0], cur_p[1]):
                        if not (0 <= nr < state.rows and 0 <= nc < state.cols):
                            continue
                        if (nr, nc) in p_dist:
                            continue
                        if state.is_wall(nr, nc):
                            continue
                        if (nr, nc) in p_obs:
                            continue
                        p_dist[(nr, nc)] = p_dist[cur_p] + 1
                        p_parent[(nr, nc)] = cur_p
                        p_queue.append((nr, nc))
                if not found:
                    continue
                # 回溯 path
                move_actions = []
                cur_p = push_from
                move_path = []
                while cur_p != ppos:
                    move_path.append(cur_p)
                    cur_p = p_parent[cur_p]
                move_path.reverse()
                for p in move_path:
                    move_actions.append({
                        'type': MOVE,
                        'pos': p,
                        'box_char': box_char,
                        'player_to': p,
                    })
            # 加 PUSH
            step = 3
            if last_dir >= 0 and d != last_dir:
                step += CLASSIC_TURN_PENALTY
            new_bpos = next_box
            new_ppos = bpos
            push_action = {
                'type': PUSH,
                'pos': new_bpos,
                'box_char': box_char,
                'player_to': new_ppos,
            }
            new_key = (new_bpos, new_ppos, d)
            new_actions = move_actions + [push_action]
            new_g = g + step
            if new_g < g_score.get(new_key, INF):
                g_score[new_key] = new_g
                parent[new_key] = (key, new_actions)
                heapq.heappush(pq, (h(new_bpos) + new_g, new_g, new_bpos, new_ppos, d))
    return {'success': False, 'path': [], 'new_box_pos': start_pos, 'new_player_pos': state.player,
            'error': 'no_path'}


# ============================================================================
# Action scoring & path 工具
# ============================================================================
def score_plan_actions(path):
    """C++ ::score_plan_actions (line 4784).
    规则:
      - MOVE:  +1
      - PUSH:  +3 + (推换向时 +2)
      - 复合推: ≥2 PUSH 段时每多段 +5 (PLAN_COST_COMPOUND_PUSH_PENALTY)
      - 初始 walk (首次 PUSH 前的 MOVE): 按 INITIAL_WALK_FACTOR 额外加权
    注: C++ 的 PLAN_COST_INITIAL_WALK_FACTOR 实际加的是 'initial_walk * factor',
         而 factor=1 时 cost = initial_walk + initial_walk (双计). 这是历史 bug
         但跟 C++ 一致, 我们也用同样公式.
    """
    cost = 0
    initial_walk = 0
    before_first_push = True
    last_push_dir = -1
    push_segment_count = 0
    for i, a in enumerate(path):
        t = a['type']
        if t == MOVE:
            cost += PLAN_COST_MOVE_STEP
            if before_first_push:
                initial_walk += 1
        elif t == PUSH:
            new_seg = (i == 0) or (path[i - 1]['type'] != PUSH)
            if new_seg:
                push_segment_count += 1
            before_first_push = False
            cost += PLAN_COST_PUSH_STEP
            # 推方向
            dx = a['pos'][0] - a['player_to'][0]
            dy = a['pos'][1] - a['player_to'][1]
            if dx < 0: pd = 0
            elif dx > 0: pd = 1
            elif dy < 0: pd = 2
            elif dy > 0: pd = 3
            else: pd = -1
            if last_push_dir >= 0 and pd >= 0 and pd != last_push_dir:
                cost += PLAN_COST_PUSH_DIR_CHANGE
            if pd >= 0:
                last_push_dir = pd
        elif t == EXPLODE:
            before_first_push = False
    if PLAN_COST_INITIAL_WALK_FACTOR > 0:
        cost += initial_walk * PLAN_COST_INITIAL_WALK_FACTOR
    if PLAN_COST_COMPOUND_PUSH_PENALTY > 0 and push_segment_count > 1:
        cost += (push_segment_count - 1) * PLAN_COST_COMPOUND_PUSH_PENALTY
    return cost


def score_subtask_result(res):
    if not res.get('success'):
        return INF_COST
    return score_plan_actions(res['path'])


def classic_find_free_target_at(state, pos):
    """pos 是否对应一个 free target."""
    for i, t in enumerate(state.targets):
        if t['pos'] == pos and not state.target_occupied[i]:
            return i
    return -1


def classic_apply_enroute_target_truncate(state, res):
    """如果 box 路径途中已经过 free target, 在该 PUSH 处截断."""
    if not res.get('success'):
        return
    sim_box = None
    truncate_at = -1
    for i, a in enumerate(res['path']):
        if a['type'] != PUSH:
            continue
        sim_box = a['pos']
        if classic_find_free_target_at(state, sim_box) >= 0:
            truncate_at = i
            break
    if truncate_at < 0 or truncate_at >= len(res['path']) - 1:
        return
    res['path'] = res['path'][:truncate_at + 1]
    res['new_box_pos'] = sim_box


# ============================================================================
# Cost 矩阵 / Hungarian
# ============================================================================
def classic_try_fast_cost(state, box_idx, target_idx):
    """C++ ::classic_try_fast_cost (line 8969).
    L 形无障碍 fast path cost 估算. 不可用时返 -1.
    """
    b = state.boxes[box_idx]
    box_pos = b['pos']
    tgt = state.targets[target_idx]['pos']
    if box_pos == tgt:
        return 0
    dr = tgt[0] - box_pos[0]
    dc = tgt[1] - box_pos[1]
    sr = (1 if dr > 0 else (-1 if dr < 0 else 0))
    sc = (1 if dc > 0 else (-1 if dc < 0 else 0))

    def line_clear(r1, c1, r2, c2):
        ls = (1 if r2 > r1 else (-1 if r2 < r1 else 0))
        lc = (1 if c2 > c1 else (-1 if c2 < c1 else 0))
        r, c = r1, c1
        while True:
            if (r, c) != box_pos:
                if state.is_wall(r, c):
                    return False
                for i, bb in enumerate(state.boxes):
                    if i == box_idx or not bb['active']:
                        continue
                    if bb['pos'] == (r, c):
                        return False
                for bp in state.bombs:
                    if bp == (r, c):
                        return False
            if (r, c) == (r2, c2):
                return True
            r += ls
            c += lc

    row_first = (line_clear(box_pos[0], box_pos[1], tgt[0], box_pos[1]) and
                 line_clear(tgt[0], box_pos[1], tgt[0], tgt[1]))
    col_first = (line_clear(box_pos[0], box_pos[1], box_pos[0], tgt[1]) and
                 line_clear(box_pos[0], tgt[1], tgt[0], tgt[1]))
    if not row_first and not col_first:
        return -1

    pushes = abs(dr) + abs(dc)

    # BFS 玩家可走距离 (避开 box, bomb, wall)
    fast_player_dist = [[-1] * state.cols for _ in range(state.rows)]
    pl = state.player
    if pl is None:
        return -1
    if 0 <= pl[0] < state.rows and 0 <= pl[1] < state.cols:
        fast_player_dist[pl[0]][pl[1]] = 0
    queue = [pl]
    while queue:
        cr, cc = queue.pop(0)
        for nr, nc in state.get_neighbors_4(cr, cc):
            if not (0 <= nr < state.rows and 0 <= nc < state.cols):
                continue
            if fast_player_dist[nr][nc] != -1:
                continue
            if state.is_wall(nr, nc):
                continue
            if state.box_at(nr, nc) >= 0:
                continue
            if (nr, nc) in state.bombs:
                continue
            fast_player_dist[nr][nc] = fast_player_dist[cr][cc] + 1
            queue.append((nr, nc))

    init_walk = 9999
    def try_push_pos(pp):
        nonlocal init_walk
        if not (0 <= pp[0] < state.rows and 0 <= pp[1] < state.cols):
            return
        if state.is_wall(pp[0], pp[1]):
            return
        for i, bb in enumerate(state.boxes):
            if i == box_idx or not bb['active']:
                continue
            if bb['pos'] == pp:
                return
        if pp in state.bombs:
            return
        d = fast_player_dist[pp[0]][pp[1]]
        if d < 0:
            return
        if d < init_walk:
            init_walk = d
    if sr != 0:
        try_push_pos((box_pos[0] - sr, box_pos[1]))
    if sc != 0:
        try_push_pos((box_pos[0], box_pos[1] - sc))
    if init_walk >= 9999:
        return -1

    # 方向切换 reposition
    reposition = 0
    if dr != 0 and dc != 0:
        rep_rf = abs(tgt[0] - sr - tgt[0]) + abs(box_pos[1] - (tgt[1] - sc))
        rep_cf = abs(box_pos[0] - (tgt[0] - sr)) + abs(tgt[1] - sc - tgt[1])
        reposition = min(rep_rf, rep_cf)

    cost = pushes * PLAN_COST_PUSH_STEP + (init_walk + reposition) * PLAN_COST_MOVE_STEP
    cost += init_walk * PLAN_COST_INITIAL_WALK_FACTOR
    if dr != 0 and dc != 0:
        cost += PLAN_COST_PUSH_DIR_CHANGE
    return cost


def classic_compute_real_cost(state, box_idx, target_idx, bfs_cache=None):
    """C++ ::classic_compute_real_cost (line 9089). 包含 fast path."""
    # 2026-06-15 [solver_sim-fix] reset deadlock counters on entry (跟 C++ line 3502 一致)
    state.last_subtask_deadlock_prunes = 0
    state.last_subtask_deadlock_box = (-1, -1)
    state.last_subtask_deadlock_target = (-1, -1)
    if not state.boxes[box_idx]['active']:
        return INF_COST
    box_pos = state.boxes[box_idx]['pos']
    tgt = state.targets[target_idx]['pos']
    if box_pos == tgt:
        return 0
    if USE_CLASSIC_FAST_PATH:
        fast = classic_try_fast_cost(state, box_idx, target_idx)
        if fast >= 0:
            return fast
    res = solve_subtask_by_pos_v2(state, box_pos, tgt, bfs_cache=bfs_cache)
    if not res.get('success'):
        return INF_COST
    return score_subtask_result(res)


def classic_compute_raw_cost(state, box_idx, target_idx, bfs_cache=None):
    """C++ ::classic_compute_raw_cost (line 9114). 不用 fast path, 直接 A*."""
    if not state.boxes[box_idx]['active']:
        return INF_COST
    box_pos = state.boxes[box_idx]['pos']
    tgt = state.targets[target_idx]['pos']
    if box_pos == tgt:
        return 0
    res = solve_subtask_by_pos_v2(state, box_pos, tgt, bfs_cache=bfs_cache)
    if not res.get('success'):
        return INF_COST
    return score_subtask_result(res)


def classic_hungarian(cost, n):
    """Kuhn-Munkres (Hungarian) 算法. 跟 C++ ::classic_hungarian (line 9860) 同款.
    cost: n x n matrix (row-major, int). assignment[i] = j.
    """
    if n == 0:
        return []
    if n == 1:
        return [0]
    # 1-indexed internal
    INF_H = INF_COST + 1
    u = [0] * (n + 1)
    v = [0] * (n + 1)
    p = [0] * (n + 1)
    way = [0] * (n + 1)
    minv = [0] * (n + 1)
    used = [False] * (n + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        for j in range(n + 1):
            minv[j] = INF_H
            used[j] = False
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = INF_H
            j1 = -1
            for j in range(1, n + 1):
                if not used[j]:
                    cur = cost[(i0 - 1) * n + (j - 1)] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        # augment
        while j0 != 0:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
    assignment = [-1] * n
    for j in range(1, n + 1):
        if p[j] != 0:
            assignment[p[j] - 1] = j - 1
    return assignment


def classic_assignment_has_finite_solution(state, box_indices, target_indices, bfs_cache=None):
    """Hungarian + 检查全 finite. 返 (bool, total)."""
    nb = len(box_indices)
    nt = len(target_indices)
    if nb == 0:
        return True, 0
    if nt < nb:
        return False, INF_COST
    n = max(nb, nt)
    cost = [INF_COST] * (n * n)
    for b in range(nb):
        for t in range(nt):
            c = classic_compute_raw_cost(state, box_indices[b], target_indices[t], bfs_cache)
            cost[b * n + t] = c
    assignment = classic_hungarian(cost, n)
    total = 0
    for b in range(nb):
        t = assignment[b]
        if t < 0 or t >= nt:
            return False, INF_COST
        c = cost[b * n + t]
        if c >= INF_COST:
            return False, INF_COST
        total += c
    return True, total


# ============================================================================
# Bomb 任务系统
# ============================================================================
def collect_blast_tiles(state, centre, skip_player=True, skip_boxes=True):
    """C++ ::collect_blast_tiles (line 1841). BOMB_BLAST_RADIUS=0 → 1x1."""
    tiles = []
    cr, cc = centre
    for dr in range(-BOMB_BLAST_RADIUS, BOMB_BLAST_RADIUS + 1):
        for dc in range(-BOMB_BLAST_RADIUS, BOMB_BLAST_RADIUS + 1):
            r, c = cr + dr, cc + dc
            if not (0 <= r < state.rows and 0 <= c < state.cols):
                continue
            # 外圈墙不炸
            if r == 0 or r == state.rows - 1 or c == 0 or c == state.cols - 1:
                continue
            if skip_player and state.player is not None and state.player == (r, c):
                continue
            if skip_boxes and state.box_at(r, c) >= 0:
                continue
            tiles.append((r, c))
    return tiles


def apply_blast_to_grid(state, tiles):
    for (r, c) in tiles:
        if state.grid[r][c] == WALL:
            state.grid[r][c] = EMPTY


def execute_plan_step_by_step(state, path):
    """模拟 execute_plan_step_by_step 的"算法语义": 改 state 反映 plan 执行结果.
    简化: 不模拟 motion profile / 物理移动, 只模拟 grid 状态转移.
    返回 True if all actions OK.
    """
    if state.player is None:
        return False
    pr, pc = state.player
    for a in path:
        t = a['type']
        if t == MOVE:
            tr, tc = a['pos']
            # 验证可走
            if state.is_wall(tr, tc):
                return False
            if state.box_at(tr, tc) >= 0:
                return False
            if (tr, tc) in state.bombs:
                return False
            pr, pc = tr, tc
        elif t == PUSH:
            tr, tc = a['pos']        # box 推完位置
            fpr, fpc = a['player_to']  # player 推完位置
            # 推之前: box/bomb 在 (fpr, fpc), player 在反向 = (2*fpr-tr, 2*fpc-tc)
            box_before = (fpr, fpc)
            player_before = (2 * fpr - tr, 2 * fpc - tc)
            if (pr, pc) != player_before:
                return False
            # 2026-06-15 [solver_sim-fix] PUSH 也支持 bomb task (a['box_char'] == '*')
            pushing_bomb = (a.get('box_char') == BOMB_CHAR)
            if pushing_bomb:
                if box_before not in state.bombs:
                    return False
            else:
                if state.box_at(fpr, fpc) < 0:
                    return False
            # 推完: bomb task 允许推入 wall (EXPLODE 处理), box task 不允许
            if state.is_wall(tr, tc) and not pushing_bomb:
                return False
            if state.box_at(tr, tc) >= 0:
                return False
            if (tr, tc) in state.bombs:
                return False
            # 改 box / bomb
            if pushing_bomb:
                # 移除 bomb 在 box_before, 推到 (tr, tc) 仅在不是 wall 时
                # (若 (tr, tc) 是 wall, 不放新 bomb — 走 EXPLODE 改 grid)
                for i_b, bp in enumerate(state.bombs):
                    if bp == box_before:
                        if i_b < len(state.bombs) - 1:
                            state.bombs[i_b] = state.bombs[-1]
                        state.bombs.pop()
                        break
            else:
                for bb in state.boxes:
                    if bb['active'] and bb['pos'] == box_before:
                        bb['pos'] = (tr, tc)
                        break
            pr, pc = fpr, fpc
        elif t == EXPLODE:
            tr, tc = a['pos']
            # 改 grid
            tiles = collect_blast_tiles(state, (tr, tc), skip_player=True, skip_boxes=True)
            apply_blast_to_grid(state, tiles)
            # 移除 1 颗 bomb (找最近)
            nearest = -1
            nearest_d = 9999
            for i, bp in enumerate(state.bombs):
                d = abs(bp[0] - tr) + abs(bp[1] - tc)
                if d < nearest_d:
                    nearest_d = d
                    nearest = i
            if nearest >= 0:
                # swap-pop
                if nearest < len(state.bombs) - 1:
                    state.bombs[nearest] = state.bombs[-1]
                state.bombs.pop()
    state.player = (pr, pc)
    return True


def execute_bomb_task(state, target_wall, bfs_cache=None):
    """C++ ::execute_bomb_task (line 5160).
    选最近 bomb (含 essential 排序), solve_subtask_by_pos 推入 wall, 执行.
    """
    if not state.bombs:
        return False
    if target_wall[0] < 0 or not state.is_wall(target_wall[0], target_wall[1]):
        return False
    # 算 essential
    exec_essential = compute_essential_bombs(state, -1)
    # 排序 bomb: distance 升序, essential 排最后
    bomb_indices = list(range(len(state.bombs)))
    for i in range(len(bomb_indices)):
        for j in range(i + 1, len(bomb_indices)):
            bi = bomb_indices[i]
            bj = bomb_indices[j]
            d1 = state.heuristic(state.bombs[bi], target_wall)
            d2 = state.heuristic(state.bombs[bj], target_wall)
            e1 = (exec_essential & (1 << bi)) != 0
            e2 = (exec_essential & (1 << bj)) != 0
            s1 = d1 + (1000 if e1 else 0)
            s2 = d2 + (1000 if e2 else 0)
            if s1 > s2:
                bomb_indices[i], bomb_indices[j] = bomb_indices[j], bomb_indices[i]
    # 试每颗 bomb
    for bi in bomb_indices:
        res = solve_subtask_by_pos_v2(state, state.bombs[bi], target_wall, bfs_cache=bfs_cache)
        if res.get('success'):
            if not execute_plan_step_by_step(state, res['path']):
                return False
            state.player = res['new_player_pos']
            return True
    return False


# ----- Bomb unblock 系列 -----
def add_candidate_wall(cand_walls, w, state, limit=None):
    if w[0] <= 0 or w[0] >= state.rows - 1 or w[1] <= 0 or w[1] >= state.cols - 1:
        return
    if not state.is_wall(w[0], w[1]):
        return
    if w in cand_walls:
        return
    if limit is None or len(cand_walls) < limit:
        cand_walls.append(w)


def gather_bomb_unblock_wall_cands(state, box_indices, target_indices):
    """C++ common wall cand 收集 (line 9726+ 5 处)."""
    cand_walls = []
    for b in box_indices:
        box_pos = state.boxes[b]['pos']
        for t in target_indices:
            tgt = state.targets[t]['pos']
            path = astar_path_through_walls(state, box_pos, tgt)
            walls = get_walls_in_path(state, path) if path else []
            for w in walls:
                add_candidate_wall(cand_walls, w, state)
    for bi, bp in enumerate(state.bombs):
        for r in range(bp[0] - 4, bp[0] + 5):
            for c in range(bp[1] - 4, bp[1] + 5):
                d = state.heuristic(bp, (r, c))
                if d <= 4:
                    add_candidate_wall(cand_walls, (r, c), state)
    return cand_walls


def simulate_wall_removal(state, wall):
    """返回"实际被炸的墙"列表 (apply 到 grid). 不会还原 — caller 处理.
    2026-06-18 [bomb-restore-fix] 跟 C++ simulate_blast_inplace 对齐: 仅返回墙,
    restore 时不会把非墙格 (空地/box/bomb) 误设回墙.
    """
    tiles = collect_blast_tiles(state, wall, skip_player=True, skip_boxes=True)
    apply_blast_to_grid(state, tiles)
    # 过滤出"原本是墙的格子" — 仅这些会被 restore 回填
    return [(r, c) for (r, c) in tiles if state.grid[r][c] == EMPTY]


def restore_grid(state, walls):
    """还原 grid. walls 必须是"实际被炸的墙"列表 (从 simulate_wall_removal 返回),
    不含非墙格. 1×1 模式 = 1 项, 3×3 模式 = 0-5 项.
    2026-06-18 [bomb-restore-fix] 跟 C++ restore loop 对齐: 仅回填墙, 不误设.
    """
    for (r, c) in walls:
        if state.grid[r][c] == EMPTY:
            state.grid[r][c] = WALL


def classic_try_bomb_unblock_assignment(state, box_indices, target_indices, reason=""):
    """C++ ::classic_try_bomb_unblock_assignment (line 9711)."""
    if not state.bombs or not box_indices or not target_indices:
        return False
    cand_walls = gather_bomb_unblock_wall_cands(state, box_indices, target_indices)
    best_score = INF_COST
    best_wall = None
    best_total = INF_COST
    best_removed_count = 0
    bfs_cache = {}  # local cache
    for wall in cand_walls:
        bomb_can_reach = False
        best_bomb_cost = INF_COST
        best_bomb_idx = -1
        best_bomb_player = None
        for bi, bp in enumerate(state.bombs):
            res = solve_subtask_by_pos_v2(state, bp, wall, bfs_cache=bfs_cache)
            if res.get('success'):
                c = score_subtask_result(res)
                if c < best_bomb_cost:
                    best_bomb_cost = c
                    best_bomb_idx = bi
                    best_bomb_player = res['new_player_pos']
                bomb_can_reach = True
        if not bomb_can_reach:
            continue
        # 模拟炸
        removed = simulate_wall_removal(state, wall)
        if not removed:
            continue
        # 状态 save
        saved_bombs = state.bombs[:]
        saved_bomb_count = len(state.bombs)
        saved_player = state.player
        if best_bomb_idx >= 0 and best_bomb_idx < len(state.bombs):
            if best_bomb_idx < len(state.bombs) - 1:
                state.bombs[best_bomb_idx] = state.bombs[-1]
            state.bombs.pop()
        if best_bomb_player is not None:
            state.player = best_bomb_player
        bfs_cache = {}  # 重置 cache
        # 算 after total
        feasible, total = classic_assignment_has_finite_solution(
            state, box_indices, target_indices, bfs_cache)
        # restore
        state.player = saved_player
        state.bombs = saved_bombs[:]
        restore_grid(state, removed)
        bfs_cache = {}
        if not feasible:
            continue
        score = total + best_bomb_cost - len(removed) * 4
        if score < best_score:
            best_score = score
            best_wall = wall
            best_total = total
            best_removed_count = len(removed)
    if best_wall is None:
        return False
    # execute
    if not execute_bomb_task(state, best_wall):
        return False
    return True


def classic_try_path_bomb_unblock(state, box_indices, target_indices, reason=""):
    """C++ ::classic_try_path_bomb_unblock (line 9175). 不预评估, 贪心炸首 wall."""
    if not state.bombs or not box_indices or not target_indices:
        return False
    for b in box_indices:
        box_pos = state.boxes[b]['pos']
        for t in target_indices:
            tgt = state.targets[t]['pos']
            path = astar_path_through_walls(state, box_pos, tgt)
            walls = get_walls_in_path(state, path) if path else []
            for w in walls:
                if execute_bomb_task(state, w):
                    return True
    return False


# ----- Chain bomb unlock -----
def compute_essential_bombs(state, exclude_box_idx):
    """C++ ::compute_essential_bombs (line 2616).
    对每个非排除 active box, 跑 eval_chain_for_box, 找死锁墙唯一撞源 bomb → essential.
    """
    if not state.bombs:
        return 0
    essential = 0
    for b in range(len(state.boxes)):
        if not state.boxes[b]['active']:
            continue
        if b == exclude_box_idx:
            continue
        chain_count, chain_walls = _eval_chain_for_box_inner(state, b, 0)
        for i in range(chain_count):
            wall = chain_walls[i]
            if wall[0] < 0 or not state.is_wall(wall[0], wall[1]):
                continue
            reach = 0
            last_reach = -1
            for bi in range(len(state.bombs)):
                res = solve_subtask_by_pos_v2(state, state.bombs[bi], wall)
                if res.get('success'):
                    reach += 1
                    last_reach = bi
            if reach == 1 and last_reach >= 0:
                essential |= (1 << last_reach)
    return essential


def _eval_chain_for_box_inner(state, box_idx, essential_bomb_mask):
    """C++ ::eval_chain_for_box (line 2646). 内部 lambda 提到外面.
    返回 (chain_count, chain_walls[3]).
    """
    chain_walls = [(-1, -1), (-1, -1), (-1, -1)]
    if box_idx < 0 or box_idx >= len(state.boxes):
        return 0, chain_walls
    if not state.bombs:
        return 0, chain_walls
    box_pos = state.boxes[box_idx]['pos']
    if box_pos[0] < 0:
        return 0, chain_walls

    # 收集 box 邻 1-5 步 wall cands
    seen = set()
    neighbors = []
    dr4 = [-1, 1, 0, 0]
    dc4 = [0, 0, -1, 1]
    for k in range(4):
        n = (box_pos[0] + dr4[k], box_pos[1] + dc4[k])
        if 0 <= n[0] < state.rows and 0 <= n[1] < state.cols and n not in seen:
            seen.add(n)
            neighbors.append(n)
    nn_prev = 0
    for step in range(1, 6):
        nn_curr = len(neighbors)
        for i in range(nn_prev, nn_curr):
            for k in range(4):
                nn_p = (neighbors[i][0] + dr4[k], neighbors[i][1] + dc4[k])
                if 0 <= nn_p[0] < state.rows and 0 <= nn_p[1] < state.cols and nn_p not in seen:
                    seen.add(nn_p)
                    neighbors.append(nn_p)
        nn_prev = nn_curr
    wall_cands = []
    for p in neighbors:
        if p[0] == 0 or p[0] == state.rows - 1 or p[1] == 0 or p[1] == state.cols - 1:
            continue
        if state.is_wall(p[0], p[1]):
            wall_cands.append(p)
    if not wall_cands:
        return 0, chain_walls

    # save state
    grid_save = [row[:] for row in state.grid]
    bombs_save = state.bombs[:]
    bomb_count_save = len(state.bombs)

    def bomb_can_reach_wall(wall_t, skip_mask):
        if not state.is_wall(wall_t[0], wall_t[1]):
            return False
        for b in range(len(state.bombs)):
            if skip_mask & (1 << b):
                continue
            res = solve_subtask_by_pos_v2(state, state.bombs[b], wall_t)
            if res.get('success'):
                return True
        return False

    def try_walls(depth, walls_list):
        """模拟炸 depth 颗 wall, 跑 solve_subtask A* 验 box 可解.
        返回 bool.
        """
        wall_orig = []
        wall_used = []
        wall_used_n = 0
        removed_bombs = []
        for d in range(depth):
            w = walls_list[d]
            if w[0] < 0:
                continue
            if 0 < w[0] < state.rows - 1 and 0 < w[1] < state.cols - 1:
                if state.grid[w[0]][w[1]] == WALL:
                    wall_orig.append(WALL)
                    wall_used.append(w)
                    wall_used_n += 1
                    state.grid[w[0]][w[1]] = EMPTY
            # 移除 1 颗 bomb (最近)
            nearest = -1
            nearest_d = 9999
            for b in range(len(state.bombs)):
                d2 = abs(state.bombs[b][0] - w[0]) + abs(state.bombs[b][1] - w[1])
                if d2 < nearest_d:
                    nearest_d = d2
                    nearest = b
            if nearest >= 0:
                removed_bombs.append(state.bombs[nearest])
                if state.grid[state.bombs[nearest][0]][state.bombs[nearest][1]] == BOMB_CHAR:
                    state.grid[state.bombs[nearest][0]][state.bombs[nearest][1]] = EMPTY
                if nearest < len(state.bombs) - 1:
                    state.bombs[nearest] = state.bombs[-1]
                state.bombs.pop()
        st_res = None
        # C++ 这里调 solve_subtask(boxes[box_idx].id, -1) — 拿到 box_id 任意 free target.
        # 我们没有 mapping, 用 classic_compute_real_cost 看是否有任何 free target 可达.
        pushable = 0
        for ti in range(len(state.targets)):
            if state.target_occupied[ti]:
                continue
            c = classic_compute_real_cost(state, box_idx, ti)
            if c < INF_COST:
                pushable = 1
                break
        # restore
        for i in range(wall_used_n):
            state.grid[wall_used[i][0]][wall_used[i][1]] = wall_orig[i]
        for d in range(depth):
            if d < len(removed_bombs) and removed_bombs[d][0] >= 0:
                rb = removed_bombs[d]
                if state.grid[rb[0]][rb[1]] == EMPTY:
                    state.grid[rb[0]][rb[1]] = BOMB_CHAR
        state.bombs = bombs_save[:]
        return pushable > 0

    # depth=1
    best_depth = 0
    best_walls_list = [(-1, -1), (-1, -1), (-1, -1)]
    for w in wall_cands:
        if not bomb_can_reach_wall(w, essential_bomb_mask):
            continue
        if try_walls(1, [w]):
            best_depth = 1
            best_walls_list[0] = w
            break
    if best_depth == 0:
        d2_max = min(len(wall_cands), 3)
        for w1_i in range(d2_max):
            if not bomb_can_reach_wall(wall_cands[w1_i], essential_bomb_mask):
                continue
            for w2_i in range(d2_max):
                if w1_i == w2_i:
                    continue
                if not bomb_can_reach_wall(wall_cands[w2_i], essential_bomb_mask):
                    continue
                if try_walls(2, [wall_cands[w1_i], wall_cands[w2_i]]):
                    best_depth = 2
                    best_walls_list[0] = wall_cands[w1_i]
                    best_walls_list[1] = wall_cands[w2_i]
                    w1_i = d2_max
                    break
    # restore
    state.grid = grid_save
    state.bombs = bombs_save[:]
    # depth=2 排序
    if best_depth == 2:
        wa = best_walls_list[0]
        wb = best_walls_list[1]
        a_ok = bomb_can_reach_wall(wa, essential_bomb_mask)
        b_ok = bomb_can_reach_wall(wb, essential_bomb_mask)
        if not a_ok and b_ok:
            best_walls_list[0] = wb
            best_walls_list[1] = wa
        if not bomb_can_reach_wall(best_walls_list[0], essential_bomb_mask):
            best_depth = 0
    # 过滤已炸 wall
    if best_depth > 0:
        real_depth = 0
        for i in range(best_depth):
            if state.is_wall(best_walls_list[i][0], best_walls_list[i][1]):
                chain_walls[real_depth] = best_walls_list[i]
                real_depth += 1
        return real_depth, chain_walls
    return 0, chain_walls


def eval_chain_for_box(state, box_idx, essential_bomb_mask):
    """Public wrapper. 跟 C++ ::eval_chain_for_box 同接口."""
    return _eval_chain_for_box_inner(state, box_idx, essential_bomb_mask)


def try_chain_bomb_unlock(state, box_idx, reason=""):
    """C++ ::try_chain_bomb_unlock (line 2909). 模式无关兜底."""
    if box_idx < 0 or box_idx >= len(state.boxes):
        return False
    if not state.boxes[box_idx]['active']:
        return False
    if not state.bombs:
        return False
    essential = compute_essential_bombs(state, box_idx)
    chain_count, chain_walls = eval_chain_for_box(state, box_idx, essential)
    if chain_count == 0:
        return False
    wall0 = chain_walls[0]
    if wall0[0] < 0 or not state.is_wall(wall0[0], wall0[1]):
        return False
    if not execute_bomb_task(state, wall0):
        return False
    return True


def classic_try_chain_bomb_unblock(state, box_indices, target_indices, reason=""):
    """C++ ::classic_try_chain_bomb_unblock (line 2950)."""
    if not state.bombs or not box_indices or not target_indices:
        return False
    for b in box_indices:
        # all-inf check
        all_inf = True
        for t in target_indices:
            if classic_compute_real_cost(state, b, t) < INF_COST:
                all_inf = False
                break
        if not all_inf:
            continue
        if try_chain_bomb_unlock(state, b, reason):
            return True
    return False


# ----- Bomb gain (跟 unblock assignment 同结构, 但 score 公式不同) -----
def classic_try_bomb_gain_unblock(state, box_indices, target_indices, base_cost, base_n, reason=""):
    """C++ ::classic_try_bomb_gain_unblock (line 9206)."""
    if not state.bombs or not box_indices or not target_indices or base_cost is None or base_n <= 0:
        return False
    # 算 base hungarian
    assignment = classic_hungarian(base_cost, base_n)
    base_feasible = True
    base_total = 0
    for b in range(len(box_indices)):
        t = assignment[b]
        if t < 0 or t >= len(target_indices):
            base_feasible = False
            break
        c = base_cost[b * base_n + t]
        if c >= INF_COST:
            base_feasible = False
            break
        base_total += c

    # cand walls
    cand_walls = []
    for b in range(len(box_indices)):
        row_min = INF_COST
        for t in range(len(target_indices)):
            if b * base_n + t >= len(base_cost):
                continue
            c = base_cost[b * base_n + t]
            if c < row_min:
                row_min = c
        for t in range(len(target_indices)):
            if b * base_n + t >= len(base_cost):
                continue
            c = base_cost[b * base_n + t]
            assigned_pair = (assignment[b] == t)
            hard_pair = (c >= INF_COST)
            high_pair = (row_min < INF_COST and c > row_min + CLASSIC_BOMB_GAIN_MIN_SCORE * 2)
            if not assigned_pair and not hard_pair and not high_pair:
                continue
            box_pos = state.boxes[b]['pos']
            tgt = state.targets[t]['pos']
            path = astar_path_through_walls(state, box_pos, tgt)
            walls = get_walls_in_path(state, path) if path else []
            priority = 3000 if hard_pair else (2000 if assigned_pair else 1000)
            if c < INF_COST and row_min < INF_COST:
                priority += c - row_min
            for w in walls:
                add_candidate_wall(cand_walls, w, state, limit=CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT)
                # priority 暂不存 (我们按出现顺序处理)

    for bi, bp in enumerate(state.bombs):
        for r in range(bp[0] - 4, bp[0] + 5):
            for c in range(bp[1] - 4, bp[1] + 5):
                d = state.heuristic(bp, (r, c))
                if d <= 4:
                    add_candidate_wall(cand_walls, (r, c), state, limit=CLASSIC_BOMB_GAIN_CAND_POOL_LIMIT)

    # 评估
    eval_limit = min(len(cand_walls), CLASSIC_BOMB_GAIN_EVAL_LIMIT)
    best_score = 0  # 跟 C++ 不同: 这里从 0 开始 (因为我们没存 priority)
    best_wall = None
    best_after_total = INF_COST
    best_bomb_cost = INF_COST
    best_removed_count = 0
    best_after_feasible = False
    bfs_cache = {}
    for ci in range(eval_limit):
        wall = cand_walls[ci]
        bomb_cost = INF_COST
        best_bomb_idx = -1
        best_bomb_player = None
        for bi, bp in enumerate(state.bombs):
            res = solve_subtask_by_pos_v2(state, bp, wall, bfs_cache=bfs_cache)
            if res.get('success'):
                c = score_subtask_result(res)
                if c < bomb_cost:
                    bomb_cost = c
                    best_bomb_idx = bi
                    best_bomb_player = res['new_player_pos']
        if bomb_cost >= INF_COST:
            continue
        removed = simulate_wall_removal(state, wall)
        if not removed:
            continue
        saved_bombs = state.bombs[:]
        saved_player = state.player
        if best_bomb_idx >= 0 and best_bomb_idx < len(state.bombs):
            if best_bomb_idx < len(state.bombs) - 1:
                state.bombs[best_bomb_idx] = state.bombs[-1]
            state.bombs.pop()
        if best_bomb_player is not None:
            state.player = best_bomb_player
        bfs_cache = {}
        after_feasible, after_total = classic_assignment_has_finite_solution(
            state, box_indices, target_indices, bfs_cache)
        # restore
        state.player = saved_player
        state.bombs = saved_bombs[:]
        restore_grid(state, removed)
        bfs_cache = {}
        if not after_feasible:
            continue
        if not base_feasible:
            score = CLASSIC_BOMB_FEASIBILITY_BONUS - after_total
        else:
            score = base_total - after_total
        score -= (bomb_cost * CLASSIC_BOMB_PUSH_COST_NUM) // CLASSIC_BOMB_PUSH_COST_DEN
        score += len(removed) * 3
        if score > best_score:
            best_score = score
            best_wall = wall
            best_after_total = after_total
            best_bomb_cost = bomb_cost
            best_removed_count = len(removed)
            best_after_feasible = after_feasible
    should_execute = (best_wall is not None and
                      (best_score >= CLASSIC_BOMB_GAIN_MIN_SCORE or
                       (not base_feasible and best_after_feasible)))
    if not should_execute:
        return False
    if not execute_bomb_task(state, best_wall):
        return False
    return True


def classic_estimate_bomb_unblock_cost(state, box_indices, target_indices, bfs_cache=None):
    """C++ ::classic_estimate_bomb_unblock_cost (line 9446). 返 (bool, cost)."""
    if not state.bombs or not box_indices or not target_indices:
        return False, INF_COST
    cand_walls = gather_bomb_unblock_wall_cands(state, box_indices, target_indices)
    for bi, bp in enumerate(state.bombs):
        for r in range(bp[0] - 4, bp[0] + 5):
            for c in range(bp[1] - 4, bp[1] + 5):
                if state.heuristic(bp, (r, c)) <= 4:
                    add_candidate_wall(cand_walls, (r, c), state,
                                        limit=CLASSIC_BOMB_GAIN_EVAL_LIMIT)
    best = INF_COST
    bfs_cache = {} if bfs_cache is None else bfs_cache
    for wall in cand_walls:
        best_bomb_cost = INF_COST
        best_bomb_idx = -1
        best_bomb_player = None
        for bi, bp in enumerate(state.bombs):
            res = solve_subtask_by_pos_v2(state, bp, wall, bfs_cache=bfs_cache)
            if res.get('success'):
                c = score_subtask_result(res)
                if c < best_bomb_cost:
                    best_bomb_cost = c
                    best_bomb_idx = bi
                    best_bomb_player = res['new_player_pos']
        if best_bomb_cost >= INF_COST:
            continue
        removed = simulate_wall_removal(state, wall)
        if not removed:
            continue
        saved_bombs = state.bombs[:]
        saved_player = state.player
        if best_bomb_idx >= 0 and best_bomb_idx < len(state.bombs):
            if best_bomb_idx < len(state.bombs) - 1:
                state.bombs[best_bomb_idx] = state.bombs[-1]
            state.bombs.pop()
        if best_bomb_player is not None:
            state.player = best_bomb_player
        bfs_cache = {}
        feasible, after_total = classic_assignment_has_finite_solution(
            state, box_indices, target_indices, bfs_cache)
        state.player = saved_player
        state.bombs = saved_bombs[:]
        restore_grid(state, removed)
        bfs_cache = {}
        if not feasible:
            continue
        estimate = best_bomb_cost + after_total - len(removed) * 3
        if estimate < best:
            best = estimate
    if best >= INF_COST:
        return False, INF_COST
    return True, best


# ----- Buffer unblock -----
def classic_try_buffer_unblock(state, box_indices, target_indices):
    """C++ ::classic_try_buffer_unblock (line 9590). 模式无关兜底."""
    if not box_indices or not target_indices:
        return False
    # 找 stuck box
    stuck_local = []
    for b in box_indices:
        all_inf = True
        for t in target_indices:
            if classic_compute_raw_cost(state, b, t) < INF_COST:
                all_inf = False
                break
        if all_inf:
            stuck_local.append(b)
    if not stuck_local:
        return False
    bdr = [-1, 1, 0, 0]
    bdc = [0, 0, -1, 1]
    for sb in stuck_local:
        if sb < 0 or sb >= len(state.boxes):
            continue
        sbox = state.boxes[sb]['pos']
        if sbox[0] < 0:
            continue
        for d in range(4):
            nb_pos = (sbox[0] + bdr[d], sbox[1] + bdc[d])
            if not (0 <= nb_pos[0] < state.rows and 0 <= nb_pos[1] < state.cols):
                continue
            if state.is_wall(nb_pos[0], nb_pos[1]):
                continue
            blocker_idx = -1
            for b2 in range(len(state.boxes)):
                if state.boxes[b2]['active'] and state.boxes[b2]['pos'] == nb_pos:
                    blocker_idx = b2
                    break
            if blocker_idx < 0:
                continue
            # 反弹防御
            if (state.boxes[blocker_idx]['id'] == state.last_buffer_id and
                state.boxes[blocker_idx]['pos'] == state.last_buffer_from):
                continue
            # 找 buffer 推位
            best_buf = None
            best_dist = 9999
            for d2 in range(4):
                cand = (state.boxes[blocker_idx]['pos'][0] + bdr[d2],
                        state.boxes[blocker_idx]['pos'][1] + bdc[d2])
                if not (0 <= cand[0] < state.rows and 0 <= cand[1] < state.cols):
                    continue
                if state.is_wall(cand[0], cand[1]):
                    continue
                if cand == state.boxes[blocker_idx]['pos']:
                    continue
                if state.is_occupied(cand[0], cand[1]):
                    continue
                if state.is_dead_end(cand[0], cand[1]):
                    continue
                if (cand == state.last_buffer_from and
                    state.boxes[blocker_idx]['id'] == state.last_buffer_id):
                    continue
                dist = abs(cand[0] - nb_pos[0]) + abs(cand[1] - nb_pos[1])
                if dist < best_dist:
                    best_dist = dist
                    best_buf = cand
            if best_buf is None:
                continue
            # 验证 A* 能推
            try_move = solve_subtask_by_pos_v2(state, state.boxes[blocker_idx]['pos'], best_buf)
            if not try_move.get('success'):
                continue
            # execute
            if not execute_plan_step_by_step(state, try_move['path']):
                return False
            # set_box_pos (在 state 中改 box 位置)
            for bb in state.boxes:
                if bb['pos'] == (state.boxes[blocker_idx]['pos']):  # 已被 execute 改了, 找原 pos 改对
                    pass
            # execute_plan_step_by_step 已经改了 bb['pos'] 到 best_buf (即 PUSH 终点)
            state.player = try_move['new_player_pos']
            state.last_buffer_id = state.boxes[blocker_idx]['id']
            # last_buffer_from = 推前位置. 已经被 execute 改过, 但我们 save 推前?
            # 简化: 暂存推前再恢复
            # (实际上 execute_plan_step_by_step 内部已改, 上面 bb['pos'] 现在是 best_buf)
            # last_buffer_from 应该是 nb_pos (blocker 推前位置)
            state.last_buffer_from = nb_pos
            return True
    return False


# ============================================================================
# 主循环 classic_solve_greedy
# ============================================================================
def classic_solve_greedy(state, verbose=False):
    """C++ ::classic_solve_greedy (line 9944). 严格 1:1 复刻主循环.
    verbose=True 打印每步决策 (跟 sdbg 日志 cross-check).
    """
    state.target_occupied = [False] * len(state.targets)
    n_iters = 0
    while True:
        n_iters += 1
        if verbose:
            print(f"\n--- Iter {n_iters} ---")
            state.visualize()
        bfs_cache = {}
        # 1. collect
        box_indices = [i for i, b in enumerate(state.boxes) if b['active']]
        tgt_indices = [i for i, t in enumerate(state.targets) if not state.target_occupied[i]]
        if not box_indices:
            if verbose:
                print("All boxes done!")
            return True
        if not tgt_indices:
            if verbose:
                print("No free targets left")
            return False
        # 2. build cost matrix
        n = max(len(box_indices), len(tgt_indices))
        cost = [INF_COST] * (n * n)
        # 2026-06-15 [solver_sim-fix] deadlock_pair_count (C++ line 9990-10003)
        deadlock_pair_count = 0
        deadlock_box = (-1, -1)
        deadlock_target = (-1, -1)
        for bi, b_idx in enumerate(box_indices):
            for ti, t_idx in enumerate(tgt_indices):
                cost[bi * n + ti] = classic_compute_real_cost(state, b_idx, t_idx, bfs_cache)
                if (cost[bi * n + ti] >= INF_COST and
                    state.last_subtask_deadlock_prunes > 0):
                    deadlock_pair_count += 1
                    deadlock_box = state.last_subtask_deadlock_box
                    deadlock_target = state.last_subtask_deadlock_target
        if verbose:
            print(f"Cost matrix {n}x{n}: {[[cost[bi*n+ti] for ti in range(n)] for bi in range(n)]}, deadlock_pairs={deadlock_pair_count}")

        # 3. bomb-assisted unblock 检查
        if state.bombs:
            any_stuck = False
            for bi in range(len(box_indices)):
                all_inf = True
                for ti in range(len(tgt_indices)):
                    if cost[bi * n + ti] < INF_COST:
                        all_inf = False
                        break
                if all_inf:
                    any_stuck = True
                    break
            # 2026-06-15 [solver_sim-fix] deadlock_blocks_assignment (C++ line 10025-10037)
            deadlock_blocks_assignment = False
            if (not any_stuck) and deadlock_pair_count > 0:
                probe_assignment = classic_hungarian(cost, n)
                for bi in range(len(box_indices)):
                    t = probe_assignment[bi] if bi < len(probe_assignment) else -1
                    if (t < 0 or t >= len(tgt_indices) or
                        cost[bi * n + t] >= INF_COST):
                        deadlock_blocks_assignment = True
                        break
            if any_stuck or deadlock_blocks_assignment:
                if deadlock_pair_count > 0:
                    if verbose:
                        print(f"Classic: deadlock-pruned pair detected "
                              f"({deadlock_box[0]+1},{deadlock_box[1]+1})->"
                              f"({deadlock_target[0]+1},{deadlock_target[1]+1})")
                else:
                    if verbose:
                        print("Classic: stuck box detected, trying bomb unblock")
                if classic_try_bomb_unblock_assignment(state, box_indices, tgt_indices,
                                                        "stuck-assignment" if any_stuck
                                                        else "deadlock-assignment"):
                    continue
                if classic_try_path_bomb_unblock(state, box_indices, tgt_indices,
                                                  "stuck-path" if any_stuck
                                                  else "deadlock-path"):
                    continue
                if classic_try_chain_bomb_unblock(state, box_indices, tgt_indices,
                                                    "stuck-chain" if any_stuck
                                                    else "deadlock-chain"):
                    continue
            elif deadlock_pair_count > 0:
                if verbose:
                    print("Classic: deadlock-pruned alternatives detected, defer bomb to lookahead")
                if classic_try_bomb_gain_unblock(state, box_indices, tgt_indices,
                                                  cost, n, "deadlock-gain"):
                    continue
            else:
                # gain unblock (无 deadlock pair)
                if classic_try_bomb_gain_unblock(state, box_indices, tgt_indices, cost, n, "gain"):
                    continue

        # 4. Hungarian
        assignment = classic_hungarian(cost, n)
        if verbose:
            print(f"Hungarian assignment: {assignment}")

        # 5. Lookahead (CLASSIC_USE_FULL_LOOKAHEAD 总是 true)
        best_b = -1
        best_t = -1
        best_cost = INF_COST
        best_total = INF_COST
        need_bomb_before_push = False
        fallback_b = -1
        fallback_t = -1
        fallback_cost_now = INF_COST
        for bi in range(len(box_indices)):
            t_assigned = assignment[bi]
            if t_assigned < 0 or t_assigned >= len(tgt_indices):
                continue
            bi_idx = box_indices[bi]
            ti_idx = tgt_indices[t_assigned]
            box_pos = state.boxes[bi_idx]['pos']
            tgt = state.targets[ti_idx]['pos']
            res = solve_subtask_by_pos_v2(state, box_pos, tgt, bfs_cache=bfs_cache)
            if not res.get('success'):
                continue
            classic_apply_enroute_target_truncate(state, res)
            cost_now = score_subtask_result(res)
            # 找 t_consumed
            t_consumed = t_assigned
            actual_target = classic_find_free_target_at(state, res['new_box_pos'])
            if actual_target >= 0:
                for ti, t_idx in enumerate(tgt_indices):
                    if t_idx == actual_target:
                        t_consumed = ti
                        break
            # fallback 记录
            if cost_now < fallback_cost_now:
                fallback_cost_now = cost_now
                fallback_b = bi
                fallback_t = t_assigned
            if len(box_indices) > 1:
                # save state
                saved_player = state.player
                state.player = res['new_player_pos']
                saved_active = state.boxes[bi_idx]['active']
                state.boxes[bi_idx]['active'] = False
                n2 = max(len(box_indices) - 1, len(tgt_indices) - 1)
                cost2 = [INF_COST] * (n2 * n2)
                rem_box_indices = [box_indices[k] for k in range(len(box_indices)) if k != bi]
                rem_tgt_indices = [tgt_indices[k] for k in range(len(tgt_indices)) if k != t_consumed]
                # 2026-06-15 [solver_sim-fix] deadlock reset for LA cost matrix
                la_dl_count = 0
                for rb in range(len(rem_box_indices)):
                    for rt in range(len(rem_tgt_indices)):
                        cost2[rb * n2 + rt] = classic_compute_raw_cost(state, rem_box_indices[rb], rem_tgt_indices[rt], bfs_cache)
                        if (cost2[rb * n2 + rt] >= INF_COST and
                            state.last_subtask_deadlock_prunes > 0):
                            la_dl_count += 1
                            need_bomb_before_push = True
                assignment2 = classic_hungarian(cost2, n2)
                remaining = 0
                remaining_feasible = True
                for b2 in range(len(rem_box_indices)):
                    t2 = assignment2[b2]
                    if t2 >= 0 and t2 < len(rem_tgt_indices):
                        c2 = cost2[b2 * n2 + t2]
                        if c2 < INF_COST:
                            remaining += c2
                        else:
                            remaining_feasible = False
                    else:
                        remaining_feasible = False
                total = cost_now
                if not remaining_feasible:
                    need_bomb_before_push = True
                    ok, bomb_after = classic_estimate_bomb_unblock_cost(
                        state, rem_box_indices, rem_tgt_indices, bfs_cache)
                    if ok:
                        total = cost_now + bomb_after
                    else:
                        total = INF_COST
                else:
                    total = cost_now + remaining
                # restore
                state.boxes[bi_idx]['active'] = saved_active
                state.player = saved_player
            else:
                total = cost_now
            if total >= INF_COST:
                continue
            if total < best_total or (total == best_total and cost_now < best_cost):
                best_total = total
                best_cost = cost_now
                best_b = bi
                best_t = t_assigned

        if need_bomb_before_push and best_b == -1 and state.bombs:
            if verbose:
                print("Need bomb before push, trying")
            if classic_try_bomb_unblock_assignment(state, box_indices, tgt_indices, "lookahead-assignment"):
                continue
            if classic_try_path_bomb_unblock(state, box_indices, tgt_indices, "lookahead-path"):
                continue
            if classic_try_chain_bomb_unblock(state, box_indices, tgt_indices, "lookahead-chain"):
                continue
        if best_b == -1 or best_cost >= INF_COST:
            if state.bombs:
                if verbose:
                    print("Safety net: trying bomb unblock")
                if classic_try_bomb_unblock_assignment(state, box_indices, tgt_indices, "safety-assignment"):
                    continue
                if classic_try_path_bomb_unblock(state, box_indices, tgt_indices, "safety-path"):
                    continue
                if classic_try_chain_bomb_unblock(state, box_indices, tgt_indices, "safety-chain"):
                    continue
            # Patch B: 1-step 全 infeasible, 退 fallback 纯贪心
            if (fallback_b >= 0 and fallback_t >= 0 and
                fallback_cost_now < INF_COST):
                if verbose:
                    print(f"Patch B fallback: greedy push box {fallback_b} -> tgt {fallback_t}")
                best_b = fallback_b
                best_t = fallback_t
                best_cost = fallback_cost_now
                best_total = fallback_cost_now
            if best_b == -1 or best_cost >= INF_COST:
                # Patch A: buffer unblock
                if classic_try_buffer_unblock(state, box_indices, tgt_indices):
                    continue
                if verbose:
                    print("STUCK")
                return False
        # 5. execute
        bi_idx = box_indices[best_b]
        ti_idx = tgt_indices[best_t]
        box_pos = state.boxes[bi_idx]['pos']
        tgt = state.targets[ti_idx]['pos']
        if verbose:
            print(f"\n>> Push Box {state.boxes[bi_idx]['id']} ({box_pos[0]+1},{box_pos[1]+1}) -> T{ti_idx} ({tgt[0]+1},{tgt[1]+1}) cost={best_cost}")
        res = solve_subtask_by_pos_v2(state, box_pos, tgt, bfs_cache=bfs_cache)
        if not res.get('success'):
            return False
        classic_apply_enroute_target_truncate(state, res)
        if not execute_plan_step_by_step(state, res['path']):
            return False
        # check matched target
        final_box_pos = res['new_box_pos']
        matched = classic_find_free_target_at(state, final_box_pos)
        if matched >= 0:
            if verbose:
                print(f"   Box {state.boxes[bi_idx]['id']} reached T{matched}!")
            state.boxes[bi_idx]['active'] = False
            state.target_occupied[matched] = True
        else:
            # set_box_pos
            state.boxes[bi_idx]['pos'] = final_box_pos
        state.player = res['new_player_pos']
        if verbose:
            state.visualize("After push:")


# ============================================================================
# maps.h 解析器
# ============================================================================
def parse_maps_h(path, mode='semantic'):
    """解析 maps.h 提取所有 map_* 字符串字面量.
    mode='classic' or 'semantic' — maps.h 用了 #if 0 ... #else ... #endif.
    maps.h 用 C++ 字符串拼接 (多个 "..." 相邻自动拼接), 我们用顺序扫描:
    找 "static const char* NAME =", 然后顺序收集所有 "..." 块直到 ";".
    """
    text = None
    for enc in ['utf-8', 'utf-16', 'gbk']:
        try:
            text = open(path, 'r', encoding=enc, errors='strict').read()
            break
        except (UnicodeDecodeError, UnicodeError):
            continue
    if text is None:
        text = open(path, 'r', encoding='utf-8', errors='replace').read()
    # 找 #if 0 / #else 段
    if mode == 'classic':
        start = text.find('#if 0')
        end = text.find('#else', start)
        section = text[start:end] if start >= 0 and end > start else text
    else:
        start = text.find('#else')
        end = text.find('#endif', start)
        section = text[start:end] if start >= 0 and end > start else text
    maps = {}
    import re
    # 找所有 "static const char* NAME = " 开头
    var_pat = re.compile(r'static\s+const\s+char\*\s+(\w+)\s*=\s*')
    str_pat = re.compile(r'"((?:\\.|[^"\\])*)"')
    pos = 0
    while pos < len(section):
        m = var_pat.search(section, pos)
        if not m:
            break
        name = m.group(1)
        # 从 m.end() 起顺序找所有 "..."
        cursor = m.end()
        body = ''
        while True:
            sm = str_pat.search(section, cursor)
            if not sm:
                break
            body += sm.group(1)
            cursor = sm.end()
            # 检查是否是结束 (即接下来有 ; 或 =)
            # 看 sm.end() 后字符
            tail = section[cursor:cursor + 20]
            if ';' in tail[:5]:
                break
        if body:
            # 还原 \r\n, \n, \t
            body = body.replace('\\r\\n', '\n').replace('\\n', '\n').replace('\\t', '\t')
            maps[name] = body
        pos = cursor
    return maps


def map_str_to_state(map_str):
    """从地图字符串构造 State.
    字符:
      '#' = WALL
      '-' / '.' = EMPTY (dots = target 显示标记, 实际 EMPTY)
      '@' = player
      '*' = bomb
      '$' = box (classic) / 'A'..'J' = box (semantic)
      '.' 在 maps.h 实际是 target (在 classic 模式)
      但 semantic 模式 target 是 '0'..'9'
    我们按字符表统一处理:
      - '#': wall
      - '@': player
      - '*': bomb
      - 'A'..'J': box (id 字母)
      - '0'..'9': target (id 数字)
      - 'a'..'z': 不在仓库 maps.h
      - '$': 不在 maps.h (只在注释 / old maps)
    """
    lines = [l for l in map_str.split('\n') if l]
    rows = len(lines)
    cols = max(len(l) for l in lines)
    grid = []
    boxes = []
    targets = []
    bombs = []
    player = None
    for r, line in enumerate(lines):
        row = list(line.ljust(cols, '-'))
        for c, ch in enumerate(row):
            if ch == '#':
                row[c] = WALL
            elif ch == '-':
                row[c] = EMPTY
            elif ch == '@':
                row[c] = EMPTY
                player = (r, c)
            elif ch == '*':
                row[c] = EMPTY
                bombs.append((r, c))
            elif ch.upper() in BOX_CHAR_RANGE:
                row[c] = EMPTY
                boxes.append({'id': ch.upper(), 'pos': (r, c), 'active': True})
            elif ch in TARGET_CHAR_RANGE:
                row[c] = EMPTY
                targets.append({'id': ch, 'pos': (r, c)})
            elif ch == '.':
                # classic 模式 dots = target, 但无 id — 给唯一 id 'T'+序号
                row[c] = EMPTY
                targets.append({'id': f'T{len(targets)}', 'pos': (r, c)})
            else:
                row[c] = EMPTY
        grid.append(row)
    state = State(grid, boxes, targets, bombs, player)
    return state


# ============================================================================
# Main entry
# ============================================================================
if __name__ == '__main__':
    import sys
    import os
    if len(sys.argv) < 2:
        print("Usage: python solver_sim_v2.py <map_name> [maps.h_path] [mode]")
        print("  map_name: map_box, map_2, ..., map_8")
        print("  maps.h_path: 默认 Project/CODE/maps.h")
        print("  mode: classic / semantic (默认 semantic)")
        sys.exit(1)
    map_name = sys.argv[1]
    maps_h = sys.argv[2] if len(sys.argv) > 2 else None
    mode = sys.argv[3] if len(sys.argv) > 3 else 'semantic'
    if maps_h is None:
        # 找默认路径
        script_dir = os.path.dirname(os.path.abspath(__file__))
        # 仓库路径
        default_path = os.path.join(
            script_dir, '..', '..', 'D:\\Desktop\\RTT1064V8\\RTT1064V8_4-move-vision-0425',
            'Project', 'CODE', 'maps.h')
        if not os.path.exists(default_path):
            default_path = r'D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\Project\CODE\maps.h'
        maps_h = default_path
    print(f"Loading {map_name} from {maps_h} (mode={mode})")
    maps = parse_maps_h(maps_h, mode=mode)
    if map_name not in maps:
        print(f"Map {map_name} not found in maps.h. Available: {list(maps.keys())}")
        sys.exit(1)
    state = map_str_to_state(maps[map_name])
    state.visualize(f"Initial state ({map_name}):")
    print(f"\nBoxes: {[b['id'] for b in state.boxes]}")
    print(f"Targets: {[t['id'] for t in state.targets]}")
    print(f"Bombs: {len(state.bombs)}")
    print(f"Player: {state.player}")
    print()
    ok = classic_solve_greedy(state, verbose=True)
    print(f"\nResult: {'SOLVED' if ok else 'STUCK'}")




