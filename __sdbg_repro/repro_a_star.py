"""Reimplement the new best-g A* in Python and see what happens on map_6.

Two modes:
  1. Old (visited bool, g = 1 + turn_penalty)
  2. New (best-g re-push, g = walk*1 + 3 + initial_walk_factor)

Compare to find the difference that breaks the solver.
"""

import heapq
from collections import deque

MAP_STR = (
    "################\n"
    "#-----####---###\n"
    "#-----#--#-#---#\n"
    "#-----#-.--##--#\n"
    "#-#----$.--###-#\n"
    "#--####-.$-#---#\n"
    "#--#--$$.###--@#\n"
    "#--#-----#-----#\n"
    "#--#######-----#\n"
    "#-------------##\n"
    "#--------------#\n"
    "################\n"
)


def parse(s):
    rows = s.split("\n")
    if rows[-1] == "":
        rows = rows[:-1]
    R = len(rows)
    C = max(len(r) for r in rows)
    grid = []
    player = None
    boxes = []
    targets = []
    for r, line in enumerate(rows):
        row = []
        for c in range(C):
            if c >= len(line):
                row.append("#")
                continue
            ch = line[c]
            if ch == "@":
                player = (r, c)
                row.append("-")
            elif ch == "$":
                boxes.append((r, c))
                row.append("-")
            elif ch == ".":
                targets.append((r, c))
                row.append("-")
            else:
                row.append(ch)
        grid.append(row)
    return grid, player, tuple(sorted(boxes)), tuple(sorted(targets))


def is_wall(grid, r, c):
    if r < 0 or r >= len(grid) or c < 0 or c >= len(grid[0]):
        return True
    return grid[r][c] == "#"


def is_corner_deadlock(grid, box, other_boxes, targets):
    if box in targets:
        return False
    r, c = box
    if (r, c) in other_boxes:
        return False
    wall_up = is_wall(grid, r - 1, c) or (r - 1, c) in other_boxes
    wall_down = is_wall(grid, r + 1, c) or (r + 1, c) in other_boxes
    wall_left = is_wall(grid, r, c - 1) or (r, c - 1) in other_boxes
    wall_right = is_wall(grid, r, c + 1) or (r, c + 1) in other_boxes
    if (wall_up or wall_down) and (wall_left or wall_right):
        return True
    return False


def neighbor4(r, c):
    return [(-1, 0), (1, 0), (0, -1), (0, 1)]


def bfs_reachable(grid, start, obstacles):
    """Return dist table from start, treating obstacles as walls."""
    R, C = len(grid), len(grid[0])
    ob_set = set(obstacles)
    dist = {}
    q = deque([(start, 0)])
    dist[start] = 0
    while q:
        (r, c), d = q.popleft()
        for dr, dc in neighbor4(0, 0):
            nr, nc = r + dr, c + dc
            if is_wall(grid, nr, nc):
                continue
            if (nr, nc) in ob_set:
                continue
            if (nr, nc) not in dist:
                dist[(nr, nc)] = d + 1
                q.append(((nr, nc), d + 1))
    return dist


def bfs_path_through(grid, start, end, obstacles):
    """BFS from start to end, treating obstacles as walls. Returns path or None."""
    if start == end:
        return [start]
    R, C = len(grid), len(grid[0])
    ob_set = set(obstacles)
    parent = {}
    q = deque([start])
    parent[start] = None
    while q:
        cur = q.popleft()
        if cur == end:
            path = [cur]
            while parent[path[-1]] is not None:
                path.append(parent[path[-1]])
            return list(reversed(path))
        for dr, dc in neighbor4(0, 0):
            nr, nc = cur[0] + dr, cur[1] + dc
            if is_wall(grid, nr, nc):
                continue
            if (nr, nc) in ob_set:
                continue
            if (nr, nc) not in parent:
                parent[(nr, nc)] = cur
                q.append((nr, nc))
    return None


# Heuristic: precomputed Manhattan
def compute_goal_dist(grid, target, boxes_ob):
    R, C = len(grid), len(grid[0])
    ob_set = set(boxes_ob)
    dist = {}
    q = deque([(target, 0)])
    dist[target] = 0
    while q:
        (r, c), d = q.popleft()
        for dr, dc in neighbor4(0, 0):
            nr, nc = r + dr, c + dc
            if is_wall(grid, nr, nc):
                continue
            if (nr, nc) in ob_set:
                continue
            if (nr, nc) not in dist:
                dist[(nr, nc)] = d + 1
                q.append(((nr, nc), d + 1))
    return dist


# --- Old A* with visited bool ---
def solve_subtask_OLD(grid, box, target, player, other_boxes, debug=False):
    R, C = len(grid), len(grid[0])
    other_set = set(other_boxes)

    def H(bp):
        return abs(bp[0] - target[0]) + abs(bp[1] - target[1])

    # BFS player reachability - uses CURRENT box position
    def player_reach(p, curr_box):
        return bfs_path_through(grid, p, pp, list(other_set) + [curr_box])

    visited = {}
    visited[(box, player)] = True
    iters = 0
    max_open = 0
    open_list = []
    counter = 0
    h0 = H(box)
    heapq.heappush(open_list, (h0, 0, h0, box, player, [-1]))
    while open_list:
        iters += 1
        if iters > 10000:
            break
        f, g, h, b, p, path = heapq.heappop(open_list)
        if iters == 1 and max_open == 0:
            max_open = 1
        if b == target:
            if debug:
                print(f"  OLD OK: iters={iters} max_open={max_open}")
            return path[1:] if path[0] == -1 else path
        # expand 4 dirs
        if iters <= 2:
            print(f"    Iter {iters}: b={b} p={p} (target={target})")
        for di, (dr, dc) in enumerate(neighbor4(0, 0)):
            nb = (b[0] + dr, b[1] + dc)
            pp = (b[0] - dr, b[1] - dc)
            if is_wall(grid, nb[0], nb[1]):
                if iters <= 2: print(f"      di={di}: next_box is wall, skip")
                continue
            if nb in other_set:
                if iters <= 2: print(f"      di={di}: next_box in other, skip")
                continue
            if pp in other_set:
                if iters <= 2: print(f"      di={di}: push_pos in other, skip")
                continue
            if is_wall(grid, pp[0], pp[1]):
                if iters <= 2: print(f"      di={di}: push_pos is wall, skip")
                continue
            # OLD: NO corner deadlock pruning
            p_path = player_reach(p, b)
            if p_path is None:
                continue
            last_dir = path[-1] if len(path) > 0 else -1
            turn_penalty = 1 if (last_dir >= 0 and last_dir != di) else 0
            new_g = g + 1 + turn_penalty
            # OLD: visited key is (new_box, new_player) - no direction
            key = (nb, pp)
            if key in visited:
                if iters <= 2: print(f"      di={di}: key {key} already visited, skip")
                continue
            visited[key] = True
            new_h = H(nb)
            heapq.heappush(open_list, (new_g + new_h, new_g, new_h, nb, pp, path + [di]))
            max_open = max(max_open, len(open_list))
            if iters <= 2: print(f"      di={di}: ADDED to open_list")
    if debug:
        print(f"  OLD FAIL: iters={iters} max_open={max_open}")
    return None


# --- New A* with best-g re-push ---
def solve_subtask_NEW(grid, box, target, player, other_boxes, debug=False):
    R, C = len(grid), len(grid[0])
    other_set = set(other_boxes)

    def H(bp):
        return abs(bp[0] - target[0]) + abs(bp[1] - target[1])

    # Precompute goal distance
    goal_dist = compute_goal_dist(grid, target, other_set)

    def GH(bp):
        if bp in goal_dist:
            return goal_dist[bp]
        return abs(bp[0] - target[0]) + abs(bp[1] - target[1])

    INF = 999999
    MOVE_STEP = 1
    PUSH_STEP = 3
    INITIAL_WALK_FACTOR = 1
    TURN_PENALTY = 1

    best_g = {}
    best_g[(box, player)] = 0

    iters = 0
    max_open = 0
    open_list = []
    counter = 0
    h0 = GH(box)
    heapq.heappush(open_list, (h0 * PUSH_STEP, 0, h0 * PUSH_STEP, box, player, -1, 0))
    while open_list:
        iters += 1
        if iters > 10000:
            break
        f, g, h, b, p, last_dir, push_turns = heapq.heappop(open_list)
        if b == target:
            if debug:
                print(f"  NEW OK: iters={iters} max_open={max_open}")
            return True
        # precompute player BFS from p, with obstacles = other_set + b
        dist_table = bfs_reachable(grid, p, list(other_set) + [b])
        # expand 4 dirs in mobility-sorted order
        for di, (dr, dc) in enumerate(neighbor4(0, 0)):
            nb = (b[0] + dr, b[1] + dc)
            pp = (b[0] - dr, b[1] - dc)
            if is_wall(grid, nb[0], nb[1]):
                continue
            if is_wall(grid, pp[0], pp[1]):
                continue
            if nb in other_set or pp in other_set:
                continue
            if is_corner_deadlock(grid, nb, other_set, (target,)):
                continue
            if pp not in dist_table:
                continue
            walk = dist_table[pp]
            step_cost = walk * MOVE_STEP + PUSH_STEP
            if last_dir < 0:
                step_cost += walk * INITIAL_WALK_FACTOR
            elif last_dir != di:
                step_cost += TURN_PENALTY
            new_g = g + step_cost
            key = (nb, pp)
            if new_g >= best_g.get(key, INF):
                continue
            best_g[key] = new_g
            new_h = GH(nb) * PUSH_STEP
            heapq.heappush(open_list, (new_g + new_h, new_g, new_h, nb, pp, di, push_turns + (1 if last_dir >= 0 and last_dir != di else 0)))
            max_open = max(max_open, len(open_list))
    if debug:
        print(f"  NEW FAIL: iters={iters} max_open={max_open}")
    return None


def main():
    grid, player, boxes, targets = parse(MAP_STR)
    print(f"Player @ {player}, boxes={boxes}, targets={targets}")
    print()
    print("Test each (box, target) pair:")
    for bi, b in enumerate(boxes):
        for ti, t in enumerate(targets):
            other = [x for x in boxes if x != b]
            print(f"\n=== Box {b} -> Target {t} (other={other}) ===")
            old = solve_subtask_OLD(grid, b, t, player, other, debug=True)
            new = solve_subtask_NEW(grid, b, t, player, other, debug=True)
            print(f"  OLD: {'OK' if old else 'FAIL'}, NEW: {'OK' if new else 'FAIL'}")


if __name__ == "__main__":
    main()
