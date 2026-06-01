"""Simulate the patched classic_solve_greedy with buffer unblock on map_6.

Mirrors the C++ flow:
  1. Build cost matrix (run A* for every box->target)
  2. If any box is fully INF (stuck) and no bombs, fall through to Hungarian
  3. After Hungarian + greedy lookahead fails (no feasible candidate),
     try buffer move:
       - find stuck box
       - find a box blocking its neighbors
       - push blocker to a non-target non-deadend cell
       - rebuild cost matrix and try again
"""

from collections import deque
import heapq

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

INF = 10 ** 9


def parse(s):
    rows = s.split("\n")
    if rows[-1] == "":
        rows = rows[:-1]
    R = len(rows)
    C = max(len(r) for r in rows)
    grid, player, boxes, targets = [], None, [], []
    for r, line in enumerate(rows):
        row = []
        for c in range(C):
            if c >= len(line):
                row.append("#")
                continue
            ch = line[c]
            if ch == "@":
                player = (r, c); row.append("-")
            elif ch == "$":
                boxes.append((r, c)); row.append("-")
            elif ch == ".":
                targets.append((r, c)); row.append("-")
            else:
                row.append(ch)
        grid.append(row)
    return grid, player, tuple(boxes), tuple(targets)


def is_wall(grid, r, c):
    if r < 0 or r >= len(grid) or c < 0 or c >= len(grid[0]):
        return True
    return grid[r][c] == "#"


def is_occupied(grid, boxes, p):
    if is_wall(grid, p[0], p[1]):
        return True
    return p in set(boxes)


def is_dead_end(grid, p, targets_set):
    if p in targets_set:
        return False
    if (is_wall(grid, p[0]-1, p[1]) + is_wall(grid, p[0]+1, p[1]) +
        is_wall(grid, p[0], p[1]-1) + is_wall(grid, p[0], p[1]+1)) >= 2:
        for (dr, dc1), (dr2, dc2) in [((-1,0),(0,-1)), ((-1,0),(0,1)),
                                        ((1,0),(0,-1)), ((1,0),(0,1))]:
            if is_wall(grid, p[0]+dr, p[1]+dc1) and is_wall(grid, p[0]+dr2, p[1]+dc2):
                return True
    return False


def bfs_dist(grid, start, obstacles):
    if any(is_wall(grid, *p) for p in obstacles):
        pass
    ob = set(obstacles)
    dist = {start: 0}
    q = deque([start])
    while q:
        u = q.popleft()
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            v = (u[0]+dr, u[1]+dc)
            if is_wall(grid, *v) or v in ob or v in dist:
                continue
            dist[v] = dist[u] + 1
            q.append(v)
    return dist


def astar_subtask(grid, box_pos, target, player, others):
    """Best-g A* mirror of new C++ (walk*1 + push*3 + initial_walk_factor*walk)."""
    others_set = set(others)
    if box_pos == target:
        return [], player, 0
    # Precompute goal distance
    goal_dist = bfs_dist(grid, target, others_set)
    def H(bp): return goal_dist.get(bp, abs(bp[0]-target[0])+abs(bp[1]-target[1]))
    INF_LOCAL = INF
    PUSH_STEP, MOVE_STEP, INIT_FACTOR, TURN = 3, 1, 1, 1
    best_g = {(box_pos, player): 0}
    pq = [(H(box_pos) * PUSH_STEP, 0, H(box_pos) * PUSH_STEP, box_pos, player, -1)]
    counter = 0
    iters = 0
    while pq:
        iters += 1
        if iters > 5000:
            return None
        f, g, h, b, p, last_dir = heapq.heappop(pq)
        if b == target:
            # Reconstruct simple path (not full, just for replay info)
            return g, p, iters
        d_player = bfs_dist(grid, p, list(others_set) + [b])
        for di, (dr, dc) in enumerate([(-1,0),(1,0),(0,-1),(0,1)]):
            nb = (b[0]+dr, b[1]+dc)
            pp = (b[0]-dr, b[1]-dc)
            if is_wall(grid, *nb) or is_wall(grid, *pp): continue
            if nb in others_set or pp in others_set: continue
            if pp not in d_player: continue
            walk = d_player[pp]
            sc = walk * MOVE_STEP + PUSH_STEP
            if last_dir < 0: sc += walk * INIT_FACTOR
            elif last_dir != di: sc += TURN
            ng = g + sc
            if ng >= best_g.get((nb, pp), INF_LOCAL): continue
            best_g[(nb, pp)] = ng
            heapq.heappush(pq, (ng + H(nb) * PUSH_STEP, ng, H(nb) * PUSH_STEP, nb, pp, di))
            counter += 1
    return None


def cost_to_str(c):
    return "INF" if c >= INF else str(c)


def solve_classic_with_buffer(grid, init_player, init_boxes, targets):
    """Simulate classic_solve_greedy + classic_try_buffer_unblock."""
    targets_set = set(targets)
    player = init_player
    boxes = list(init_boxes)
    boxes_set = set(boxes)
    path_log = []
    last_buffer = (None, None)
    target_used = set()
    steps = 0

    while True:
        steps += 1
        if steps > 200:
            return ("FAIL_INF_LOOP", path_log)
        active = [b for b in boxes if b not in target_used]
        if not active:
            return ("OK", path_log)

        # 1) Build cost matrix
        n = len(active)
        targets_active = [t for t in targets if t not in target_used]
        m = len(targets_active)
        cost = [[INF] * m for _ in range(n)]
        for i, b in enumerate(active):
            for j, t in enumerate(targets_active):
                others = [x for x in active if x != b]
                r = astar_subtask(grid, b, t, player, others)
                if r is not None:
                    g_val = r[0] if isinstance(r, tuple) else INF
                    cost[i][j] = g_val
        print(f"  Cost matrix ({n}x{m}):")
        for i, b in enumerate(active):
            row = "    [" + ", ".join(f"{cost[i][j]:>4}" for j in range(m)) + "]"
            print(f"    box@{b}: {row}")

        # 2) Greedy: find cheapest feasible push
        best = None
        for i, b in enumerate(active):
            for j, t in enumerate(targets_active):
                if cost[i][j] >= INF: continue
                # Simulate: would the remaining still be feasible?
                # For simplicity, just pick the cheapest cost (greedy mode)
                if best is None or cost[i][j] < best[2]:
                    best = (i, j, cost[i][j], b, t)
        if best is not None:
            i, j, c, b, t = best
            print(f"  Greedy push: box@{b} -> tgt@{t} (cost={c})")
            # Simulate push: just set box to target
            boxes.remove(b)
            boxes.append(t)
            target_used.add(t)
            path_log.append(("PUSH", b, t, c))
            # Re-find player via A* (cheap approx)
            others = [x for x in boxes if x != t]
            r = astar_subtask(grid, b, t, player, others)
            if r is not None and isinstance(r, tuple):
                player = r[1]
            continue

        # 3) Buffer unblock fallback
        print("  Greedy exhausted, trying buffer unblock...")
        stuck_box = None
        for i, b in enumerate(active):
            all_inf = all(cost[i][j] >= INF for j in range(m))
            if all_inf:
                stuck_box = b
                break
        if stuck_box is None:
            return ("FAIL_NO_CAND", path_log)

        # Find blocker on stuck_box's neighbor
        moved = False
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nb_pos = (stuck_box[0]+dr, stuck_box[1]+dc)
            if is_wall(grid, *nb_pos): continue
            blocker = None
            for b2 in active:
                if b2 == nb_pos:
                    blocker = b2
                    break
            if blocker is None: continue
            if last_buffer == (blocker, blocker): continue
            # Find buffer_pos for blocker
            best_buf = None
            best_dist = 9999
            for dr2, dc2 in [(-1,0),(1,0),(0,-1),(0,1)]:
                cand = (blocker[0]+dr2, blocker[1]+dc2)
                if is_wall(grid, *cand): continue
                if cand == blocker: continue
                if is_occupied(grid, boxes, cand): continue
                if is_dead_end(grid, cand, targets_set): continue
                dist = abs(cand[0]-nb_pos[0]) + abs(cand[1]-nb_pos[1])
                if dist < best_dist:
                    best_dist = dist
                    best_buf = cand
            if best_buf is None: continue
            # Verify A* can push
            others = [x for x in active if x != blocker]
            r = astar_subtask(grid, blocker, best_buf, player, others)
            if r is None: continue
            print(f"  BUFFER: pushing blocker@{blocker} -> buffer@{best_buf} to free stuck@{stuck_box}")
            boxes.remove(blocker)
            boxes.append(best_buf)
            if isinstance(r, tuple):
                player = r[1]
            last_buffer = (blocker, best_buf)
            path_log.append(("BUFFER", blocker, best_buf))
            moved = True
            break
        if not moved:
            return ("FAIL_BUFFER_EXHAUSTED", path_log)


def main():
    grid, player, boxes, targets = parse(MAP_STR)
    print(f"Player @ {player}, boxes={boxes}, targets={targets}")
    print()
    result, log = solve_classic_with_buffer(grid, player, list(boxes), targets)
    print(f"\nResult: {result}")
    print(f"Log ({len(log)} actions):")
    for entry in log:
        print(f"  {entry}")


if __name__ == "__main__":
    main()
