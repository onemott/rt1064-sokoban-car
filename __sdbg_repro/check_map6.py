"""Visualize map_6 + check solvability with a simple BFS Sokoban solver.

This is a stand-alone diagnostic to verify the map is solvable and produce
a reference solution we can compare against the new A* best-g implementation.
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
            elif ch == "*":
                row.append("B")  # box on target
            elif ch == "+":
                player = (r, c)
                targets.append((r, c))
                row.append("-")
            else:
                row.append(ch)
        grid.append(row)
    return grid, player, frozenset(boxes), frozenset(targets)


def render(grid, player, boxes, targets):
    out = []
    for r, row in enumerate(grid):
        s = ""
        for c, ch in enumerate(row):
            if (r, c) == player:
                s += "@"
            elif (r, c) in boxes:
                s += "*" if (r, c) in targets else "$"
            elif (r, c) in targets:
                s += "."
            else:
                s += ch
        out.append(s)
    return "\n".join(out)


def is_wall(grid, r, c):
    if r < 0 or r >= len(grid) or c < 0 or c >= len(grid[0]):
        return True
    return grid[r][c] == "#"


def neighbors4(r, c):
    return [(-1, 0), (1, 0), (0, -1), (0, 1)]


def is_simple_deadlock(grid, box, other_boxes, targets):
    """A box is in a simple corner deadlock if it's against a wall in a corner
    not on a target."""
    if box in targets:
        return False
    r, c = box
    # Corner check: two perpendicular walls (no target)
    wall_up = is_wall(grid, r - 1, c)
    wall_down = is_wall(grid, r + 1, c)
    wall_left = is_wall(grid, r, c - 1)
    wall_right = is_wall(grid, r, c + 1)
    if (wall_up or wall_down) and (wall_left or wall_right):
        # One of the walls could actually be another box (that's also dead)
        # But that's a more complex deadlock we don't check
        return True
    return False


def solve(grid, start_player, start_boxes, targets, limit=200000):
    """Classic Sokoban BFS/A* with simple corner deadlock pruning."""
    R, C = len(grid), len(grid[0])
    targets_set = set(targets)

    # State: (boxes_tuple_sorted, player)
    # Heuristic: sum of manhattan to nearest target

    def heuristic(boxes, p):
        # Bipartite matching minimum - here use simple sum of nearest targets
        t_left = list(targets_set)
        b_left = list(boxes)
        # Greedy nearest
        total = 0
        used_t = [False] * len(t_left)
        for b in sorted(b_left):
            best = 10 ** 9
            best_i = -1
            for i, t in enumerate(t_left):
                if used_t[i]:
                    continue
                d = abs(b[0] - t[0]) + abs(b[1] - t[1])
                if d < best:
                    best = d
                    best_i = i
            if best_i >= 0:
                used_t[best_i] = True
                total += best
        # Player to nearest box
        if boxes:
            pmin = min(abs(p[0] - b[0]) + abs(p[1] - b[1]) for b in boxes)
            total += pmin
        return total

    initial = (tuple(sorted(start_boxes)), start_player)
    if all(b in targets_set for b in start_boxes):
        return [], 0

    counter = 0
    pq = [(heuristic(start_boxes, start_player), 0, counter, initial)]
    counter += 1
    g_score = {initial: 0}
    parent = {initial: (None, None, None)}  # (prev_state, action, box_pushed)

    while pq and counter < limit:
        f, g, _, state = heapq.heappop(pq)
        boxes_t, player = state
        boxes = frozenset(boxes_t)

        if boxes == targets_set:
            # Reconstruct path
            path = []
            cur = state
            while parent[cur][0] is not None:
                _, action, _ = parent[cur]
                path.append(action)
                cur = parent[cur][0]
            return list(reversed(path)), g

        if g > g_score.get(state, 10 ** 9):
            continue

        for dr, dc in neighbors4(0, 0):
            dr, dc = dr, dc
            np = (player[0] + dr, player[1] + dc)
            if is_wall(grid, np[0], np[1]):
                continue
            if np in boxes:
                # Try to push
                nb = (np[0] + dr, np[1] + dc)
                if is_wall(grid, nb[0], nb[1]) or nb in boxes:
                    continue
                if is_simple_deadlock(grid, nb, boxes - {np}, targets_set):
                    continue
                new_boxes = tuple(sorted((boxes - {np}) | {nb}))
                new_state = (new_boxes, np)
                action = ("push", dr, dc, nb)
            else:
                new_state = (boxes_t, np)
                action = ("move", dr, dc, np)
            ng = g + 1
            if ng < g_score.get(new_state, 10 ** 9):
                g_score[new_state] = ng
                parent[new_state] = (state, action, np)
                f = ng + heuristic(new_state[0], new_state[1])
                heapq.heappush(pq, (f, ng, counter, new_state))
                counter += 1

    return None, -1


def main():
    grid, player, boxes, targets = parse(MAP_STR)
    print("Map (initial):")
    print(render(grid, player, boxes, targets))
    print(f"\nPlayer @ {player}, boxes={sorted(boxes)}, targets={sorted(targets)}")
    print(f"Map size: {len(grid)}x{len(grid[0])}")

    path, length = solve(grid, player, boxes, targets)
    if path is None:
        print("UNSOLVABLE")
    else:
        print(f"\nSolved in {length} moves")
        # Replay
        cur_p = player
        cur_b = set(boxes)
        for i, action in enumerate(path):
            kind, dr, dc, pos = action
            np = (cur_p[0] + dr, cur_p[1] + dc)
            if kind == "push":
                nb = (np[0] + dr, np[1] + dc)
                cur_b.remove(np)
                cur_b.add(nb)
                cur_p = np
            else:
                cur_p = np
        # Verify
        assert cur_b == set(targets), f"Final boxes {cur_b} != targets {set(targets)}"
        print(f"Final state verified OK")
        # Print moves
        for i, a in enumerate(path):
            kind, dr, dc, pos = a
            dch = {( -1, 0): "^", (1, 0): "v", (0, -1): "<", (0, 1): ">"}[(dr, dc)]
            print(f"  {i+1:3d}: {kind:5s} {dch} box->{pos}")


if __name__ == "__main__":
    main()
