"""Debug specific (box, target) pair to see why pushes are rejected."""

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
            else:
                row.append(ch)
        grid.append(row)
    return grid, player, tuple(sorted(boxes)), tuple(sorted(targets))


def is_wall(grid, r, c):
    if r < 0 or r >= len(grid) or c < 0 or c >= len(grid[0]):
        return True
    return grid[r][c] == "#"


def neighbor4(r, c):
    return [(-1, 0), (1, 0), (0, -1), (0, 1)]


def bfs_reachable(grid, start, obstacles):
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


def debug_expand(grid, box, player, other):
    print(f"\n=== Debug box={box} player={player} other={other} ===")
    other_set = set(other)
    dist = bfs_reachable(grid, player, list(other_set) + [box])
    print(f"  Player dist table size: {len(dist)}")
    for di, (dr, dc) in enumerate(neighbor4(0, 0)):
        nb = (box[0] + dr, box[1] + dc)
        pp = (box[0] - dr, box[1] - dc)
        name = ["up", "down", "left", "right"][di]
        print(f"\n  Direction {name} (di={di}):")
        print(f"    next_box={nb}, push_pos={pp}")
        print(f"    next_box in bounds: {0 <= nb[0] < len(grid) and 0 <= nb[1] < len(grid[0])}")
        if 0 <= nb[0] < len(grid) and 0 <= nb[1] < len(grid[0]):
            print(f"    next_box is wall: {is_wall(grid, nb[0], nb[1])}")
        print(f"    push_pos in bounds: {0 <= pp[0] < len(grid) and 0 <= pp[1] < len(grid[0])}")
        if 0 <= pp[0] < len(grid) and 0 <= pp[1] < len(grid[0]):
            print(f"    push_pos is wall: {is_wall(grid, pp[0], pp[1])}")
        print(f"    next_box in other: {nb in other_set}")
        print(f"    push_pos in other: {pp in other_set}")
        print(f"    push_pos reachable from player: {pp in dist}")


def main():
    grid, player, boxes, targets = parse(MAP_STR)
    print(f"Player @ {player}")
    print(f"Boxes: {boxes}")
    print(f"Targets: {targets}")
    # Debug box (4, 7) -> target (3, 8) - the OLD that should have worked
    debug_expand(grid, (4, 7), player, [(5, 9), (6, 6), (6, 7)])


if __name__ == "__main__":
    main()
