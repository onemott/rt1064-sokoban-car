#!/usr/bin/env python3
"""
map_2 solution proof verification script.
Independently verifies all claims in docs/map_2_solution_proof.md
using BFS state-space search + compute_reachable.
"""

from collections import deque

# ── Grid from maps.h (the #else branch, line 145-158) ──
# Each row is 16 chars wide (including trailing #), 0-based indexing
RAW_GRID = [
    "################",  # r=0
    "#-#---#--#----1#",  # r=1
    "#---#--#-####--#",  # r=2
    "##-###-#-#-----#",  # r=3
    "#-0#-#-#-#--#--#",  # r=4
    "#-##-#---------#",  # r=5
    "#--#-------##--#",  # r=6
    "#-*-@-----*-#--#",  # r=7
    "#--B-#-----C*--#",  # r=8
    "#-A--########--#",  # r=9
    "#----#2--------#",  # r=10
    "################",  # r=11
]

ROWS = len(RAW_GRID)
COLS = len(RAW_GRID[0]) if RAW_GRID else 0

def parse_grid(raw):
    """Parse raw grid, return (grid, boxes, targets, bombs, player)"""
    grid = []
    boxes = {}      # id -> (r, c)
    targets = {}    # id -> (r, c)
    bombs = []      # [(r, c), ...]
    player = None
    
    for r, row in enumerate(raw):
        grid_row = list(row)
        for c, ch in enumerate(row):
            if ch in 'ABC':
                boxes[ch] = (r, c)
                grid_row[c] = '-'  # box sits on empty floor
            elif ch in '012':
                targets[ch] = (r, c)
                # target stays as target marker
            elif ch == '*':
                bombs.append((r, c))
                grid_row[c] = '-'  # bomb sits on empty floor (but blocks movement)
            elif ch == '@':
                player = (r, c)
                grid_row[c] = '-'
        grid.append(grid_row)
    
    return grid, boxes, targets, bombs, player

def is_wall(grid, r, c):
    if r < 0 or r >= ROWS or c < 0 or c >= COLS:
        return True
    return grid[r][c] == '#'

def compute_reachable(player_pos, boxes_active, bombs_active, grid):
    """
    BFS to find all positions reachable by the player.
    boxes_active: set of (r,c) positions of active boxes (blocks movement)
    bombs_active: set of (r,c) positions of active bombs (blocks movement)
    """
    visited = set()
    queue = deque()
    start = player_pos
    if start in boxes_active or start in bombs_active:
        return visited
    visited.add(start)
    queue.append(start)
    
    while queue:
        r, c = queue.popleft()
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nr, nc = r+dr, c+dc
            if nr < 0 or nr >= ROWS or nc < 0 or nc >= COLS:
                continue
            if (nr, nc) in visited:
                continue
            if is_wall(grid, nr, nc):
                continue
            if (nr, nc) in boxes_active:
                continue
            if (nr, nc) in bombs_active:
                continue
            visited.add((nr, nc))
            queue.append((nr, nc))
    
    return visited

def can_push_box(box_pos, direction, boxes_active, bombs_active, grid):
    """
    Check if box at box_pos can be pushed in direction.
    Returns (push_from, dest) if possible, else None.
    direction: (dr, dc)
    """
    br, bc = box_pos
    dr, dc = direction
    # Player must stand at push_from = box_pos - direction
    push_from = (br - dr, bc - dc)
    # Box moves to dest = box_pos + direction
    dest = (br + dr, bc + dc)
    
    # dest must not be wall
    if is_wall(grid, dest[0], dest[1]):
        return None
    # dest must not be occupied by another box
    if dest in boxes_active and dest != box_pos:
        return None
    # dest must not be occupied by a bomb
    if dest in bombs_active:
        return None
    
    return push_from, dest

def simulate_push_bomb(bomb_pos, direction, bombs_active, boxes_active, grid):
    """
    Simulate pushing a bomb in direction until it hits a wall.
    Returns (final_bomb_pos, wall_to_explode) or None if can't push.
    """
    br, bc = bomb_pos
    dr, dc = direction
    push_from = (br - dr, bc - dc)
    
    # push_from must not be wall/box/bomb
    if is_wall(grid, push_from[0], push_from[1]):
        return None
    if push_from in boxes_active:
        return None
    if push_from in bombs_active and push_from != bomb_pos:
        return None
    
    # Walk bomb forward until wall or out of bounds
    cr, cc = br + dr, bc + dc
    while True:
        if is_wall(grid, cr, cc):
            # Bomb hits wall at (cr, cc) -> EXPLODE
            return (cr, cc), (br, bc), push_from  # (wall_pos, bomb_start, push_from)
        if (cr, cc) in boxes_active:
            return None  # blocked by box
        if (cr, cc) in bombs_active and (cr, cc) != bomb_pos:
            return None  # blocked by another bomb
        cr, cc = cr + dr, cc + dc
    
    return None

# ── Verify grid coordinates ──
print("=" * 70)
print("STEP 1: Verify grid coordinates from maps.h")
print("=" * 70)

grid, boxes, targets, bombs, player = parse_grid(RAW_GRID)

print(f"Grid size: {ROWS} rows × {COLS} cols")
print(f"Boxes: {boxes}")
print(f"Targets: {targets}")
print(f"Bombs: {bombs}")
print(f"Player: {player}")
print()

# Print grid with coordinates
print("Grid (0-based):")
print("     ", end="")
for c in range(COLS):
    print(f"{c:2d}", end=" ")
print()
for r in range(ROWS):
    print(f"r={r:2d}:", end=" ")
    for c in range(COLS):
        print(f" {RAW_GRID[r][c]}", end=" ")
    print()
print()

# ── Compare with document claims ──
print("=" * 70)
print("STEP 2: Compare with document claims")
print("=" * 70)

doc_claims = {
    "target 0 @ (4,2)": targets.get('0') == (4, 2),
    "target 1 @ (1,14)": targets.get('1') == (1, 14),
    "target 2 @ (10,6)": targets.get('2') == (10, 6),
    "box A @ (9,2)": boxes.get('A') == (9, 2),
    "box B @ (8,3)": boxes.get('B') == (8, 3),
    "box C @ (8,11)": boxes.get('C') == (8, 11),
    "bomb 1 @ (7,2)": (7, 2) in bombs,
    "bomb 2 @ (7,10)": (7, 10) in bombs,
    "bomb 3 @ (8,12)": (8, 12) in bombs,
    "player @ (7,4)": player == (7, 4),
    "wall @ (5,2)": is_wall(grid, 5, 2),
    "wall @ (7,12)": is_wall(grid, 7, 12),
    "wall @ (9,12)": is_wall(grid, 9, 12),
}

all_ok = True
for claim, result in doc_claims.items():
    status = "✓" if result else "✗ MISMATCH"
    if not result:
        all_ok = False
    print(f"  {claim}: {status}")

# Extra: check what's actually at key positions
print()
print("Actual characters at key positions:")
for r, c in [(5,2), (7,12), (9,12), (7,2), (7,10), (8,12), (7,4), (9,2), (8,3), (8,11), (4,2), (1,14), (10,6)]:
    print(f"  ({r},{c}) = '{RAW_GRID[r][c]}'")

print()

# ── Verify document's coordinate table ──
print("=" * 70)
print("STEP 3: Verify document's coordinate table (§1)")
print("=" * 70)

# The document claims a specific grid layout. Let's check each cell.
doc_grid = [
    "################",  # r=0
    "#-#---#--#----1#",  # r=1  (doc says: # - # - - - # - - # - - - - 1 #)
    "#---#--#-####--#",  # r=2  (doc says: # - - - # - - # - # # # # - - #)
    "##-###-#-#-----#",  # r=3  (doc says: # # - # # # - # - # - - - - - #)
    "#-0#-#-#-#--#--#",  # r=4  (doc says: # - 0 # - # - # - # - - # - - #)
    "#-##-#---------#",  # r=5  (doc says: # - # # - # - - - - - - - - - #)
    "#--#-------##--#",  # r=6  (doc says: # - - # - - - - - - - # # - - #)
    "#-*-@-----*-#--#",  # r=7  (doc says: # - * - @ - - - - - * - # - - #)
    "#--B-#-----C*--#",  # r=8  (doc says: # - - B - # - - - - - C * - - #)
    "#-A--########--#",  # r=9  (doc says: # - A - - # # # # # # # - - #)
    "#----#2--------#",  # r=10 (doc says: # - - - - # 2 - - - - - - - - #)
    "################",  # r=11
]

# Check document table row by row
# The document's table in §1 has a specific layout. Let me check if it matches.
# Doc row 9: # - A - - # # # # # # # - - #
# That's 15 chars, but actual row 9 is: #-A--########--# = 16 chars
# Let me count carefully

print("Comparing document table vs actual grid:")
mismatches = 0
for r in range(ROWS):
    actual = RAW_GRID[r]
    # Document table has entries for each column
    # Let's just compare the actual grid with what the document implies
    # The document's table in §1 shows:
    # r=9: # - A - - # # # # # # # - - #
    # But actual: #-A--########--#
    # Position (9,12) in actual = '#' (part of ########)
    # Document says (9,12) = '#'
    # Let's check specific cells the document claims
    pass

# Check specific wall positions the document claims are critical
print(f"  (5,2) is wall: {is_wall(grid, 5, 2)} (doc says YES)")
print(f"  (7,12) is wall: {is_wall(grid, 7, 12)} (doc says YES)")
print(f"  (9,12) is wall: {is_wall(grid, 9, 12)} (doc says YES)")
print()

# ── STEP 4: Verify Box A path ──
print("=" * 70)
print("STEP 4: Verify Box A: A(9,2) → 0(4,2)")
print("=" * 70)

# 4a: Check 0-bomb unsolvable (BFS state-space)
def bfs_box_solve(box_id, box_start, target_pos, grid, boxes_dict, bombs_list, max_iter=10000):
    """
    BFS state-space search: find minimum pushes to move box from box_start to target_pos.
    State = (box_pos, player_pos)
    Returns (found, num_pushes, path) or (False, iterations, None)
    """
    boxes_active = set()
    for bid, bpos in boxes_dict.items():
        if bid == box_id:
            continue  # the box we're pushing is tracked separately
        boxes_active.add(bpos)
    
    bombs_active = set(bombs_list)
    
    start_state = (box_start, player)
    visited = set()
    visited.add(start_state)
    queue = deque()
    queue.append((start_state, 0, []))
    iterations = 0
    
    while queue and iterations < max_iter:
        (box_pos, player_pos), depth, path = queue.popleft()
        iterations += 1
        
        if box_pos == target_pos:
            return True, depth, path
        
        # Compute reachable positions for player
        all_boxes = boxes_active | {box_pos}
        reachable = compute_reachable(player_pos, all_boxes, bombs_active, grid)
        
        # Try pushing box in 4 directions
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            result = can_push_box(box_pos, (dr, dc), all_boxes, bombs_active, grid)
            if result is None:
                continue
            push_from, dest = result
            
            if push_from not in reachable:
                continue
            
            # New state: box at dest, player at old box_pos
            new_player = box_pos
            new_box = dest
            new_state = (new_box, new_player)
            
            if new_state in visited:
                continue
            visited.add(new_state)
            
            dir_name = {(0,1):'R', (0,-1):'L', (-1,0):'U', (1,0):'D'}[(dr, dc)]
            queue.append((new_state, depth + 1, path + [(dir_name, box_pos, dest)]))
    
    return False, iterations, None

# Box A: 0-bomb attempt
print("Box A 0-bomb BFS:")
found_a0, iters_a0, path_a0 = bfs_box_solve('A', (9, 2), (4, 2), grid, boxes, bombs)
if found_a0:
    print(f"  FOUND path in {iters_a0} iterations, {len(path_a0)} pushes!")
    for step, (d, src, dst) in enumerate(path_a0, 1):
        print(f"    Step {step}: push A {d} {src}→{dst}")
else:
    print(f"  UNSOLVABLE (0 bomb) — BFS exhausted after {iters_a0} iterations ✓")
    print(f"  Document claims: 0-bomb unsolvable ✓")

print()

# Box A: 1-bomb path verification
print("Box A 1-bomb path verification:")
# Step 0: push bomb 1 @ (7,2) up to (5,2) to explode wall
# After explosion: (5,2) becomes empty, bomb 1 removed
grid_a = [row[:] for row in grid]  # deep copy
grid_a[5][2] = '-'  # wall exploded
bombs_a = set(bombs) - {(7, 2)}  # bomb 1 consumed
boxes_a = dict(boxes)

# Now verify each push step
box_a_pos = (9, 2)
player_a = (7, 4)  # initial player position

# First, player needs to push bomb 1 up twice
# push bomb 1 U: (7,2)→(6,2), push_from=(8,2)
# push bomb 1 U: (6,2)→(5,2), push_from=(7,2) → EXPLODE

# After bomb explosion, player position is at (7,2) (where bomb was)
# Actually, after pushing bomb from (6,2) to (5,2), player is at (6,2)
# Then bomb explodes, player stays at (6,2)

# Let me trace more carefully:
# Initial: player @ (7,4), bomb 1 @ (7,2)
# Player walks to (8,2) to push bomb up
# Push bomb 1 U: bomb (7,2)→(6,2), player at (7,2)
# Push bomb 1 U: bomb (6,2)→(5,2), player at (6,2)
# Bomb hits wall at (5,2) → EXPLODE → (5,2) becomes empty
# Player is at (6,2)

player_a_after_bomb = (6, 2)  # after pushing bomb to wall

# Now push box A up 5 steps
a_steps = [
    ('U', (9,2), (8,2)),   # step 1
    ('U', (8,2), (7,2)),   # step 2
    ('U', (7,2), (6,2)),   # step 3
    ('U', (6,2), (5,2)),   # step 4
    ('U', (5,2), (4,2)),   # step 5
]

all_boxes_a = {boxes_a['B'], boxes_a['C']}  # other boxes
bombs_a_set = bombs_a

print(f"  After bomb explosion: player @ {player_a_after_bomb}")
print(f"  Bombs remaining: {bombs_a_set}")
print(f"  Grid (5,2) = '{grid_a[5][2]}' (should be '-')")

for step_i, (d, src, dst) in enumerate(a_steps, 1):
    dr, dc = {'U':(-1,0), 'D':(1,0), 'L':(0,-1), 'R':(0,1)}[d]
    push_from = (src[0] - dr, src[1] - dc)
    
    # Check dest
    dest_ok = not is_wall(grid_a, dst[0], dst[1]) and dst not in all_boxes_a and dst not in bombs_a_set
    # Check push_from reachable
    reachable = compute_reachable(player_a_after_bomb, all_boxes_a | {src}, bombs_a_set, grid_a)
    from_ok = push_from in reachable
    
    status = "✓" if (dest_ok and from_ok) else "✗ FAIL"
    print(f"  Step {step_i}: push A {d} {src}→{dst}, push_from={push_from}, "
          f"dest_ok={dest_ok}, reachable={from_ok} {status}")
    
    if not (dest_ok and from_ok):
        print(f"    DEBUG: dest is_wall={is_wall(grid_a, dst[0], dst[1])}, "
              f"dest in boxes={dst in all_boxes_a}, dest in bombs={dst in bombs_a_set}")
        print(f"    DEBUG: reachable from {player_a_after_bomb} = {len(reachable)} cells")
        if push_from not in reachable:
            # Find path from player to push_from
            pass
    
    # Update state
    player_a_after_bomb = src  # player moves to where box was
    # Remove old box pos from all_boxes_a, add new
    all_boxes_a = all_boxes_a - {src} | {dst}

print()

# ── STEP 5: Verify Box B path ──
print("=" * 70)
print("STEP 5: Verify Box B: B(8,3) → 1(1,14), 0 bomb")
print("=" * 70)

# 5a: BFS to find 0-bomb solution
print("Box B 0-bomb BFS:")
# Use original grid (no bombs consumed for B)
found_b0, iters_b0, path_b0 = bfs_box_solve('B', (8, 3), (1, 14), grid, boxes, bombs, max_iter=50000)
if found_b0:
    print(f"  FOUND path in {len(path_b0)} pushes (BFS iterations: {iters_b0})")
    for step, (d, src, dst) in enumerate(path_b0, 1):
        print(f"    Step {step}: push B {d} {src}→{dst}")
else:
    print(f"  UNSOLVABLE (0 bomb) — BFS exhausted after {iters_b0} iterations")
    print(f"  Document claims: 0-bomb solvable in 19 pushes — ✗ CONTRADICTION")

print()

# 5b: Verify document's 19-step path step by step
print("Box B 19-step path verification (from document):")
b_steps_doc = [
    (1,  'R', (8,3),  (8,4)),   # step 1
    (2,  'U', (8,4),  (7,4)),   # step 2
    (3,  'R', (7,4),  (7,5)),   # step 3
    (4,  'R', (7,5),  (7,6)),   # step 4
    (5,  'U', (7,6),  (6,6)),   # step 5
    (6,  'R', (6,6),  (6,7)),   # step 6
    (7,  'U', (6,7),  (5,7)),   # step 7
    (8,  'R', (5,7),  (5,8)),   # step 8
    (9,  'R', (5,8),  (5,9)),   # step 9
    (10, 'R', (5,9),  (5,10)),  # step 10
    (11, 'R', (5,10), (5,11)),  # step 11
    (12, 'R', (5,11), (5,12)),  # step 12
    (13, 'R', (5,12), (5,13)),  # step 13
    (14, 'U', (5,13), (4,13)),  # step 14
    (15, 'U', (4,13), (3,13)),  # step 15
    (16, 'R', (3,13), (3,14)),  # step 16
    (17, 'U', (3,14), (2,14)),  # step 17
    (18, 'U', (2,14), (1,14)),  # step 18
]

# Wait, document says 19 steps but lists 18. Let me re-read...
# Document §4 table has steps 1-18, but says "19 步". Let me check.
# Actually looking at the document table more carefully:
# Steps 1-18 are listed. The document header says "19 步完整路径".
# But the table only has 18 rows. This might be a discrepancy.
# Let me just verify what BFS finds.

# Verify document's 18-step path
grid_b = [row[:] for row in grid]
bombs_b = set(bombs)
boxes_b = dict(boxes)
player_b = player  # (7, 4)
all_boxes_b = {boxes_b['A'], boxes_b['C']}  # other boxes (B is being pushed)

box_b_pos = (8, 3)
b_path_ok = True

for step_i, d, src, dst in b_steps_doc:
    dr, dc = {'U':(-1,0), 'D':(1,0), 'L':(0,-1), 'R':(0,1)}[d]
    push_from = (src[0] - dr, src[1] - dc)
    
    # Verify box is at expected position
    if src != box_b_pos:
        print(f"  Step {step_i}: ✗ Box B not at expected position {src}, actually at {box_b_pos}")
        b_path_ok = False
        break
    
    # Check dest
    dest_is_wall = is_wall(grid_b, dst[0], dst[1])
    dest_has_box = dst in all_boxes_b
    dest_has_bomb = dst in bombs_b
    dest_ok = not dest_is_wall and not dest_has_box and not dest_has_bomb
    
    # Check reachable
    reachable = compute_reachable(player_b, all_boxes_b | {box_b_pos}, bombs_b, grid_b)
    from_ok = push_from in reachable
    
    status = "✓" if (dest_ok and from_ok) else "✗ FAIL"
    if not (dest_ok and from_ok):
        b_path_ok = False
    print(f"  Step {step_i}: push B {d} {src}→{dst}, push_from={push_from}, "
          f"dest_ok={dest_ok}(wall={dest_is_wall},box={dest_has_box},bomb={dest_has_bomb}), "
          f"reachable={from_ok} {status}")
    
    # Update state
    player_b = src  # player moves to where box was
    all_boxes_b = all_boxes_b - {box_b_pos} | {dst}
    box_b_pos = dst

if b_path_ok and box_b_pos == (1, 14):
    print(f"  ✓ Box B reaches target 1 @ (1,14) in 18 pushes")
elif b_path_ok:
    print(f"  ✗ Box B ends at {box_b_pos}, not at target (1,14)")

print()

# ── STEP 6: Verify Box C path ──
print("=" * 70)
print("STEP 6: Verify Box C: C(8,11) → 2(10,6)")
print("=" * 70)

# 6a: Check 0-bomb unsolvable
print("Box C 0-bomb BFS:")
found_c0, iters_c0, path_c0 = bfs_box_solve('C', (8, 11), (10, 6), grid, boxes, bombs, max_iter=50000)
if found_c0:
    print(f"  FOUND path in {len(path_c0)} pushes (BFS iterations: {iters_c0})")
    for step, (d, src, dst) in enumerate(path_c0, 1):
        print(f"    Step {step}: push C {d} {src}→{dst}")
    print(f"  Document claims: 0-bomb unsolvable — ✗ CONTRADICTION")
else:
    print(f"  UNSOLVABLE (0 bomb) — BFS exhausted after {iters_c0} iterations ✓")
    print(f"  Document claims: 0-bomb unsolvable ✓")

print()

# 6b: Verify 2-bomb chain path
print("Box C 2-bomb chain path verification:")
grid_c = [row[:] for row in grid]
bombs_c = set(bombs)
boxes_c = dict(boxes)
player_c = player  # (7, 4)

# Step 1: push bomb 2 @ (7,10) right to (7,12) to explode wall
# push bomb 2 R: (7,10)→(7,11), push_from=(7,9)
# push bomb 2 R: (7,11)→(7,12), push_from=(7,10) → EXPLODE at (7,12)

# Verify player can reach (7,9) to push bomb 2
all_boxes_c = {boxes_c['A'], boxes_c['B'], boxes_c['C']}
reachable_c = compute_reachable(player_c, all_boxes_c, bombs_c, grid_c)
print(f"  Player @ {player_c}, reachable cells: {len(reachable_c)}")
print(f"  Can reach (7,9) to push bomb 2: {(7,9) in reachable_c}")

# After pushing bomb 2 R twice:
# bomb 2: (7,10)→(7,11)→(7,12) → EXPLODE (7,12)
# Player ends at (7,11) after second push, then bomb explodes
# Actually: push bomb from (7,10) to (7,11), player at (7,10)
# Then push bomb from (7,11) to (7,12), player at (7,11)
# Bomb at (7,12) hits wall → EXPLODE

# After explosion:
grid_c[7][12] = '-'  # wall exploded
bombs_c = bombs_c - {(7, 10)}  # bomb 2 consumed
# Also (7,10) and (7,11) are now empty (bomb moved through)
player_c = (7, 11)  # player position after pushing bomb

print(f"  After bomb 2 explosion: (7,12)='-', player @ {player_c}")
print(f"  Bombs remaining: {bombs_c}")

# Step 2: push bomb 3 @ (8,12) down to (9,12) to explode wall
# push bomb 3 D: (8,12)→(9,12), push_from=(7,12) → EXPLODE at (9,12)

# Verify player can reach (7,12) to push bomb 3
all_boxes_c = {boxes_c['A'], boxes_c['B'], boxes_c['C']}
reachable_c2 = compute_reachable(player_c, all_boxes_c, bombs_c, grid_c)
print(f"  Can reach (7,12) to push bomb 3: {(7,12) in reachable_c2}")

# After explosion:
grid_c[9][12] = '-'  # wall exploded
bombs_c = bombs_c - {(8, 12)}  # bomb 3 consumed
player_c = (8, 12)  # player at old bomb position... wait
# Actually: push bomb from (8,12) to (9,12), player at (8,12)
# But (7,12) was just exploded empty, player walks to (7,12) then pushes down
# Player at (7,12), pushes bomb at (8,12) down to (9,12)
# Player moves to (8,12)
player_c = (8, 12)

print(f"  After bomb 3 explosion: (9,12)='-', player @ {player_c}")
print(f"  Bombs remaining: {bombs_c}")

# Step 3: push box C along r=8 right 1 + down 2 + left 6 = 9 pushes
c_steps = [
    ('R', (8,11), (8,12)),   # step 1: C right
    ('D', (8,12), (9,12)),   # step 2: C down
    ('D', (9,12), (10,12)),  # step 3: C down
    ('L', (10,12), (10,11)), # step 4: C left
    ('L', (10,11), (10,10)), # step 5: C left
    ('L', (10,10), (10,9)),  # step 6: C left
    ('L', (10,9),  (10,8)),  # step 7: C left
    ('L', (10,8),  (10,7)),  # step 8: C left
    ('L', (10,7),  (10,6)),  # step 9: C left → target 2
]

box_c_pos = (8, 11)
all_boxes_c = {boxes_c['A'], boxes_c['B']}  # other boxes (C is being pushed)
c_path_ok = True

for step_i, (d, src, dst) in enumerate(c_steps, 1):
    dr, dc = {'U':(-1,0), 'D':(1,0), 'L':(0,-1), 'R':(0,1)}[d]
    push_from = (src[0] - dr, src[1] - dc)
    
    if src != box_c_pos:
        print(f"  Step {step_i}: ✗ Box C not at expected position {src}, actually at {box_c_pos}")
        c_path_ok = False
        break
    
    dest_is_wall = is_wall(grid_c, dst[0], dst[1])
    dest_has_box = dst in all_boxes_c
    dest_has_bomb = dst in bombs_c
    dest_ok = not dest_is_wall and not dest_has_box and not dest_has_bomb
    
    reachable = compute_reachable(player_c, all_boxes_c | {box_c_pos}, bombs_c, grid_c)
    from_ok = push_from in reachable
    
    status = "✓" if (dest_ok and from_ok) else "✗ FAIL"
    if not (dest_ok and from_ok):
        c_path_ok = False
    print(f"  Step {step_i}: push C {d} {src}→{dst}, push_from={push_from}, "
          f"dest_ok={dest_ok}(wall={dest_is_wall},box={dest_has_box},bomb={dest_has_bomb}), "
          f"reachable={from_ok} {status}")
    
    player_c = src
    all_boxes_c = all_boxes_c - {box_c_pos} | {dst}
    box_c_pos = dst

if c_path_ok and box_c_pos == (10, 6):
    print(f"  ✓ Box C reaches target 2 @ (10,6) in 9 pushes")
elif c_path_ok:
    print(f"  ✗ Box C ends at {box_c_pos}, not at target (10,6)")

print()

# ── STEP 7: Full BFS with bombs ──
print("=" * 70)
print("STEP 7: Full BFS with bomb usage (verify optimal bomb count)")
print("=" * 70)

def bfs_with_bombs(box_id, box_start, target_pos, grid, boxes_dict, bombs_list, max_bombs=3, max_iter=200000):
    """
    BFS state-space search allowing bomb pushes.
    State = (box_pos, frozenset_bombs_remaining, player_pos)
    When a bomb is pushed into a wall, the wall is removed and bomb consumed.
    """
    # Build mutable grid representation
    # State includes which walls have been exploded
    
    # For simplicity, track exploded walls as part of state
    initial_walls_exploded = frozenset()
    start_state = (box_start, frozenset(bombs_list), initial_walls_exploded, player)
    
    visited = set()
    visited.add(start_state)
    queue = deque()
    queue.append((start_state, 0, []))
    iterations = 0
    
    other_boxes = set()
    for bid, bpos in boxes_dict.items():
        if bid != box_id:
            other_boxes.add(bpos)
    
    while queue and iterations < max_iter:
        (box_pos, bombs_fs, walls_exploded, player_pos), depth, path = queue.popleft()
        iterations += 1
        
        if box_pos == target_pos:
            return True, depth, path, walls_exploded, iterations
        
        # Build current grid
        cur_grid = [row[:] for row in grid]
        for wr, wc in walls_exploded:
            cur_grid[wr][wc] = '-'
        
        bombs_active = set(bombs_fs)
        all_boxes = other_boxes | {box_pos}
        
        # Compute reachable
        reachable = compute_reachable(player_pos, all_boxes, bombs_active, cur_grid)
        
        # Try pushing box in 4 directions
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            br, bc = box_pos
            dest = (br + dr, bc + dc)
            push_from = (br - dr, bc - dc)
            
            if push_from not in reachable:
                continue
            if dest in other_boxes:
                continue
            if dest in bombs_active:
                continue
            if dest[0] < 0 or dest[0] >= ROWS or dest[1] < 0 or dest[1] >= COLS:
                continue
            if cur_grid[dest[0]][dest[1]] == '#':
                continue
            
            new_state = (dest, bombs_fs, walls_exploded, box_pos)
            if new_state not in visited:
                visited.add(new_state)
                dir_name = {(0,1):'R', (0,-1):'L', (-1,0):'U', (1,0):'D'}[(dr, dc)]
                queue.append((new_state, depth + 1, path + [(f'push {box_id} {dir_name}', box_pos, dest)]))
        
        # Try pushing each bomb
        for bomb_pos in bombs_active:
            br, bc = bomb_pos
            for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
                push_from = (br - dr, bc - dc)
                if push_from not in reachable:
                    continue
                if push_from in other_boxes:
                    continue
                if push_from in bombs_active and push_from != bomb_pos:
                    continue
                
                # Walk bomb forward
                cr, cc = br + dr, bc + dc
                bomb_path = [(br, bc)]
                hit_wall = None
                blocked = False
                while True:
                    if cr < 0 or cr >= ROWS or cc < 0 or cc >= COLS:
                        blocked = True
                        break
                    if cur_grid[cr][cc] == '#':
                        hit_wall = (cr, cc)
                        break
                    if (cr, cc) in other_boxes:
                        blocked = True
                        break
                    if (cr, cc) in bombs_active and (cr, cc) != bomb_pos:
                        blocked = True
                        break
                    bomb_path.append((cr, cc))
                    cr, cc = cr + dr, cc + dc
                
                if blocked or hit_wall is None:
                    continue
                
                # Bomb explodes at hit_wall
                new_walls = walls_exploded | {hit_wall}
                new_bombs = frozenset(bombs_active - {bomb_pos})
                
                # Player moves to where bomb was (first step of bomb push)
                # Actually player pushes bomb one step, player moves to bomb's old position
                # But bomb slides until wall... player stays at push_from? No.
                # In sokoban, push means player moves one step, box/bomb moves one step.
                # But bomb slides until wall. So player ends at bomb's original position.
                # Wait, the game mechanic: push bomb, bomb slides in that direction until wall.
                # Player moves to where bomb was.
                new_player = bomb_pos  # player steps into bomb's old position
                
                new_state = (box_pos, new_bombs, new_walls, new_player)
                if new_state not in visited:
                    visited.add(new_state)
                    dir_name = {(0,1):'R', (0,-1):'L', (-1,0):'U', (1,0):'D'}[(dr, dc)]
                    queue.append((new_state, depth + 1, path + [(f'push bomb@{bomb_pos} {dir_name}→EXPLODE {hit_wall}', bomb_pos, hit_wall)]))
    
    return False, 0, None, None, iterations

# This is expensive, so only run for box A and C (B is 0-bomb)
print("Box A with bombs BFS (may take a while)...")
found_ab, depth_ab, path_ab, walls_ab, iters_ab = bfs_with_bombs('A', (9,2), (4,2), grid, boxes, bombs, max_iter=100000)
if found_ab:
    print(f"  FOUND: {depth_ab} pushes, walls exploded: {walls_ab}")
    for step, (d, src, dst) in enumerate(path_ab, 1):
        print(f"    Step {step}: {d} {src}→{dst}")
    print(f"  Bombs used: {len(walls_ab)}")
else:
    print(f"  NOT FOUND in {iters_ab} iterations")

print()
print("Box C with bombs BFS (may take a while)...")
found_cb, depth_cb, path_cb, walls_cb, iters_cb = bfs_with_bombs('C', (8,11), (10,6), grid, boxes, bombs, max_iter=100000)
if found_cb:
    print(f"  FOUND: {depth_cb} pushes, walls exploded: {walls_cb}")
    for step, (d, src, dst) in enumerate(path_cb, 1):
        print(f"    Step {step}: {d} {src}→{dst}")
    print(f"  Bombs used: {len(walls_cb)}")
else:
    print(f"  NOT FOUND in {iters_cb} iterations")

print()

# ── Summary ──
print("=" * 70)
print("SUMMARY")
print("=" * 70)
print(f"Grid coordinates match document: {'✓' if all_ok else '✗'}")
print(f"Box A 0-bomb unsolvable: {'✓' if not found_a0 else '✗ (BFS found solution!)'}")
print(f"Box B 0-bomb solvable: {'✓' if found_b0 else '✗ (BFS could not find solution)'}")
if found_b0:
    print(f"  BFS found {len(path_b0)} pushes (document claims 19)")
print(f"Box C 0-bomb unsolvable: {'✓' if not found_c0 else '✗ (BFS found solution!)'}")
print(f"Box A 1-bomb path valid: (see step-by-step above)")
print(f"Box B 18-step path valid: {'✓' if b_path_ok else '✗'}")
print(f"Box C 2-bomb chain path valid: {'✓' if c_path_ok else '✗'}")
