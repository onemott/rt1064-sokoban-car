# Semantic Sokoban Solver for OpenMV (V2)
# Ported from PC version
# Protocol:
#   MOVE: "M:r,c\n"
#   PUSH: "P:D\n" (D=U/D/L/R)

import time
from machine import UART
import sys

# --- Custom Heap Implementation (No 'heapq' name used) ---

def my_sift_up(heap, idx):
    item = heap[idx]
    while idx > 0:
        parent_idx = (idx - 1) >> 1
        parent = heap[parent_idx]
        
        # Debug print to check comparison
        # print(f"CMP: {item} vs {parent}")
        
        if item < parent:
            heap[idx] = parent
            idx = parent_idx
            continue
        break
    heap[idx] = item

def my_sift_down(heap, idx):
    end = len(heap)
    start_idx = idx
    item = heap[idx]
    child_idx = 2 * idx + 1
    
    while child_idx < end:
        right_idx = child_idx + 1
        if right_idx < end and not heap[child_idx] < heap[right_idx]:
            child_idx = right_idx
        
        heap[idx] = heap[child_idx]
        idx = child_idx
        child_idx = 2 * idx + 1
    
    heap[idx] = item
    my_sift_up(heap, idx)

def my_heappush(heap, item):
    heap.append(item)
    my_sift_up(heap, len(heap) - 1)

def my_heappop(heap):
    last = heap.pop()
    if heap:
        return_item = heap[0]
        heap[0] = last
        my_sift_down(heap, 0)
        return return_item
    return last

# ----------------------------------------------------

# Try to import deque, fallback to list if not available
try:
    from collections import deque
except ImportError:
    class deque:
        def __init__(self, iterable=None):
            self.q = list(iterable) if iterable else []
        def append(self, x):
            self.q.append(x)
        def popleft(self):
            return self.q.pop(0)
        def __len__(self):
            return len(self.q)
        def __bool__(self):
            return bool(self.q)

# Initialize UART
# UART(12) seems to be the user UART port on OpenART based on examples
uart = UART(12, baudrate=115200)

class SemanticSokobanSolver:
    def __init__(self, map_str):
        print("Init Solver...")
        lines = map_str.strip().split('\n')
        # Filter out empty lines if any
        lines = [l for l in lines if l.strip()]
        if not lines:
            print("Error: Empty map")
            return

        max_len = max(len(line) for line in lines)
        # Pad lines with spaces
        self.grid = []
        for line in lines:
            # ljust equivalent
            padded = line + ' ' * (max_len - len(line))
            self.grid.append(list(padded))
        
        self.rows = len(self.grid)
        self.cols = len(self.grid[0])
        self.walls = set()
        self.boxes = {} # 'A': (r, c)
        self.targets = {} # '0': (r, c)
        self.player = None
        self.mapping = {} # 'A': '0', 'B': '1' ...
        
        self.parse_map()
        self.infer_mapping()
        
    def parse_map(self):
        for r in range(self.rows):
            for c in range(self.cols):
                char = self.grid[r][c]
                if char == '#':
                    self.walls.add((r, c))
                elif 'A' <= char <= 'I':
                    self.boxes[char] = (r, c)
                    self.grid[r][c] = '-' 
                elif '0' <= char <= '9':
                    self.targets[char] = (r, c)
                    self.grid[r][c] = '-'
                elif char == '@':
                    self.player = (r, c)
                    self.grid[r][c] = '-'
                elif char == '.': 
                    self.grid[r][c] = '-'
                # Ensure floor is unified
                if char not in ['#']:
                    pass

    def infer_mapping(self):
        box_chars = sorted(self.boxes.keys())
        target_chars = sorted(self.targets.keys())
        for b, t in zip(box_chars, target_chars):
            self.mapping[b] = t
        print("Mapping:", self.mapping)

    def get_neighbors(self, r, c):
        # Directions: U, D, L, R
        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nr, nc = r + dr, c + dc
            if 0 <= nr < self.rows and 0 <= nc < self.cols and (nr, nc) not in self.walls:
                yield nr, nc, dr, dc

    def bfs_path(self, start, end, obstacles):
        q = deque([start])
        visited = {start}
        parent = {start: None}
        
        while q:
            curr = q.popleft()
            if curr == end:
                path = []
                while curr:
                    path.append(curr)
                    curr = parent[curr]
                return path[::-1]
            
            for nr, nc, _, _ in self.get_neighbors(curr[0], curr[1]):
                if (nr, nc) not in obstacles and (nr, nc) not in visited:
                    visited.add((nr, nc))
                    parent[(nr, nc)] = curr
                    q.append((nr, nc))
        return None

    def heuristic(self, a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def solve_subtask(self, box_char, target_pos_override=None):
        import gc
        gc.collect() # Free memory before solving
        
        box_pos = self.boxes[box_char]
        if target_pos_override:
            target_pos = target_pos_override
        else:
            target_char = self.mapping[box_char]
            target_pos = self.targets[target_char]
        
        other_boxes = {pos for b, pos in self.boxes.items() if b != box_char}
        
        # Optimization: Don't store full path in heap. Store (parent, action)
        # Node State: (box_pos, player_pos)
        # Came From: { (box_pos, player_pos): (parent_state, action_to_get_here) }
        
        start_state = (box_pos, self.player)
        
        # Priority Queue: (f, cost, box_pos, player_pos) -> Removed path from tuple
        pq = []
        my_heappush(pq, (self.heuristic(box_pos, target_pos), 0, box_pos, self.player))
        
        visited = {start_state}
        came_from = {start_state: (None, [])} # state -> (parent_state, actions_list)
        
        print(f"Solving: {box_char} -> {target_pos}")
        
        iterations = 0
        MAX_ITER = 1000 # Reduced safe limit
        
        while pq:
            iterations += 1
            if iterations % 50 == 0:
                print(f"Iter: {iterations}, PQ: {len(pq)}, Mem: {gc.mem_free()}")
            
            if iterations > MAX_ITER:
                print("Subtask Timeout")
                return False, [], None, None
            
            # Pop smallest f
            f, cost, b_pos, p_pos = my_heappop(pq)
            current_state = (b_pos, p_pos)
            
            if b_pos == target_pos:
                # Reconstruct Path
                print("Target reached! Reconstructing path...")
                full_path = []
                curr = current_state
                while curr:
                    parent_info = came_from.get(curr)
                    if not parent_info or parent_info[0] is None:
                        break
                    parent_state, actions = parent_info
                    # Actions are recorded in forward order for that step, so we prepend them
                    # But wait, we store the list of actions that took us from Parent to Curr
                    # So we just collect lists and reverse the big list
                    full_path = actions + full_path 
                    curr = parent_state
                return True, full_path, b_pos, p_pos
            
            for nr, nc, dr, dc in self.get_neighbors(b_pos[0], b_pos[1]):
                if (nr, nc) in other_boxes:
                    continue 
                
                push_from_r, push_from_c = b_pos[0] - dr, b_pos[1] - dc
                push_from = (push_from_r, push_from_c)
                player_obstacles = other_boxes | {b_pos}
                
                if (0 <= push_from_r < self.rows and 
                    0 <= push_from_c < self.cols and 
                    push_from not in self.walls and 
                    push_from not in other_boxes):
                    
                    player_path_pts = self.bfs_path(p_pos, push_from, player_obstacles)
                    
                    if player_path_pts:
                        new_actions = []
                        for pt in player_path_pts[1:]: 
                            new_actions.append( {'type': 'MOVE', 'pos': pt} )
                        
                        new_actions.append( {'type': 'PUSH', 'box': box_char, 'to': (nr, nc), 'player_to': b_pos} )
                        
                        new_cost = cost + len(new_actions)
                        new_state = ((nr, nc), b_pos)
                        
                        if new_state not in visited:
                            visited.add(new_state)
                            came_from[new_state] = (current_state, new_actions)
                            # Push to PQ
                            new_node = (new_cost + self.heuristic((nr, nc), target_pos), new_cost, (nr, nc), b_pos)
                            my_heappush(pq, new_node)
                            
        return False, [], None, None

    def check_dependencies(self, pending_tasks):
        dependencies = {box: set() for box in pending_tasks}
        for box_a in pending_tasks:
            target_a = self.targets[self.mapping[box_a]]
            for box_b, pos_b in self.boxes.items():
                if box_b == box_a: continue
                if pos_b == target_a:
                    if box_b in pending_tasks:
                         dependencies[box_a].add(box_b)
        return dependencies

    def find_buffer_move(self):
        print("Finding Buffer Move...")
        for box_char, box_pos in self.boxes.items():
            for nr, nc, dr, dc in self.get_neighbors(box_pos[0], box_pos[1]):
                target_pos = (nr, nc)
                if target_pos in self.walls or target_pos in self.boxes.values():
                    continue
                success, path, new_b, new_p = self.solve_subtask(box_char, target_pos_override=target_pos)
                if success:
                    print(f"Buffer: {box_char} -> {target_pos}")
                    return True, box_char, target_pos, path, new_p
        return False, None, None, None, None

    def send_uart_command(self, cmd):
        print("UART TX:", cmd)
        uart.write(cmd + "\n")
        time.sleep_ms(200) # Wait for robot to process

    def execute_plan(self, plan):
        print(f"\n[PLAN] Executing {len(plan)} steps...")
        step_count = 0
        for action in plan:
            step_count += 1
            
            # Auto-run without pause
            if action['type'] == 'MOVE':
                r, c = action['pos']
                cmd = f"M:{r},{c}"
                print(f"  [{step_count}/{len(plan)}] {cmd} -> Player moving to ({r},{c})")
                self.send_uart_command(cmd)
                self.player = action['pos']
                
            elif action['type'] == 'PUSH':
                box_char = action['box']
                to_r, to_c = action['to']
                from_r, from_c = self.boxes[box_char]
                
                dr = to_r - from_r
                dc = to_c - from_c
                
                d_char = '?'
                if dr == -1: d_char = 'U'
                elif dr == 1: d_char = 'D'
                elif dc == -1: d_char = 'L'
                elif dc == 1: d_char = 'R'
                
                cmd = f"P:{d_char}"
                print(f"  [{step_count}/{len(plan)}] {cmd} -> PUSH {box_char} {d_char}")
                self.send_uart_command(cmd)
                
                self.boxes[box_char] = action['to']
                self.player = action['player_to']
            
            time.sleep_ms(500) 

    def solve(self):
        print("\n=== SOKOBAN SOLVER START ===")
        self.print_grid()
        
        pending_tasks = list(self.mapping.keys())
        
        while pending_tasks:
            deps = self.check_dependencies(pending_tasks)
            executable = [t for t in pending_tasks if not deps[t]]
            
            task_done = False
            
            for task_box in executable:
                print(f"\n>>> Planning Task: Box {task_box} -> Target {self.mapping[task_box]}")
                success, path, new_b, new_p = self.solve_subtask(task_box)
                
                if not success:
                    print(f"[FAIL] Could not find path for Box {task_box}")
                    continue
                    
                if success:
                    print(f">>> Plan Found! Length: {len(path)} steps.")
                    self.execute_plan(path)
                    
                    target_char = self.mapping[task_box]
                    target_pos = self.targets[target_char]
                    if new_b == target_pos:
                        print(f"*** Task {task_box} COMPLETED ***")
                        del self.boxes[task_box]
                        pending_tasks.remove(task_box)
                        self.print_grid()
                    
                    task_done = True
                    break
            
            if task_done:
                continue
                
            print("\n[WARN] Direct execution blocked. Trying Buffer Strategy...")
            success, b_char, b_target, path, new_p = self.find_buffer_move()
            if success:
                print(f">>> Buffer Move: {b_char} -> {b_target}")
                self.execute_plan(path)
                self.print_grid()
                continue
            
            print("\n[ERR] Deadlock or Done!")
            return
            
        print("\n=== ALL TASKS COMPLETE ===")

    def print_grid(self):
        # Print current map state for debugging
        display = [row[:] for row in self.grid]
        
        # Draw Targets
        for t, pos in self.targets.items():
            if display[pos[0]][pos[1]] == '-':
                display[pos[0]][pos[1]] = t
        
        # Draw Boxes
        for b, pos in self.boxes.items():
            display[pos[0]][pos[1]] = b
            
        # Draw Player
        if self.player:
            display[self.player[0]][self.player[1]] = '@'
            
        print("-" * 20)
        for row in display:
            print("".join(row))
        print("-" * 20)

# Example Usage
if __name__ == "__main__":
    # Test Map
    sample_map = """
################
#--------------#
#----0---#####-#
##A###---#---#-#
#----#---#1#-#-#
#----#####2#-#-#
#-------C--B-#-#
#-----------##-#
#-----D-E--3---#
#-----####-----#
#--@-------4---#
################
"""
    solver = SemanticSokobanSolver(sample_map)
    solver.solve()
