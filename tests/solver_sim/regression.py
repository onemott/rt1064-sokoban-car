"""
Regression harness — 跑所有 map_* 报告 path quality 指标.

用法: python regression.py [maps.h_path] [mode]
  默认: maps.h = D:\\Desktop\\RTT1064V8\\RTT1064V8_4-move-vision-0425\\Project\\CODE\\maps.h, mode=semantic
"""
import sys
import os
import time

# 允许从仓库 tests/solver_sim/ 目录运行
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import solver_sim as ss


def run_one(map_name, maps_h, mode='semantic', verbose=False):
    """跑一张地图, 返回指标 dict."""
    t0 = time.time()
    maps = ss.parse_maps_h(maps_h, mode=mode)
    if map_name not in maps:
        return {'name': map_name, 'status': 'NO_MAP', 'time_ms': 0,
                'boxes': 0, 'targets': 0, 'bombs_init': 0, 'bombs_used': 0}
    state = ss.map_str_to_state(maps[map_name])
    n_boxes = sum(1 for b in state.boxes if b['active'])
    n_bombs = len(state.bombs)
    n_targets = len(state.targets)
    # 跑 (暂时让 verbose=False, 详细 print 由主程序控制)
    # 接管主循环 hook 来记录 action 序列 + bomb 消耗
    n_actions = 0
    n_bomb_used = 0
    n_iter = 0

    # 临时 hook: 在 classic_solve_greedy 内跟踪指标.
    # 但 solver_sim 的 classic_solve_greedy 是模块函数, 改它不太干净.
    # 替代方案: 跑一遍看 result bool, 然后从 state 推算 n_bomb_used.

    ok = ss.classic_solve_greedy(state, verbose=verbose)
    elapsed = (time.time() - t0) * 1000
    n_bomb_used = n_bombs - len(state.bombs)
    # 收尾统计
    return {
        'name': map_name,
        'status': 'SOLVED' if ok else 'STUCK',
        'boxes': n_boxes,
        'targets': n_targets,
        'bombs_init': n_bombs,
        'bombs_used': n_bomb_used,
        'time_ms': int(elapsed),
    }


def main():
    if len(sys.argv) < 1:
        sys.argv = [sys.argv[0]]
    maps_h = None
    mode = 'semantic'
    if len(sys.argv) >= 2:
        maps_h = sys.argv[1]
    if len(sys.argv) >= 3:
        mode = sys.argv[2]
    if maps_h is None:
        maps_h = r'D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\Project\CODE\maps.h'
    if not os.path.exists(maps_h):
        print(f'maps.h not found: {maps_h}')
        sys.exit(1)
    print(f'Loading maps from {maps_h} (mode={mode})')
    print('=' * 100)
    print(f'{"Map":10} {"Status":10} {"Boxes":>6} {"Targets":>8} {"Bombs":>6} {"BombsUsed":>10} {"Time(ms)":>10}')
    print('=' * 100)
    results = []
    for name in ['map_box', 'map_2', 'map_3', 'map_4', 'map_5', 'map_6', 'map_7', 'map_8']:
        r = run_one(name, maps_h, mode=mode, verbose=False)
        results.append(r)
        print(f'{r["name"]:10} {r["status"]:10} {r["boxes"]:>6} {r["targets"]:>8} {r["bombs_init"]:>6} {r["bombs_used"]:>10} {r["time_ms"]:>10}')
    print('=' * 100)
    n_solved = sum(1 for r in results if r['status'] == 'SOLVED')
    print(f'Summary: {n_solved}/{len(results)} solved')


if __name__ == '__main__':
    main()
