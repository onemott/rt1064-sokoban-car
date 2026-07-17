# Classic Joint Route Optimization

## Objective

Classic mode minimizes total car grid travel across all remaining deliveries:

```text
total distance = sum(score_vehicle_grid_distance(delivery route k))
```

Each route starts at the previous route's `new_player_pos`. The score therefore
includes the initial approach to a pushing stance, every push, car repositioning
between push directions, and the transition to the next delivery.

Push-path length cannot be discarded. Each pushed grid moves the car by one grid,
and a route that changes push direction also makes the car walk around the box.
Mixed action cost remains only an equal-distance tie-breaker.

## State And Search

The exact state is `(active boxes, free targets, player position)`. At each state,
the solver enumerates every active-box/free-target pair and asks the existing
subtask planner for its complete route. En-route target interception is applied
before scoring.

For a pure delivery, the evaluator temporarily removes the delivered box, marks
the actual reached target occupied, moves `player` to `res.new_player_pos`, and
recursively evaluates the remainder. It then restores every field before trying
the next pair. Dynamic memoization stores exact state results; it does not cap
depth, candidate count, or evaluation count.

The first pair from the minimum cumulative-distance sequence becomes the next
Classic task. Existing Hungarian, bomb-unblock, safe-prefix, and buffer logic
remain as fallback when no complete bomb-free delivery sequence exists. Routes
containing `EXPLODE` stay in the existing bomb transaction flow.

## Neutrality And Safety

The production decision reads only the current box state, target occupancy,
player position, walls, bombs, and routes returned by the general planner. It
does not read map names, indices, coordinates, expected paths, historical scores,
or test order.

State restoration covers `player`, box position, box activity, target occupancy,
and the optional BFS goal cache. Execution, motion parameters, recognition,
semantic closure, bomb causality, and physical control remain unchanged.

## Verification

The TDD regression checks joint pair enumeration, full car-distance scoring,
endpoint propagation, state simulation, recursive accumulation, distance-first
comparison, primary-selector wiring, and absence of fixed search caps. Board
verification samples Classic maps randomly from the current `sdbg_list` output.
