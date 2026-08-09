# Path Planning Handoff - 2026-08-08

## Canonical Baseline

- Repository: `onemott/rt1064-sokoban-car`
- Working branch: `main`, tracking `origin/main`
- Baseline commit: `7c9893171b7808caf83e424ab9c6faa26a3b2fa9`
- Fetch and switch were completed on 2026-08-08. Start new implementation work from this commit or a later `origin/main`, not from `C:\Users\lenovo\Desktop\car_quai_2`.
- The old `car_quai_2` repository remains historical evidence only. Its registry and metrics such as `map_47`, `map_75`, or fixed totals are not automatically comparable with the official main registry. Do not copy old maps, expected routes, hashes, or thresholds into production decisions.

The current main already includes:

- `d0d9a15`: continuous same-direction MOVE/PUSH control runs;
- `0c501be`: unified Semantic recognition/action scheduling and transactional planning state;
- `503b7a1`, `2716b49`, `742d30f`, `52b0841`, `e0f5eda`: safe any-angle MOVE planning, physical-segment selection, terminal merge fixes, and host-testable route policy;
- `6dfab7d`: S-curve jerk infrastructure and the latest workspace integration.

## Optimization Objective

The acceptance criterion is the car's complete travel distance. A change is useful when the same legal input is solved safely and the resulting car route is shorter; action alternation by itself is not a goal.

`SemanticActionKind` has four effective action types: `OBSERVE`, `PUSH_BOX`, `BOMB_REQUIRED`, and `BOMB_OPTIONAL`. They do not need to alternate. Repeated `OBSERVE`, repeated pushes, or another sequence may be optimal. Equal-cost action priority is only a deterministic tie-break after total vehicle distance.

Do not optimize one local MOVE or push while making the complete route longer. Include observation travel, repositioning, pushes, required/optional bomb routes, subsequent work, and return travel when the compared decision can affect them.

## Current Planning And Execution Chain

Read these in order:

1. `Project/CODE/semantic_action_scheduler.h`
   - `SemanticActionRank` and `semantic_action_rank_better()` rank feasible actions by `total_vehicle_distance` first.
   - Observation, push checkpoint, closure, and bomb policies are dependency-free host-test seams.
2. `Project/CODE/semantic_solver_port.cpp`
   - `plan_next_semantic_observation()` generates and ranks observation candidates.
   - `semantic_select_phase1_action()` compares observation and safe uncertain-prefix actions.
   - READY scheduling compares push and bomb actions and can extend work through `extend_task_spanning_execution_plan()`.
   - Classic uses its own assignment/lookahead chain but shares the final executor.
   - `safe_any_angle_rebuild_move_runs()` rewrites safe MOVE runs when the compile gate is enabled.
   - `execute_plan_step_by_step()` is the only Classic/Semantic/Bomb physical executor.
3. `Project/CODE/task_spanning_execution.h`
   - Separates logical task boundaries from real motor-stop boundaries.
   - Same-direction continuous MOVE/PUSH actions may share one motor command; real recognition, direction/topology changes, invalid geometry, retries, and failures still split it.
4. `Project/CODE/any_angle_route_policy.h`
   - Current local order is `(turns, length_cm, physical_segments, waypoint_count)`.
5. `Project/CODE/project_compile_switches.h`
   - At this baseline `DIAGONAL_MOVE_ENABLED` is `0`; the any-angle planner exists but is compiled out in the default firmware.

Official competition rules state that a correctly delivered box and its target disappear together. Therefore a same-direction control run may legally continue through a completed target when the runtime input/state is the same. Dry-run and real execution construct the merge before the `dry_run` actuation branch, but real pose/vision/retry outcomes can still diverge and must be validated separately.

## Highest-Value Audit

The current cost layers are not fully aligned:

- High-level Semantic action ranking minimizes `total_vehicle_distance` first.
- Box-route helpers use grid distance before turns.
- The optional any-angle route policy minimizes turns before physical length.
- `score_vehicle_grid_distance()` and replay `planned_grid_distance` sum Manhattan grid deltas, including after an any-angle rewrite. They are not Euclidean centimetres and can overstate or misorder diagonal physical travel.
- Historical implementation plans include verification runs with `DIAGONAL_MOVE_ENABLED=1`, and `docs/plans/2026-08-08-any-angle-terminal-merge-fix.md` instructed restoring that temporary test value to `1`. The merged `main` source and current `CHANGELOG.md` instead define the default as `0`. Treat the current source as authoritative and record the actual compile-switch state with every route comparison.
- `docs/plans/2026-08-08-semantic-observation-move-turn.md` is a design document only. No `SEMANTIC_OBSERVE_MOVE_TURN_ENABLED` production implementation exists at this baseline.
- `tests/fast_solve_ai_baseline.json` explicitly says recapture is required and still identifies an older canonical format. Do not accept its hashes as a fresh route baseline.

The first optimization should establish one authoritative end-to-end distance metric that matches actual executable movement, then use it consistently in candidate ranking and regression reports. Preserve turns and physical segment count as safety/control tie-breaks unless measured evidence justifies a different order.

## Required Development Method

1. Begin every production behavior change with a failing, map-neutral test at the real policy seam.
2. Never branch on map/test names, indices, coordinates, expected paths, recorded sequences, registry order, or baseline values.
3. For recognition changes, audit candidate generation, observation geometry, ranking, acceptance, state commit, retry/deduplication, closure, and failure propagation as one chain.
4. Run the directed reproduction plus one extra registry sample selected once at random, record that index, and never reroll a failure.
5. Compare before/after car distance on multiple maps. Do not require every map to use the same action pattern or improve; reject aggregate gains that introduce correctness or safety regressions.
6. Preserve these semantics:
   - input maps recognize only `@` as the car;
   - initial simulated heading is up and replay displays `^`, `v`, `<`, `>`;
   - one remaining box/target pair may close by the established single-pair closure rules;
   - candidate observation cells do not stop a motor run unless recognition actually occurs there;
   - logical state commits inside a continuous run remain complete even when replay exposes one physical motion.
7. Do not change motion/PID/profile coefficients. Parameter changes remain user-owned under `AGENTS.md`.

## Verification Entry Points

Run host/source checks before firmware work:

```powershell
python -m pytest -q
powershell -NoProfile -ExecutionPolicy Bypass -File .\Project\tests\verify_semantic_scheduler_neutrality.ps1
powershell -NoProfile -ExecutionPolicy Bypass -File .\Project\tests\verify_task_spanning_source.ps1
```

Baseline note from 2026-08-08: `python -m unittest discover -s tests -p "test_*.py" -q` runs 117 tests with 116 passing. The sole failure is `CaptureTests.test_fast_solve_build_enables_sdbg`, because the test expects `SDBG_ENABLED=1` while the current official `main` configuration has it set to `0`. Do not change a user-owned compile switch merely to satisfy this stale expectation; establish the intended capture configuration before refreshing that test or its baseline. The two PowerShell source guards above pass on this commit. The system Python used for this handoff does not have the `pytest` package installed.

Relevant host tests:

- `Project/tests/semantic_action_scheduler_test.cpp`
- `Project/tests/semantic_phase1_policy_integration_test.cpp`
- `Project/tests/task_spanning_execution_test.cpp`
- `Project/tests/any_angle_route_policy_test.cpp`
- planning-state, completion-policy, and target-entry tests in the same directory
- `tests/test_fast_solve_verification.py`

After a planning code change, run all applicable host tests and source guards, `git diff --check`, then a full Keil ARMCLANG V6 build. Board/serial acceptance is separate: discover the active port instead of assuming the old `car_quai_2` COM12 value; the official repository documents COM8 as its default. Use `sdbg_solve` only as dry-run evidence and use a real solver entry only when the physical setup is known and supervised.

## Completion Evidence To Record

For each iteration record:

- source commit and compile-switch state;
- fixed map registry digest/count;
- directed map plus the once-selected random sample;
- solved/closed status, no execution failure, no overlap/target-entry violation;
- `planned_grid_distance` and, once implemented, the authoritative executable physical-distance metric;
- action-kind sequence only as diagnostic context, never as the optimization target;
- full build result, AXF hash, flash result, and serial evidence when hardware validation is performed.
