# Path Planning Handoff - 2026-08-08

## Start-zone Nearest Integer-grid Alignment - 2026-08-10

- `START_ZONE_INTEGER_GRID_ALIGN_ENABLED=1` is enabled in `project_compile_switches.h`.
- Each accepted start-zone map records one pending alignment. Before the first real
  `execute_plan_step_by_step()` call, the current observer pose is projected to its nearest integer grid.
  The grid must match the MAP/ABS-reconciled solver player; the existing `move_to_grid()` reaches that
  center before the original first plan segment is allowed to run.
- Invalid pose, map/player mismatch, or move failure returns the existing `Move failed` result without
  starting the original segment. Success and start-zone contract reset clear pending. Dry-run never consumes it.
- The switch-off full build returns exactly to the previous `Code=548220`; ON is `Code=548652`. Both are
  ARMCLANG V6.24 `0 Error(s), 0 Warning(s)`. Final AXF SHA-256 is
  `B676BE22D1CBEF76F353AE65135574CD626CF5489B27AA80520FB627E6525415`.
- Flash output reached `Erase Done / Programming Done / Application running`, followed by an end-stage
  `RDDI-DAP Error`. COM12@115200 answered an empty line with two `msh >` prompts. No unsupervised vehicle
  motion was started, so the physical alignment trajectory still needs an observed board run.
- No planner, PUSH, any-angle fusion, recognition, PID/profile, or motion parameter behavior changed.

## Diagonal MOVE Visual Recheck - 2026-08-10

- `VIS_GUIDE_DIAGONAL_RECHECK_ENABLED=1` is enabled in `project_compile_switches.h`.
- The solver marks only a diagonal `MOVE` (`dx != 0 && dy != 0`); `PUSH/EXPLODE` and axis-aligned
  moves never set the flag. After the physical diagonal segment reaches, the next segment's existing
  corner pure-odometry bypass is blocked once, so the existing pre-move stable ABS wait and observer
  re-anchor run while the vehicle is stopped.
- Visual re-anchor, motion failure, and `motion_cancel_clear()` clear the pending state. With the switch
  disabled, the policy include, state, branch, and calculations are compiled out.
- No planner/fusion, PUSH behavior, PID/profile, recognition, map, or motion parameter code was changed.
- Host policy tests plus the other host binaries (12 total), Python suite, S-curve test, source guards, and `git diff --check` passed before the
  firmware builds. The final ON/OFF ARMCLANG V6.24 build results and hardware status are recorded below
  after this change; do not treat a failed probe/no-COM run as board acceptance.
- ARMCLANG V6.24 full rebuilds of `nor_sdram_zf_dtcm_v6` both completed with `0 Error(s), 0 Warning(s)`:
  ON `Code=548220, RO-data=46648, RW-data=1096, ZI-data=8926648`, AXF SHA-256
  `4D8AA3F63E29F44B9E40A4E96E2BAFBF932919739B30C554AE6367166272E4D5`; OFF `Code=547788` with the
  remaining image sizes unchanged. The final source configuration is restored to ON.
- A requested flash attempt was made from the final ON AXF but failed with
  `RDDI-DAP Error / Flash Download failed - Target DLL has been cancelled`. Windows enumerated `COM12`
  (USB Serial Device); a passive 5-second read received no bytes. Firmware download and serial behavior
  therefore remain unverified until the probe/board is reconnected and a fresh supervised run succeeds.

## Periodic Visual Re-anchor After Pure Odometry - 2026-08-10

- `VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED=1` is enabled in `project_compile_switches.h` with
  `VIS_GUIDE_MAX_CONSECUTIVE_ODOM_SEGMENTS=3u`.
- The counter belongs to the actual `motion_model.c` corner pure-odometry bypass, not to solver planning. Only a
  successful `move_to_position_continuous()` bypass increments it. After three bypasses, the next eligible corner
  segment is routed through the existing pre-move stable ABS wait and observer re-anchor path.
- A valid visual arrival/re-anchor resets the streak. Pure-odometry failure and `motion_cancel_clear()` also reset
  it so a later task cannot inherit stale state. A normal visual-guided segment naturally breaks the streak.
- With the feature disabled, the policy include, state, branch, and calculations are removed at compile time.
  No motion coefficient, profile, PID, any-angle planner, PUSH merge, or recognition behavior changed.
- Host verification: Python 118/118, C++ 11/11, S-curve PASS, source guards 7/7. ARMCLANG V6.24 full rebuild:
  0 errors/0 warnings, Code 547788, RO 46648, RW 1096, ZI 8926648; AXF SHA-256
  `A476562311D010F8E575FA542F68CE3101048D53C817D38C3F94971B995A6C18`.
- Hardware verification is still outstanding. The flash attempt failed with `RDDI-DAP Error / Target DLL has
  been cancelled`, and Windows currently enumerates no COM port. Do not claim this firmware was flashed or
  serial-verified until the probe/board is reconnected and a fresh run confirms it.

## Axis-only PUSH Merge Correction - 2026-08-10

- This section supersedes the overly broad PUSH-boundary update immediately below. Commit `f4281e7` made every
  PUSH a physical stop; that behavior has been rolled back.
- Straight PUSH compression, same-direction MOVE/PUSH task spanning, and axis MOVE->PUSH terminal joining are
  restored. Do not reintroduce `PUSH_SAFETY` as a universal task-span boundary.
- The actual `map_52` defect was `normalize_axis_step()` treating a diagonal MOVE as an axis direction before the
  terminal MOVE->PUSH join. The join now requires raw MOVE geometry `(move_dr == 0) != (move_dc == 0)` first.
- Any-angle DP still consumes MOVE segments only. PUSH never enters an any-angle pair. Pair selection remains
  non-overlapping: reject 1-2 then consider 2-3; take 1-2 then consider 3-4.
- Final host verification: Python 118/118, C++ 10/10, S-curve PASS, source guards 7/7.
- ARMCLANG V6.24 full rebuild: 0 errors/0 warnings; AXF SHA-256
  `C77092A66EAAED6D5D65C17E1FF208E53BF304FBD9FB3EF1F4E1954DD84ADDD3`; firmware flashed successfully.
- COM12 fixed samples `map_52,map_41` both solved with zero active boxes and no safety violations. `map_52`
  restored long PUSH actions and reported `split_same_direction_push_runs=0`, task-span `physical_merge=2`.
  Evidence: `docs/verification/2026-08-10-map52-axis-push-merge/`.

## PUSH Boundary Update - 2026-08-09

- `execute_plan_step_by_step()` no longer has `final_move_push_merge`; no MOVE->PUSH pair is pre-packaged.
- `task_span_evaluate_boundary()` returns `PUSH_SAFETY` with `physical_merge=false` whenever either adjacent
  motion is PUSH. This applies symmetrically to MOVE->PUSH, PUSH->MOVE, and valid same-box PUSH->PUSH chains.
- Any-angle adjacent-pair optimization consumes MOVE segments only. If pair 1-2 is rejected, pair 2-3 remains
  eligible; if pair 1-2 is selected, the next eligible pair is 3-4. Selected pairs never overlap.
- The current user registry is `map_0..map_53` (54 maps), including directed reproduction `map_52`.
- Final verification: Python 118/118, C++ 10/10, S-curve C test PASS, source guards 7/7, ARMCLANG V6.24
  rebuild 0 errors/0 warnings, final AXF SHA-256
  `18EDCE6D3524E5CDFB3591D983A9D9E1F403F85BA53F2664A74710BA80876EB1`.
- The final firmware was flashed and COM12 SDBG captured fixed order `map_52,map_34`. Both solved with zero
  active boxes and no replay violations; distances were 104 and 137. `map_52` reported task-span
  `physical_merge=0 boundary_split=5` and 24 same-direction PUSH safety boundaries; `map_34` reported 18.
  Evidence is in
  `docs/verification/2026-08-09-map52-push-boundary/`.
- SDBG remains board-side dry-run evidence; it does not replace supervised closed-loop vehicle testing.

## Current Handoff Update - 2026-08-09

- Repository: `C:\Users\lenovo\Desktop\rt1064-sokoban-car-main`
- Working branch: `vision`; `HEAD` and `origin/main` both point to
  `7fbdc5ecacb95ac66a0256fcb67a316ff34f623e`.
- `origin/vision` still points to `419c59c`; the local branch is 11 commits ahead until a later explicit push.
- `origin/main` already merged `vision` through `c47c734`, so the update from `419c59c` was a clean fast-forward.
- Local tracked work that must be preserved after the fast-forward:
  - corrected `map_47` in `Project/CODE/maps.h`;
  - macro-aware and invalid-jerk-aware checks in `Project/tests/verify_s_curve_jerk_wiring.ps1`.
- A safety stash named `codex-before-main-7fbdc5e-sync` remains until the local changes are committed or otherwise
  accepted. It contains the pre-sync tracked state; do not apply it again over the resolved tree.
- Untracked build and route-verification logs predate this sync. Do not delete or commit them without explicit scope.
- `openartplus_class/main(FYH).py`, `main - 副本.py` and the two `main.py~RF*.TMP` backups were restored from
  `419c59c` because `AGENTS.md` explicitly requires those assets to remain. The production entry is still `main.py`.

Current production switches and tuning facts:

- `DIAGONAL_MOVE_ENABLED=1`.
- `VIS_GUIDE_SKIP_RECHECK_ON_CORNER_ENABLED=1`.
- `VIS_GUIDE_SKIP_RECHECK_MULTI_GRID_PUSH_ON_CORNER_ENABLED=1`.
- `VIS_GUIDE_ODOM_RECHECK_LIMIT_ENABLED=1` and `VIS_GUIDE_MAX_CONSECUTIVE_ODOM_SEGMENTS=3u`.
- `OMNI_DIRECTION_EXPERIMENT_ENABLED=0`.
- `MODEL_REQ_BEEP_ENABLED=0` and `MOVE_ARRIVE_BEEP_ENABLED=0`.
- The Keil target defines `SDBG_ENABLED=1`; `Project/CODE/maps.h` still defaults it to `0` without a target
  override. The current debug firmware exposes `sdbg_*`, while a formal build can remove the entire chain by
  omitting the target define.
- `MAX_AUTO_RUN_LIMIT=5`.
- DUCT motion defaults are the current `main` values, including left/right correction values
  `0.891519378125` / `0.895865082378010875`, left straight bias `-0.7f`, position KP `-0.35f`, and
  the `4.0f/3.0f` acceleration/deceleration profile.
- The current user registry is `map_0..map_53` (54 maps). The corrected `map_47` and added maps 52/53 must not be lost.

Verification completed on this resolved tree:

- Python unittest: 118/118 PASS.
- C++ host tests: 10/10 PASS.
- `motion_s_curve_profile_test`: PASS.
- Source guards not requiring captured serial logs: 7/7 PASS.
- Keil target `nor_sdram_zf_dtcm_v6`, ARMCLANG V6.24 full rebuild with SDBG enabled: 0 errors, 0 warnings.
- Program size: Code 547492, RO 46168, RW 1096, ZI 8926648.
- AXF SHA-256: `7A1BAB669B78D6A950D1595CCDA88B0A156826F67C4BA8582B321AB9E2F5C338`.
- Keil config SHA-256: `89C8F0F2D42B0A8D8992C21FA3B93A20F1C2433C61AF144215B903305BCD8324`.
- Flash log contains `Erase Done`, `Programming Done`, `Application running`, and `Flash Load finished`.
- COM12@115200 SDBG fixed sample results:

| Map | Solved | Active boxes | Frames / moves | Planned grid distance |
| --- | --- | ---: | ---: | ---: |
| map_3 | YES | 0 | 24 / 23 | 51 |
| map_47 | YES | 0 | 39 / 38 | 93 |
| map_48 | YES | 0 | 52 / 51 | 101 |
| map_49 | YES | 0 | 46 / 45 | 110 |
| map_50 | YES | 0 | 48 / 47 | 115 |
| map_51 | YES | 0 | 41 / 40 | 93 |

All six captures reached `Solve ended`, produced complete canonical AI replay, and reported no abnormal markers,
car/box overlap, discontinuous vehicle frames, or replay invariant violations. This is board-side SDBG dry-run
evidence only; it does not prove closed-loop physical vehicle motion.

The update above supersedes switch and branch values in the historical section below.

## Historical Baseline - 2026-08-08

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
   - Same-direction MOVE actions may share one motor command. Any boundary with PUSH is a mandatory physical split;
     real recognition, direction/topology changes, invalid geometry, retries, and failures also split it.
4. `Project/CODE/any_angle_route_policy.h`
   - Current local order is `(turns, length_cm, physical_segments, waypoint_count)`.
5. `Project/CODE/project_compile_switches.h`
   - The current synchronized firmware has `DIAGONAL_MOVE_ENABLED=1`; the any-angle rewrite remains downstream of
     orthogonal path planning and does not put diagonal moves into the Sokoban solver.

Official competition rules state that a correctly delivered box and its target disappear together. Therefore a same-direction control run may legally continue through a completed target when the runtime input/state is the same. Dry-run and real execution construct the merge before the `dry_run` actuation branch, but real pose/vision/retry outcomes can still diverge and must be validated separately.

## Highest-Value Audit

The current cost layers are not fully aligned:

- High-level Semantic action ranking minimizes `total_vehicle_distance` first.
- Box-route helpers use grid distance before turns.
- The optional any-angle route policy minimizes turns before physical length.
- `score_vehicle_grid_distance()` and replay `planned_grid_distance` sum Manhattan grid deltas, including after an any-angle rewrite. They are not Euclidean centimetres and can overstate or misorder diagonal physical travel.
- Historical plans used both values of `DIAGONAL_MOVE_ENABLED`. Commit `7fbdc5e` makes the current default `1`.
  Treat current source as authoritative and record the actual compile-switch state with every route comparison.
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
