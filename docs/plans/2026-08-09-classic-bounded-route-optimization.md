# Classic Bounded Route Optimization - 2026-08-09

## Outcome

The Classic planner now uses a bounded three-task route search for sufficiently
large current states. The search minimizes accumulated executable vehicle grid
distance before the existing mixed-score and stable-order tie breakers. It is
enabled only when the remaining task count is greater than seven. Smaller states
retain the established greedy policy and the existing exact joint search for
three or fewer tasks.

No map identifier, fixed coordinate, expected route, replay hash, registry
order, or historical timing participates in production decisions. Motion,
PID, profile, recognition, bomb, closure, task-spanning, and executor behavior
were not changed.

## Search Boundary

- Depth reuses `CLASSIC_JOINT_EXACT_MAX_ACTIVE=3` without changing it.
- Each level starts from the current Hungarian assignment.
- Candidate simulation uses the existing planning-state transaction and rolls
  back player, box, and target occupation state after every branch.
- Bomb-using speculative paths are excluded; failure falls back to the existing
  greedy path.
- The dynamic beam is 5/4/3 candidates at 8/7/6 remaining candidates, then at
  most 3. The boundary derives only from the current candidate count and the
  existing exact-search budget.
- At the horizon, the remaining Hungarian total is an estimate, not a strict
  admissible lower bound.

## Board A/B

All rows use the same corrected 52-map registry, RT1064 board, COM12 at 115200,
Classic mode, `SDBG_ENABLED=1`, and `CLASSIC_USE_FULL_LOOKAHEAD` undefined.

| Policy | map_47-51 distance | Solver time total | Decision |
|---|---:|---:|---|
| Baseline greedy | 557 | 2681 ms | Reference |
| Full-width depth 3 | 514 | 34525 ms | Rejected: excessive compute |
| Beam 3 | 519 | 7263 ms | Faster, slightly longer |
| Fixed beam 4 | 517 | 12041 ms | Improved distance |
| Dynamic beam | 517 | 10471 ms | Better compute tradeoff |
| Final large-state gate | 517 | 10472 ms | Selected; narrower impact |

The selected result reduces aggregate vehicle distance by 40 grid cells
(7.2%). Full-width search saved three additional cells but required more than
three times the selected solver time, so it was not retained.

| Map | Baseline distance / time | Final distance / time | Delta |
|---|---:|---:|---:|
| map_3 | 51 / 241 ms | 51 / 242 ms | 0 |
| map_47 | 98 / 400 ms | 98 / 2265 ms | 0 |
| map_48 | 129 / 583 ms | 101 / 1518 ms | -28 |
| map_49 | 122 / 697 ms | 110 / 2497 ms | -12 |
| map_50 | 115 / 582 ms | 115 / 1543 ms | 0 |
| map_51 | 93 / 419 ms | 93 / 2619 ms | 0 |

Every final map reports `Solved=YES`, `active_boxes=0`, complete canonical AI
replay, zero car/box overlap, and zero replay invariant violations.

## Build And Flash

```text
Compiler: ARMCLANG V6.24
Target: nor_sdram_zf_dtcm_v6
Program Size: Code=540724 RO-data=46220 RW-data=1096 ZI-data=8926648
Result: 0 Error(s), 0 Warning(s)
AXF SHA-256: 16C52A32E5647AC14DECA81E10F0B0F9F2D3837BA7D378B1CB6275C98739AC5D
Flash: Erase Done / Programming Done / Application running
```

The trailing `RDDI-DAP Error` occurred after `Application running`, matching the
repository's established successful-flash interpretation.

## Verification

```text
Python unittest: 117/117 PASS
C++ host tests: 10/10 PASS
Applicable source guards: 6/6 PASS
git diff --check: PASS
```

The three `verify_*_target_entry_log.ps1` scripts require typed Semantic replay
IDs (`A-J` and `0-9`). Classic `$`/`.` replay is intentionally untyped, so those
scripts report `unparsed push`; the generic legacy guard can also see already
consumed Classic targets still present in diagnostic replay and report a false
crossing. They are not acceptance gates for this Classic capture. The capture
tool's Classic-aware replay invariant analysis is the applicable board check.

## Evidence

- `docs/verification/2026-08-09-map47-51/bounded-route-v1/`
- `docs/verification/2026-08-09-map47-51/bounded-route-v2-large-only/`
- `docs/verification/2026-08-09-map47-51/bounded-route-v3-beam3/`
- `docs/verification/2026-08-09-map47-51/bounded-route-v4-beam4/`
- `docs/verification/2026-08-09-map47-51/bounded-route-v5-dynamic-beam/`
- `docs/verification/2026-08-09-map47-51/bounded-route-v6-root-only/`
- `docs/verification/2026-08-09-map47-51/bounded-route-final/`
- `docs/verification/2026-08-09-map47-51/build-flash/bounded_route_final_build_20260809.log`
- `docs/verification/2026-08-09-map47-51/build-flash/bounded_route_final_flash_20260809.log`
