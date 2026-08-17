# map_14 route audit - 2026-08-13

## Conclusion

The current `map_14` Classic replay is not unnecessarily detouring under the
firmware's current legal-action, collision, and grid-distance model. Its route
uses 19 replay actions and 39 vehicle grid steps, completes all four boxes, and
has no replay safety violation.

The visually long middle transfer is necessary in the selected solution. After
finishing the two lower targets, the car travels from `(8,6)` through
`(5,8)`, `(1,8)`, and `(1,6)` to the push stance at `(3,6)`. The walls and box
support requirements prevent the apparent direct approach.

## General A/B experiment

No map name, coordinate, expected path, or recorded action was used in the
production decision. The experiment changed the uniform Classic search budget:

- complete joint sequencing covered four live tasks instead of three;
- bounded suffix search started immediately above the exact budget.

This makes the four-box state enumerate the box/target assignment and task
order completely under the existing subtask planner.

| Sample | Baseline distance / time | Exact-4 distance / time | Result |
| --- | ---: | ---: | --- |
| directed `map_14` | 39 / 166 ms | 39 / 544 ms | Identical canonical replay |
| fixed random `map_10` | 42 / 551 ms | 40 / 1151 ms | 2 steps shorter, 600 ms slower |

The experiment gives `map_14` no route benefit and increases its solve time by
378 ms. It also roughly doubles the fixed random sample's solve time. Because
the requested route does not improve and the uniform change affects other
inputs, the experiment was rejected and fully reverted.

## Final firmware

The original production search policy was rebuilt and flashed after the A/B
experiment. The final AXF SHA-256 is
`4D2CA7901AEA30D6FC5944D0AA8AE65191555C9CF473892C8A1E7A9E98A203D6`,
identical to the pre-experiment baseline artifact.

ARMCLANG V6.24 full rebuild:

```text
Code=564924 RO-data=35908 RW-data=1100 ZI-data=8926644
0 Error(s), 0 Warning(s)
```

Flash log:

```text
Erase Done. Programming Done. Application running ...
RDDI-DAP Error
Flash Load finished
```

The trailing probe error occurred after the application-running marker and is
classified according to the repository's established flash acceptance rule.

Final COM12 at 115200 dry-run, fixed order `map_14,map_10`:

| Sample | Solved | Active boxes | Distance | Time | Replay violations |
| --- | --- | ---: | ---: | ---: | ---: |
| directed `map_14` | YES | 0 | 39 | 168 ms | 0 |
| fixed random `map_10` | YES | 0 | 42 | 542 ms | 0 |

Both final canonical replay hashes equal their pre-experiment hashes. The
firmware registers the shell commands as `sdbg_*`; no `adbg` command is present
in the current source, so the board check used `sdbg_load`, `sdbg_solve`,
`sdbg_info`, and `sdbg_ai all`. These commands run the solver in `dry_run` and
do not start vehicle motion.

## Host verification

- solver Python tests: 118 passed;
- C++ host tests: 12 passed;
- motion S-curve C test: passed;
- core source guards: 8 passed;
- `git diff --check`: passed.

The repository-wide Python discovery also reported one pre-existing control
contract mismatch: the current user motion parameter table contains 16 copies
of the conservative wheel PID tuple while the old test expects 32. The solver
suite is fully green, and no motion parameter was changed for this audit.

## Evidence layout

- `baseline_20260813_194537/`: pre-experiment board capture;
- `experiment-exact4/`: experimental build, flash, and board capture;
- `final-restored/`: reverted production build, flash, identity, and final board capture.
