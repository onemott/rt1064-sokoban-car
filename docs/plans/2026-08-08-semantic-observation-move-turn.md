# Semantic Observation Move-Turn Concurrency Design

**Goal:** During Semantic observation travel, overlap one safe MOVE physical segment with the observation-facing TURN so the car normally reaches the observation point with its heading already ready.

**Selected architecture:** Keep `ActionType`, planning, and `execute_plan_step_by_step()` as the single executor. Observation callers pass an optional target into the existing executor. After MOVE optimization, any-angle rebuilding, and straight-run grouping, the executor selects the longest eligible MOVE run (earliest on ties). Eligibility requires the normal visual-guided path with pre-move ABS settling and anchoring; corner keep-speed odometry bypasses, PUSH/EXPLODE runs, Classic paths, return paths, and non-observation calls are excluded.

**Alternatives rejected:** A new TURN action would make planner actions and physical execution diverge and could be removed by MOVE compaction. Running a second thread would introduce shared PID ownership and cancellation races. Starting TURN only on the final approach is simpler but gives less time than selecting the longest anchored run.

**Motion contract:** The selected segment sets one segment-scoped physical heading target. `move_to_position_internal()` keeps the global-coordinate position loop active while switching the angle loop to TURN. The concurrent TURN has its own compile-time runtime MaxO limit, initially `3.0f`, without changing the existing standalone TURN limit or live PWA `tMO`. If combined translation and rotation exceed `MAX_WHEEL_RPM`, all four wheel targets are scaled by one common factor so the mecanum velocity direction is preserved.

**Completion and fallback:** Existing face-turn bias is prepared exactly once before the concurrent segment. At the observation point the existing blocking TURN remains as a residual convergence step, but it reuses the prepared target and does not apply the bias again. If no eligible anchored MOVE run exists, behavior stays fully serial. Failure and cancellation paths clear segment state before returning.

**Compile boundary:** `SEMANTIC_OBSERVE_MOVE_TURN_ENABLED=0` removes selection, request plumbing, concurrent PID mode, and wheel normalization branches, preserving the existing serial observation flow. Runtime logs use existing `SDBG_LOG` or `LOG_I` gates only.

**Verification:** Add source-contract regressions for the compile gate, longest anchored MOVE selection, odometry-bypass exclusion, independent MaxO, single bias preparation, residual fallback, and proportional wheel saturation. Run the focused/full Python suite, then Keil full rebuilds with the feature both disabled and enabled. Board acceptance remains user-owned.
