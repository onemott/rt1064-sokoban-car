# Map And ABS Pose Initialization Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Keep the character-map player cell as solver-only state and seed the physical pose exactly from a fresh, map-consistent continuous ABS snapshot before every formal solve.

**Architecture:** Map parsing becomes side-effect free with respect to `current_position` and `PoseObserver`. The start-zone handoff owns the accepted map player cell and requires a later fresh ABS snapshot. When the MCU-derived cell matches the accepted `@`, the existing path is used; on an otherwise valid mismatch, the cached map `@` is reanchored to the ABS-derived cell, the solver discrete start is synchronized, and the same continuous ABS snapshot performs the only pre-solver physical pose reset. Automatic mode no longer re-takes a valid map for this recoverable mismatch; manual KEY4 uses the same fallback.

**Tech Stack:** RT1064, RT-Thread, C/C++, ARMCLANG V6.24, Keil MDK, UART8 MAP/ABS protocol.

---

### Task 1: Make Map Parsing Solver-Only

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp:2334`
- Modify: `Project/CODE/semantic_solver_port.cpp:18694`
- Modify: `Project/CODE/semantic_solver_port.h:309`
- Modify: `Project/CODE/serial_uart.c:672`

**Step 1: Record the failing source invariant**

Run:

```powershell
rg -n "set_current_position_from_grid\(r, c\)|semantic_init_pos_from_map" Project/CODE/semantic_solver_port.cpp Project/CODE/semantic_solver_port.h Project/CODE/serial_uart.c
```

Expected before the fix: two physical grid-reset call sites in `semantic_solver_port.cpp` and the old ambiguous helper name.

**Step 2: Remove physical side effects from `SemanticSolver::parse_map()`**

Keep `player = pos`; remove `set_current_position_from_grid(r, c)`. Do not change boxes, targets, bombs, walls, planning, or executor behavior.

**Step 3: Rename and narrow the pre-solver helper**

Rename `semantic_init_pos_from_map()` to `semantic_init_solver_position_from_map()`. It may update only `solver_current_row/solver_current_col`; it must not write `current_position`, reset `PoseObserver`, or alter motion flags.

**Step 4: Verify the parser invariant**

Run:

```powershell
rg -n "set_current_position_from_grid\(r, c\)" Project/CODE/semantic_solver_port.cpp
rg -n "semantic_init_(pos|solver_position)_from_map" Project/CODE/semantic_solver_port.cpp Project/CODE/semantic_solver_port.h Project/CODE/serial_uart.c
```

Expected: the first command has no matches; all declarations and calls use the solver-only name.

### Task 2: Make Fresh ABS The Single Formal Pose Seed

**Files:**
- Modify: `Project/CODE/serial_uart.c:149`
- Modify: `Project/CODE/serial_uart.c:1867`
- Modify: `Project/CODE/serial_uart.c:2084`
- Modify: `Project/CODE/serial_uart.c:2137`
- Modify: `Project/CODE/serial_uart.c:2207`
- Modify: `Project/CODE/serial_uart.c:2344`
- Modify: `Project/CODE/serial_uart.h:96`

**Step 1: Store the accepted map player cell**

Add start-zone-owned 0-based row/column, validity, and ABS sequence-floor state. Populate them from the accepted map `@`; clear them in restart, new-round, failure, and map-reacquire paths so no later level inherits stale state.

**Step 2: Add a shared readiness result**

Expose a small `StartZoneSolverPoseStatus` API in `serial_uart.h`. The API reads a committed ABS snapshot, requires it to be newer than the accepted-map floor, applies the existing freshness checks, verifies `snapshot.car_row/car_col` against the accepted map cell, and calls `set_current_position_from_abs_grid()` only on success.

**Step 3: Gate automatic solve startup and recover a valid mismatch**

In `start_zone_wait_fresh_abs_and_solve_thread_entry()`, consume each new ABS sequence once. Start `solve_now()` only after the ABS freshness check succeeds. If its rounded derived cell differs from the accepted map `@`, rewrite only the cached player marker through the semantic solver owner, preserve all walls/boxes/targets, synchronize the solver discrete start, and continue with the same continuous ABS pose seed without a new camera map request. Missing/stale ABS, an invalid cache, or a wall target remain on the existing 30-second safe retry/reacquire path.

**Step 4: Preserve the NOMAP fallback explicitly**

Keep the existing fixed empty-map center only as a named fallback when no fresh ABS exists before departure. Do not route valid maps through that fallback.

**Step 5: Verify control ownership**

Run:

```powershell
rg -n "set_current_position_from_(grid|abs_grid)" Project/CODE/serial_uart.c Project/CODE/semantic_solver_port.cpp
```

Expected: valid-map physical initialization is ABS-only; a grid reset remains only in the explicit NOMAP fallback.

### Task 3: Gate Manual KEY4 With The Same Pose Contract

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp:1880`

**Step 1: Check readiness before changing manual state**

Call the shared start-zone pose API after the cache/busy guards and before setting `RUNNING`, clearing `g_manual_launch_ready`, or toggling angle flags.

**Step 2: Keep failures retryable**

For missing, stale, pre-map, or cell-mismatched ABS, return a distinct negative result while preserving `MAP_READY` and `g_manual_launch_ready`. Use only the existing `SDBG_LOG` gate for solver diagnostics.

**Step 3: Verify branch symmetry**

Confirm both stepwise debug and normal manual starts pass through the same helper before `semantic_solve_openmv_path()`.

### Task 4: Validate And Commit

**Files:**
- Modify: `CHANGELOG.md`
- Verify: `Project/MDK/Objects/RT106X.build_log.htm`

**Step 1: Run static checks**

```powershell
git diff --check
rg -n "set_current_position_from_grid\(r, c\)" Project/CODE/semantic_solver_port.cpp
rg -n "semantic_init_pos_from_map" Project/CODE
```

Expected: no whitespace errors and no obsolete physical parser reset/name.

**Step 2: Audit forbidden changes**

Confirm no motion parameter, coefficient, profile, PID, correction, maximum, port, color, or feature-gate value changed.

**Step 3: Complete the four-item project checklist**

- [ ] Decision values: all stored map/ABS coordinates use 0-based row/column consistently; physical ABS remains 1-based float before multiplying by grid units.
- [ ] Helper selection: no profile, bucket, direction, or virtual-heading helper changes.
- [ ] Global residue: accepted-map cell and sequence-floor state are cleared on every restart/failure/reacquire boundary.
- [ ] Flow symmetry: automatic, stepwise manual, and normal manual starts all apply the same readiness contract before solve; NOMAP alone retains its explicit fallback.
- [ ] Mismatch fallback: automatic and both manual KEY4 paths reanchor only the cached `@`, use the same continuous ABS frame for pose seeding, and do not request `REMAP` for a recoverable mismatch.

**Step 4: Build the only Keil target**

Run the repository's ARMCLANG V6.24 build for `nor_sdram_zf_dtcm_v6` and require `0 Error(s), 0 Warning(s)` in `Project/MDK/Objects/RT106X.build_log.htm`.

**Step 5: Commit atomically**

Stage only the plan, source/header changes, changelog entry, and intended Keil build evidence. Commit with a conventional `fix(pose):` message.
