# Fast Solve Gate Fix Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Keep the `fast_solve` firmware and verification policy while making AI replay hashes unambiguous and restoring the repository default serial port to COM8.

**Architecture:** Preserve the existing regex-based replay parser and rebuild each parsed token in its original delimited grammar before hashing. Reuse that canonical text for final active-box and car-box overlap checks, with an extracted helper so the real pipeline is covered by unit tests.

**Tech Stack:** Python 3 `unittest`, pyserial, Keil MDK ARMCLANG V6.24.

---

### Task 1: Add failing regression tests

**Files:**
- Modify: `tests/test_fast_solve_verification.py`

**Step 1: Change the default-port assertion**

Assert that `sdbg_capture.build_parser()` defaults to `COM8`.

**Step 2: Add a coordinate-boundary collision test**

Build two valid one-frame AI replays whose only difference is `A@(1,11)` versus
`A@(11,1)`. Assert that their canonical text and SHA-256 values differ.

**Step 3: Add a real-pipeline invariant test**

Canonicalize a replay in which the car destination overlaps an active box. Feed
the canonical lines to both invariant helpers and require one overlap and one
active final box.

**Step 4: Run the focused tests and confirm failure**

Run: `python -m unittest tests.test_fast_solve_verification -v`

Expected: failures for COM12, the compact-token collision, and the missing final
active-box helper.

### Task 2: Implement delimited canonical tokens

**Files:**
- Modify: `scripts/sdbg_capture.py`

**Step 1: Rebuild parsed tokens with their original grammar**

Extend `_canonical_tokens` with a format string and emit:

```text
A@(row,col):on:v1:rA
*@(row,col)
0@(row,col):v1:r0
```

Do not change header, step, ordering, `none`, or `invalid` semantics.

**Step 2: Extract final active-box counting**

Add `count_active_boxes_in_final_frame(ai_lines)` and use it from `main()` instead
of keeping the regex inline. Preserve the `sdbg_info` fallback when no final AI
frame is available.

**Step 3: Restore COM8**

Set the parser default to `COM8`; explicit `--port COM12` remains supported.

**Step 4: Run focused tests**

Run: `python -m unittest tests.test_fast_solve_verification -v`

Expected: all tests pass.

### Task 3: Refresh or explicitly quarantine the old hash baseline

**Files:**
- Modify when evidence exists: `tests/fast_solve_ai_baseline.json`
- Modify: `scripts/verify_fast_solve.py`
- Test: `tests/test_fast_solve_verification.py`

**Step 1: Search for the original five-map AI replay text**

Use only raw `sdbg_ai all` output matching the recorded map/frame/move results.

**Step 2: Recompute hashes if raw evidence exists**

Run each raw replay through the new canonicalizer and write the resulting hashes.

**Step 3: Fail closed if raw evidence is unavailable**

Mark the existing hashes as legacy compact-schema values and make the verifier
report that a COM8 replay refresh is required. Do not relabel old hashes as new.

### Task 4: Align documentation

**Files:**
- Modify: `CHANGELOG.md`
- Modify: `Project/AGENTS.md`

Record that the repository default is COM8, historical COM12 results remain
historical evidence, and the delimited canonical format requires refreshed hashes.

### Task 5: Verify and commit

**Files:**
- Verify all modified files

**Step 1: Run Python verification**

Run:

```powershell
python -m unittest tests.test_fast_solve_verification -v
python -m compileall -q scripts tests
git -c core.whitespace=cr-at-eol diff --check
```

Expected: all pass.

**Step 2: Rebuild firmware**

Run the `nor_sdram_zf_dtcm_v6` full rebuild with ARMCLANG V6.24 and require
`0 Error(s), 0 Warning(s)`. Confirm `SDBG_ENABLED=1` remains unchanged.

**Step 3: Perform the project four-item review**

Confirm no firmware decision values, motion helper selection, cross-thread globals,
or solver branch symmetry changed. For the host tool, confirm all three token types
use the same parse-rebuild-hash flow.

**Step 4: Commit**

Commit the implementation as one focused fix after the plan commit.
