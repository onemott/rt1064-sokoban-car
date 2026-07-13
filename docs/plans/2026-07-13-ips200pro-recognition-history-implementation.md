# IPS200PRO Recognition History Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Make accepted object and digit recognition results appear on the current IPS200PRO alarm page in one non-overlapping chronological history.

**Architecture:** Extend the existing interrupt-protected alarm display snapshot into a shared display-event snapshot. UART4 and UART5 append typed recognition events only after a valid pending `RES:ID` is accepted; the existing display thread remains the sole IPS200PRO writer and renders the latest fourteen events.

**Tech Stack:** C, RT-Thread, IPS200PRO widget API, Keil MDK ARMCLANG V6.24.

---

### Task 1: Extend the display event contract

**Files:**
- Modify: `Project/CODE/buzzer.h`
- Modify: `Project/CODE/buzzer.c`

**Step 1:** Add object and digit recognition event kinds plus a public append API that accepts the typed event kind and one validated ID character.

**Step 2:** Reuse `buzzer_alarm_display_record()` as the single FIFO insertion point so alarms and recognition results share one interrupt-protected order and one generation counter.

**Step 3:** Format recognition rows as `物体识别: X` and `数字识别: X`; reject invalid kind/ID pairs in the public API.

**Step 4:** Keep the public append API as a no-op macro when `IPS200PRO_ALARM_ONLY_ENABLED=0` or `BUZZER_IPS200PRO_DETAIL_ENABLED=0`, then run `git diff --check`.

### Task 2: Connect accepted UART recognition results

**Files:**
- Modify: `Project/CODE/serial_uart.c:805`
- Modify: `Project/CODE/serial_uart.c:957`

**Step 1:** After UART4 accepts `0-9`, append a digit display event before notifying the semantic solver.

**Step 2:** After UART5 accepts `A-J`, append an object display event before notifying the semantic solver.

**Step 3:** Confirm `N`, `NONE`, stale sequence, unsolicited response, invalid CRC and unsupported ID paths contain no append call.

**Step 4:** Confirm the existing phone IPS history, semantic notification, snapshots, ACKs and request-state clearing remain in the same control-flow branches.

### Task 3: Document the mixed single-page contract

**Files:**
- Modify: `docs/buzzer-alarm-reference.md`
- Modify: `CHANGELOG.md`

**Step 1:** Replace alarm-only wording with the exact alarm-plus-recognition behavior while preserving that no normal dashboard/PID pages are created.

**Step 2:** Document the latest-fourteen FIFO, row formats, accepted-ID rules and whole-page clear semantics.

**Step 3:** Add a top CHANGELOG milestone with scope and verification evidence.

### Task 4: Verify compile-time variants and commit

**Files:**
- Verify: `Project/CODE/project_compile_switches.h`
- Verify: `Project/MDK/RT106X.uvprojx`

**Step 1:** Run `git diff --check` and targeted `rg` scans for the two valid append sites and excluded negative-result paths.

**Step 2:** Rebuild the final configuration with `D:\UniSoftware\Keil_v5\UV4\UV4.exe -r Project\MDK\RT106X.uvprojx -o <temporary-log>` and require `0 Error(s), 0 Warning(s)`.

**Step 3:** Temporarily set `IPS200PRO_ALARM_ONLY_ENABLED=0`, rebuild, restore the file, and require `0 Error(s), 0 Warning(s)`.

**Step 4:** Temporarily set both IPS200PRO display switches to `0`, rebuild, restore the file, and require `0 Error(s), 0 Warning(s)`.

**Step 5:** Complete the project four-item checklist, verify the worktree is clean except intended files, and commit the implementation atomically.
