# IPS200PRO Alarm-Only Display Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Make IPS200PRO show only latched alarm details and reliably start the alarm display regardless of SWITCH2.

**Architecture:** A compile-time alarm-only branch creates one legal page and fourteen legal labels. The existing bounded event snapshot remains the producer/consumer boundary, while the legacy multi-page display remains available behind a structural switch.

**Tech Stack:** C/C++, RT-Thread, IPS200PRO widget API, Keil MDK ARMCLANG V6.24.

---

### Task 1: Add the structural switch

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`

1. Add and validate `IPS200PRO_ALARM_ONLY_ENABLED`.
2. Reject combinations with detail OFF or PWA ON.
3. Run `git diff --check`.

### Task 2: Create the single alarm page

**Files:**
- Modify: `Project/CODE/display_demo.c`

1. In alarm-only mode, initialize IPS200PRO in portrait mode and create only page 1.
2. Create labels 1-14, one 20-pixel row each, and leave them blank initially.
3. Render snapshot rows directly into labels; clear all labels after `alarm_display_clear`.
4. Keep `current_page` fixed to the alarm page and ignore ordinary page-switch requests.
5. Preserve the legacy table-host path under the switch-OFF branch.

### Task 3: Make alarm display independent of SWITCH2

**Files:**
- Modify: `Project/USER/src/main.c`

1. Start `display_demo()` unconditionally only in the alarm-only compile branch.
2. Preserve the existing SWITCH2/PWA branches byte-for-byte otherwise.
3. Verify no solver, motion, ISR, priority, stack, or period changes.

### Task 4: Document and verify

**Files:**
- Modify: `docs/buzzer-alarm-reference.md`
- Modify: `CHANGELOG.md`

1. Document the alarm-only screen and SWITCH2 bypass.
2. Build final ON configuration and record size/hash.
3. Build legacy display mode and detail OFF variants; require 0 errors and 0 warnings.
4. Restore final macros, run `git diff --check`, complete the four-item checklist, commit, and integrate into local `main`.
