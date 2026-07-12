# IPS200PRO Alarm Display Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Build a compile-time removable, latched IPS200PRO alarm detail page with code 8 source diagnostics and no IPS_PHONE alarm output.

**Architecture:** `buzzer.c` owns a bounded typed alarm-event history; `display_demo.c` is the only IPS200PRO writer and renders a dedicated fixed-row page. `BUZZER_IPS200PRO_DETAIL_ENABLED=0` replaces all detail hooks with compile-time no-ops or the original direct code-8 setter.

**Tech Stack:** C/C++, RT-Thread, ARMCLANG V6.24, IPS200PRO widget API, Keil MDK.

---

### Task 1: Add the compile-time contract

**Files:**
- Modify: `Project/CODE/project_compile_switches.h`
- Modify: `Project/CODE/buzzer.h`

1. Add `BUZZER_IPS200PRO_DETAIL_ENABLED` with 0/1 validation.
2. Define code-8 source IDs and the ON-only event snapshot API.
3. In OFF mode, map `buzzer_set_system_fault(source)` directly to `buzzer_set_persistent_error(BUZZ_DIGIT_SYSTEM_FAULT)`.
4. Run `git diff --check`.

### Task 2: Add typed alarm history

**Files:**
- Modify: `Project/CODE/buzzer.c`

1. Add a 14-row FIFO, generation counter, snapshot reader and fixed short-text formatter under the macro.
2. Record code 0-9 at the central Morse entry points, while code 6 and code 8 use their typed source wrappers to avoid duplicate generic rows.
3. Record omvmap continuous alarm before the physical-output gate.
4. Export `alarm_display_clear` only when the detail macro is ON.
5. Verify the OFF preprocessor branch contains no event state.

### Task 3: Split all code-8 producers

**Files:**
- Modify: `Project/CODE/serial_uart.c`
- Modify: `Project/CODE/WIFI_SPI.c`
- Modify: `Project/CODE/zf_device_imu963ra.c`
- Modify: `Project/CODE/zf_device_imu963ra_b.c`

1. Replace all eight direct `BUZZ_DIGIT_SYSTEM_FAULT` setters with the matching typed source.
2. Search for remaining direct setters; expect only the OFF macro definition and generic implementation.
3. Preserve existing logs, recovery and control flow byte-for-byte around each setter.

### Task 4: Build the locked IPS200PRO page

**Files:**
- Modify: `Project/CODE/display_demo.c`
- Modify: `Project/CODE/zf_device_ips200pro.c`
- Modify: `Project/CODE/zf_device_ips200pro.h`

1. Add one ON-only reserved diagnostic page and 14 reserved labels without changing `MAX_ID_*` or existing page IDs.
2. Save the prior page on first alarm, switch without animation, and update only when the event generation changes.
3. Keep the page locked while history is nonempty; defer ordinary page-switch requests.
4. On clear, return to the saved/requested page and resume existing updates.

### Task 5: Remove IPS_PHONE alarm output and document behavior

**Files:**
- Modify: `Project/CODE/serial_uart.c`
- Modify: `docs/buzzer-alarm-reference.md`
- Modify: `CHANGELOG.md`

1. Delete the code-6 IPS_PHONE formatter and `ipsPhone_try_show()` call.
2. Add code-8 S1-S8 and IPS200PRO page/clear/macro behavior to the reference table.
3. Add a top changelog entry with performance boundaries.

### Task 6: Verify ON/OFF builds

**Files:**
- Temporarily modify then restore: `Project/CODE/project_compile_switches.h`

1. Rebuild default ON with Keil ARMCLANG; require 0 errors and 0 warnings.
2. Set detail macro OFF and rebuild; require 0 errors and 0 warnings.
3. Inspect AXF/map; OFF must not contain `alarm_display_clear`, `buzzer_alarm_display`, or the page title.
4. Restore ON and rebuild the final AXF.
5. Run `git diff --check`, the four-item project checklist, commit, and merge to `main`.
