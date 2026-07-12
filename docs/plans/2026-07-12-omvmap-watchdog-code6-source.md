# omvmap Watchdog And Code 6 Source Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Detect a stalled `omvmap` thread with a latched continuous buzzer alarm and expose the exact source of every code 6 event.

**Architecture:** The `omvmap` thread publishes a lock-free heartbeat and stage snapshot. A separate low-frequency watchdog thread detects heartbeat expiry and requests a highest-priority continuous alarm from the existing buzzer thread. Code 6 callers use a typed source API that records per-source counts and the latest trigger for shell inspection.

**Tech Stack:** RT1064, RT-Thread, ARMCLANG/Keil MDK, C/C++ firmware, FinSH/MSH.

---

### Task 1: Add buzzer alarm and code 6 diagnostics

**Files:**
- Modify: `Project/CODE/buzzer.h`
- Modify: `Project/CODE/buzzer.c`

1. Define the code 6 source enum and diagnostic snapshot.
2. Add a typed `buzzer_set_visual_data_fail(source)` entry that increments counters before selecting persistent digit 6.
3. Add a latched continuous-alarm API with priority above mailbox beeps and Morse playback.
4. Add `buzzer_status` and `buzzer_alarm_clear` MSH commands.
5. Run `git diff --check` and inspect all buzzer call sites.

### Task 2: Add independent omvmap watchdog

**Files:**
- Modify: `Project/CODE/serial_uart.c`

1. Publish `omvmap` heartbeat, stage and start state from the consumer thread.
2. Start a small independent watchdog thread after `omvmap` startup.
3. Detect only heartbeat expiry, latch long alarm, and log stage/age/thread state.
4. Extend `uart_status` with watchdog heartbeat and alarm context.
5. Verify UART silence and ABS staleness remain separate from thread-stall detection.

### Task 3: Route every code 6 trigger through a source

**Files:**
- Modify: `Project/CODE/serial_uart.c`
- Modify: `Project/CODE/motion_model.c`

1. Replace runtime ABS stale and handoff timeout calls with typed sources.
2. Replace VIS_GUIDE outer timeout, invalid snapshot and stale retry calls with typed sources.
3. Search for remaining direct `BUZZ_DIGIT_VISUAL_DATA_FAIL` setters; expect zero.

### Task 4: Document and verify

**Files:**
- Modify: `CHANGELOG.md`

1. Top-insert behavior, shell commands and board verification steps.
2. Run `git diff --check` and targeted source scans.
3. Force rebuild `Project/MDK/RT106X.uvprojx` with Keil and require `0 Error(s), 0 Warning(s)`.
4. Review the project four-item checklist before committing; this change adds no motion decision/profile branch or cross-thread consumable direction global.
5. Commit the design separately, then commit implementation and verification results.
