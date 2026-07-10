# Remove Unused PATH Transports Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Stop generating or sending PATH preview frames over UART8 and WiFi without changing the formal solver, motion execution, map transport, or other protocols.

**Architecture:** Keep `semantic_solve_openmv_path()` and its `omvpath` worker because they own the real solve-and-execute flow. Remove the optional path-capture mechanism and both PATH encoders; remove the unreferenced `omvpathw` WiFi solve worker and public entry point, while preserving the independent MAP WiFi preview API.

**Tech Stack:** C/C++, RT-Thread, ARMCC/Keil MDK, repository-wide static reference checks.

---

### Task 1: Remove PATH-only solver state

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Step 1:** Remove `set_path_capture`, `path_capture`, and the two conditional capture blocks.

**Step 2:** Verify that replay capture and solver execution remain unchanged with:

```powershell
rg -n "path_capture|set_path_capture" Project/CODE
```

Expected: no matches.

### Task 2: Remove both PATH send chains

**Files:**
- Modify: `Project/CODE/semantic_solver_port.cpp`
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/serial_uart.c`
- Modify: `Project/CODE/fault_monitor.h`

**Step 1:** Delete `openmv_send_path`, `wifi_send_path`, the unused LCD helper, `openmv_path_wifi_thread_entry`, and `semantic_solve_openmv_path_wifi`.

**Step 2:** In the formal `omvpath` worker, retain constructor, `solve()`, result handling, destructor, busy-state cleanup, and all diagnostics except the obsolete PATH-send breadcrumb.

**Step 3:** Remove stale declarations and the obsolete breadcrumb enum value.

### Task 3: Verify behavior boundaries

**Files:**
- Verify: `Project/CODE/semantic_solver_port.cpp`
- Verify: `Project/CODE/semantic_solver_port.h`
- Verify: `Project/CODE/serial_uart.c`
- Verify: `Project/CODE/fault_monitor.h`

**Step 1:** Prove all PATH frames and WiFi worker references are gone:

```powershell
rg -n "PATH:N=|#PATH#|openmv_send_path|wifi_send_path|omvpathw|semantic_solve_openmv_path_wifi|path_capture" Project phone-debugger openartplus_map openartplus_class --glob "!__sdbg_repro/**"
```

Expected: no live-code matches.

**Step 2:** Prove formal solve and unrelated transports remain:

```powershell
rg -n "semantic_solve_openmv_path|solver->solve|openmv_uart8_send|wifi_spi_send_map" Project/CODE
```

Expected: the `omvpath` solve worker and non-PATH UART8/WiFi call sites remain.

**Step 3:** Inspect `git diff --check`, the complete diff, and attempt the repository-supported build if the Keil toolchain is available. Board testing remains the user's responsibility under `AGENTS.md`.
