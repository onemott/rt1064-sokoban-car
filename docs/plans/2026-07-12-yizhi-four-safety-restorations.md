# Yizhi Four Safety Restorations Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 以 `88c7d50` 的 yizhi 覆盖态为唯一基线，等价恢复关卡自动选模、Pure Pursuit 物理删除、SDBG 分层日志和 DTCM 动态 heap 四项能力。

**Architecture:** 所有改动都以现有 yizhi 控制流为宿主，只增加外层编译门禁或删除已经不可达的休眠代码，不整文件替换、不回灌旧 main 的求解算法。内存布局只迁移 RTT heap 所在区域，保留当前 32KB ARM/MSP 栈、全部代码段和 SDRAM solver heap。

**Tech Stack:** ARMCLANG V6.24、Keil MDK、RT-Thread、C/C++、scatter file、FinSH/SDBG。

---

### Task 1: Restore level-based Phase 0 mode selection

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Steps:**
1. Add `PHASE0_AUTO_MODE_BY_LEVEL=1` with real-run and dry-run semantics documented.
2. Wrap only the current Phase 0 detection block; do not duplicate or move the current PreID/Phase 1 flow.
3. Select Classic for `g_auto_run_count==0`, Semantic for later real rounds, and map-truth mode for dry-run/SDBG.
4. Preserve the manual-pause handoff on the skipped path.
5. Verify the disabled branch retains the original Phase 0 block byte-for-byte inside `#else`.

### Task 2: Physically remove the remaining Pure Pursuit chain

**Files:**
- Modify: `Project/CODE/semantic_solver_port.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Steps:**
1. Remove `PathOffset`, smoothed-path declaration and PP executor declaration.
2. Remove the full compiled-out smoothing/PP implementation block.
3. Remove the PP runtime dispatch from `execute_plan_step_by_step()`.
4. Scan `Project/CODE` for `PP_ENABLED`, `PathPoint`, `PathOffset`, `pure_pursuit`, `MOTION_MODE_PURE_PURSUIT` and `pp_*`; require zero active matches.

### Task 3: Restore SDBG log controls

**Files:**
- Modify: `Project/CODE/maps.h`
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Steps:**
1. Define `SDBG_VERBOSE=0` and `SDBG_PERF_ALWAYS=1` next to `SDBG_ENABLED`.
2. Add obsolete `SDBG_MINIMAL_OUTPUT` compile-time guard.
3. Add `PERF_LOG` selection and route only final dry-run timing markers through it.
4. Verify current yizhi behavior remains trace-off and performance-marker-on.

### Task 4: Restore dynamic DTCM RTT heap

**Files:**
- Modify: `Project/MDK/scf/MIMXRT1064xxxxx_flexspi_nor.scf`
- Modify: `Project/CODE/semantic_solver_port.cpp`

**Steps:**
1. Compute `RTT_HEAP_SIZE` from remaining DTCM after RW data, ARM heap and 32KB ARM stack.
2. Place `RTT_HEAP` immediately after `ARM_LIB_STACK`.
3. Restore full OCRAM cache region and remove the fixed OCRAM-tail heap.
4. Move only yizhi's two new PreID reachability memo arrays from DTCM to cached OCRAM; preserve their types, capacities, constructors and access logic.
5. Compare linker maps to prove DTCM usage moves into OCRAM without changing the OCRAM/SDRAM bases or fixed solver-heap boundary.

### Task 5: Verification and integration

**Files:**
- Modify: `CHANGELOG.md`

**Steps:**
1. Run `git diff --check` and focused symbol/macro scans.
2. Check the four-item project checklist: decision values, helper inputs, global lifecycle, symmetric flow.
3. Run a forced ARMCLANG V6.24 Keil rebuild and require `0 Error(s), 0 Warning(s)`.
4. Record code/RO/RW/ZI sizes, AXF hash and map evidence.
5. Commit each logical restoration, fast-forward merge into `main`, and require both worktrees clean.

### Completion evidence

- [x] Level selection restored with the original Phase 0 flow retained under `#else`.
- [x] Pure Pursuit solver symbols and dispatch removed; `Project/CODE` scan reports zero matches.
- [x] `SDBG_VERBOSE=0` and `SDBG_PERF_ALWAYS=1` restored with final performance output routed through `PERF_LOG`.
- [x] Alternate compile gate (`PHASE0_AUTO_MODE_BY_LEVEL=0`, `SDBG_VERBOSE=1`, `SDBG_PERF_ALWAYS=0`) also rebuilds with `0 Error(s), 0 Warning(s)`.
- [x] Dynamic DTCM heap restored; final map reports `RTT_HEAP=182172 B`.
- [x] PreID memo arrays moved to cached OCRAM at `0x2023F000` and `0x20252D00`; OCRAM retains `101376 B` free.
- [x] ARMCLANG V6.24 forced rebuild: `Code=452212, RO=58220, RW=1044, ZI=2896876`, `0 Error(s), 0 Warning(s)`.
- [x] Final AXF SHA-256 including the latest separately committed user duct-fan value (`1500us`): `ABC39300575408752D2FD37C3CB01844887C99F33FDFC2C7E9B8CE7536E97A5E`.
- [ ] Board flash, FinSH/COM8 and real-car Classic/Semantic/Bomb regression are intentionally left to the user under the project test boundary.
