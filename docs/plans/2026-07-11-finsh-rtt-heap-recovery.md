# FinSH RTT Heap Recovery Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Restore FinSH serial interaction after the solver migration without changing solver performance, correctness, thread stacks, priorities, or memory ownership.

**Architecture:** The ARM linker stack and the RT-Thread main-thread stack are independent allocations. Keep the 96KB RT-Thread main stack intact, reduce only the duplicated `ARM_LIB_STACK` reservation from 96KB to a conservative 32KB, and return 64KB to the DTCM-backed `RTT_HEAP` so the existing 48KB tshell thread can be created normally.

**Tech Stack:** RT1064, RT-Thread, FinSH/MSH, Keil MDK ARMCLANG V6.24, J-Link, pyserial, COM8.

---

## 1. Confirmed Cause

- The current sdbg build reserves 104,744 bytes for `RTT_HEAP`.
- RT-Thread allocates the 98,304-byte main-thread stack from `RTT_HEAP`, leaving only about 6KB.
- FinSH can allocate its small shell object, but `rt_thread_create()` cannot allocate the 49,152-byte tshell stack and returns `RT_NULL`.
- Changing `FINSH_THREAD_PRIORITY` from 21 to 5 did not restore interaction, so scheduling priority is not the cause.
- Commit `56aac1f` increased both `RT_MAIN_THREAD_STACK_SIZE` and linker `ARM_LIB_STACK` to 96KB for the old recursive v30 solver. The v30 recursion was removed by `fb3fdc0`; only the RT-Thread main stack still needs its retained 96KB budget.

## 2. Safety Boundary

The implementation must not change:

- `RT_MAIN_THREAD_STACK_SIZE=98304`
- `FINSH_THREAD_STACK_SIZE=49152`
- `FINSH_THREAD_PRIORITY=21`
- solver caches, static tables, code placement, or DTCM/OCRAM/SDRAM section ownership
- SDRAM memheap boundaries or initialization order
- solver fallback allocation behavior
- any motion, solver, protocol, or tuning parameter

The only production behavior change is that FinSH can create tshell again. Solver code and data addresses outside the released linker-stack reservation must remain unchanged.

## 3. Implementation

**Files:**

- Modify: `Project/MDK/scf/MIMXRT1064xxxxx_flexspi_nor.scf`
- Modify: `CHANGELOG.md`

**Step 1: Restore a dedicated ARM/MSP budget**

Change the active v6 scatter default from:

```c
#define Stack_Size 0x18000
```

to:

```c
#define Stack_Size 0x8000
```

Update the nearby comment to state that `ARM_LIB_STACK` is for startup/MSP/interrupt context and is independent of the heap-allocated RT-Thread main stack.

**Step 2: Record the change**

Add a top-entry changelog item with the cause, exact memory-layout effect, and completed validation results.

## 4. Build And Layout Verification

**Step 1: Full rebuild**

Run from `Project/MDK`:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -r RT106X.uvprojx -o "$env:TEMP\finsh-heap-rebuild.log"
```

Expected: target `nor_sdram_zf_dtcm_v6`, `0 Error(s), 0 Warning(s)`.

**Step 2: Inspect the linked image**

```powershell
& 'D:\UniSoftware\Keil_v5\Arm\ARMCLANG\bin\fromelf.exe' --text -a Objects\RT106X.axf > "$env:TEMP\finsh-heap-fromelf.txt"
```

Required checks:

- `ARM_LIB_STACK` is 32,768 bytes.
- Clean default configuration `RTT_HEAP` grows by exactly 65,536 bytes, from 105,560 to 171,096 bytes.
- The user sdbg configuration with `RTT_LOG_ENABLED=1` grows from 104,744 to 170,280 bytes.
- The quiet timing configuration with `RTT_LOG_ENABLED=0` has 170,300 bytes of `RTT_HEAP`.
- SDRAM code regions, DTCM solver static tables, OCRAM tables, and SDRAM solver-heap boundaries do not move.
- The remaining DTCM heap after main + tshell bare stacks is about 22KB, so the existing 64KB solver thread continues to fall back to the registered SDRAM heap instead of changing allocation class.

## 5. Board Verification

**Step 1: Use the existing sdbg experiment configuration**

- `SDBG_ENABLED=1`
- `SDBG_PERF_ALWAYS=1`
- `RTT_LOG_ENABLED=0` for timing runs
- `BUZZER_MORSE_ENABLE=0`

These switches are experiment-only and are not part of this fix.

**Step 2: Flash**

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -f RT106X.uvprojx -o "$env:TEMP\finsh-heap-flash.log"
```

Required markers: `Programming Done` and `Application running`. A later `RDDI-DAP Error` is non-fatal.

**Step 3: Verify COM8 at 115200 baud**

Required observations:

1. Enter produces `msh>`.
2. `list_memheap` shows a live system heap and registered SDRAM memheap.
3. `list_thread` shows both `main` and `tshell` alive with priority 21 for tshell.
4. `sdbg_list` returns the map inventory.
5. `sdbg_load 19` reaches `Use 'sdbg_solve'`.
6. `sdbg_solve` reaches `Solve ended` without allocation failure or correctness regression.

## 6. Reusable Sdbg Procedure

For later algorithm experiments:

1. Keep FinSH priority at its production value 21. Do not use priority changes as a memory-allocation workaround.
2. Build and flash explicitly before capture; `scripts/sdbg_capture.py` only owns the serial interaction and log archive stage.
3. Use `RTT_LOG_ENABLED=0` for elapsed-time measurements because verbose serial output adds several seconds at 115200 baud.
4. Compare solver performance using the established frame-postprocess benchmark and same-build repetitions; do not compare absolute dry-run elapsed values across different link layouts.
5. Archive each experiment under `docs/实验日志/YYYYMMDD/` with firmware commit/configuration, build size, map logs, correctness summary, and comparison baseline.

## 7. Rollback

Revert the single scatter-file change to restore `Stack_Size=0x18000`. No source, algorithm, heap-registration, or tuning rollback is required.

## 8. Completed Verification (2026-07-11)

- Same-source A/B full rebuilds both produced `Code=399492, RO=31228, RW=1060, ZI=2621404` and `0 Error(s), 0 Warning(s)`.
- The two linker maps differed in only 14 lines, all belonging to `RW_m_data` capacity, `ARM_LIB_STACK`, or `RTT_HEAP`. `sdram_heap` stayed at `0x2003cfa8`; OCRAM and SDRAM execution regions were unchanged.
- Default `RTT_HEAP` changed exactly from `0x19c58` (105,560) to `0x29c58` (171,096) bytes.
- Quiet sdbg full rebuild produced `Code=408580, RO=38732, RW=1068, ZI=2621396`, `RTT_HEAP=170300`, and `0 Error(s), 0 Warning(s)`.
- Flash reported `Programming Done` and `Application running`; the later `RDDI-DAP Error` was non-fatal.
- COM8 showed `main` with a 96KB stack and `tshell` running at priority 21 with a 48KB stack. System heap was 170,300 bytes with 9,100 bytes available after thread creation.
- `sdbg_list` returned all 20 maps. Map 20 completed with `Solve ended`, 61 replay frames, 60 moves, and no OOM or correctness error.
- SDRAM memheap remained fixed at `0x80800000-0x81e00000`; the map 20 solve raised its peak use to 379,188 bytes, confirming solver working allocations still use SDRAM.
- The final main-worktree user configuration rebuilt with `Code=417164, RO=51100, RW=1072, ZI=2621392`, `RTT_HEAP=170280`, and `0 Error(s), 0 Warning(s)`; after reflashing, COM8 again showed tshell running at priority 21 and returned all 20 sdbg maps.
