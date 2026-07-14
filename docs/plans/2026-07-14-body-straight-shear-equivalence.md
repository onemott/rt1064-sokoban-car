# Body Straight Shear Equivalence Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Replace the incorrect dominant-direction rotation with a physical-direction, per-axis shear while preserving all existing formal behavior when the bias gate is off and preserving the current `BODY_*_CORRECTION` model in every build.

**Architecture:** Keep the existing position-loop and manual command buffers in their legacy sign convention. Build a short-lived physical `FWD/LEFT` adapter inside the standard mecanum choke point, apply the shear there, convert back to the existing legacy representation before the untouched BODY divide path, and apply the matching inverse shear after the untouched BODY odometry multiply path.

**Tech Stack:** C, RT-Thread, ARMCLANG V6.24, Keil MDK, PowerShell, Git worktrees.

---

### Task 1: Capture the macro-off equivalence baseline

**Files:**
- Temporarily modify: `Project/CODE/motion_model.h:79-107`
- Build: `Project/MDK/RT106X.uvprojx`

**Step 1:** Record the final user configuration and confirm the worktree is clean.

**Step 2:** Temporarily set only the structural gates to:

```c
#define BODY_STRAIGHT_BIAS_CORRECTION_ENABLED (0)
#define OMNI_DIRECTION_EXPERIMENT_ENABLED     (0)
```

Do not change any BIAS, DISTANCE, BODY, PID, profile, FF, CC or MAX value.

**Step 3:** Run an ARMCLANG full rebuild with:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -r '.\Project\MDK\RT106X.uvprojx' -t 'nor_sdram_zf_dtcm_v6' -o "$env:TEMP\body-shear-baseline.log"
```

Expected: build log ends with `0 Error(s), 0 Warning(s)`.

**Step 4:** Archive the baseline log, `RT106X.map`, AXF hash, Program Size, and disassembly/object evidence for `apply_mecanum_kinematics()` and `update_position()` outside the repository.

**Step 5:** Restore the user's final gate values exactly and verify `git diff` returns to empty.

### Task 2: Establish the physical semantic adapter without behavior change

**Files:**
- Modify: `Project/CODE/motion_model.c:1847-2078`
- Modify: `Project/CODE/motion_model.h:79-107, 470`

**Step 1:** Under `#if BODY_STRAIGHT_BIAS_CORRECTION_ENABLED`, add a private planar type with unambiguous fields:

```c
typedef struct {
    float fwd;
    float left;
} PhysicalBodyPlanarVelocity;
```

**Step 2:** Under the same compile-time gate, add inline adapters:

```c
physical.fwd  = -legacy_vx;
physical.left = -legacy_vy;

legacy_vx = -physical.fwd;
legacy_vy = -physical.left;
```

**Step 3:** Only in the macro-on branch of `apply_mecanum_kinematics()`, convert legacy to physical and convert physical back before the existing BODY lines. In the macro-off branch, keep the current BODY statements directly, without declaring or calling the adapter. Keep these operations and their selector inputs structurally unchanged:

```c
vx = -vx / motion_body_fwd_correction(vx);
vy = -vy / motion_body_left_correction(vy);
```

**Step 4:** Mirror the same gated pure adapter in `pwa_planner_lf_target_pulse_from_body()`.

**Step 5:** Update only directly false choke-point comments. Explicitly document that `last_body_vx/vy` are legacy in the formal position path and that the physical adapter begins inside the mecanum helper.

**Step 6:** With the bias gate temporarily off, rebuild and compare against Task 1 before adding shear. Expected: same formal wheel-target instructions and no adapter type, state, call, branch or arithmetic in the compiled path.

### Task 3: Replace rotation state with per-axis shear state

**Files:**
- Modify: `Project/CODE/motion_model.c:1867-1975`
- Modify: `Project/CODE/motion_model.h:79-107, 728-731`

**Step 1:** Replace cached sine/cosine pairs with four cached tangent values in existing `SPEED_PID_DIR_FORWARD/BACKWARD/LEFT/RIGHT` order. Compute them once in `motion_body_straight_bias_init()`.

**Step 2:** Replace dominant-axis selection with two independent selectors based on the shear-input physical vector:

```c
long_dir = fwd > 0 ? FORWARD : (fwd < 0 ? BACKWARD : NONE);
lat_dir  = left > 0 ? LEFT : (left < 0 ? RIGHT : NONE);
```

**Step 3:** Pack both selected directions into one 32-bit atomic selection value. Replace `pending_direction/odometry_direction` with `pending_selection/odometry_selection`, initialized to identity.

**Step 4:** Implement the pure control shear:

```c
out.fwd  = in.fwd  - t_lat  * in.left;
out.left = in.left + t_long * in.fwd;
```

Return the packed selection without publishing it.

**Step 5:** Validate the selected transform before applying it. If tangent or determinant is not finite, the determinant is degenerate at float precision, or either shear output is NaN/Inf, return the entire input unchanged and return identity selection.

**Step 6:** Implement the inverse shear from an explicit packed selection:

```c
det = 1.0f + t_long * t_lat;
out.fwd  = (in.fwd + t_lat * in.left) / det;
out.left = (in.left - t_long * in.fwd) / det;
```

**Step 7:** Do not read `g_speed_pid_direction` in these helpers. Selection must follow the actual ramped physical request every 5ms.

### Task 4: Wire the shear into control, odometry, PWA and direct-wheel boundaries

**Files:**
- Modify: `Project/CODE/motion_model.c:1984-2078, 2152-2176`

**Step 1:** In `apply_mecanum_kinematics()`:

```text
legacy -> physical -> shear -> legacy -> existing BODY divide -> existing wheel matrix
```

Publish the returned selection only after the pure shear calculation.

**Step 2:** In `update_position()`, leave wheel inverse, `body=-inverse`, and both BODY multiply lines unchanged. Apply inverse shear after those lines and before encoder velocity publication/PoseObserver integration.

**Step 3:** Preserve the one-frame pipeline exactly:

```text
consume odometry_selection
apply inverse
promote pending_selection for next frame
```

Do not promote from any other call site.

The main-thread `update_motion_state()` call at move exit must publish its immediate wheel target and
pending selection inside one short interrupt-disabled critical section when the bias gate is on. Keep
the original direct call in the macro-off branch.

**Step 4:** In the PWA LF target mirror, apply the same pure physical shear but do not publish selection.

**Step 5:** Preserve `mecanum_apply_wheel_speed_rpm()`'s existing identity publication as a defensive action. Document that it currently has no live caller and does not by itself establish a future asynchronous direct-wheel odometry contract.

**Step 6:** Preserve `omega` byte-for-byte through the planar transform. Do not touch `current_position.z`.

**Step 7:** Preserve the existing compile-time safety rule: correction-on or experiment-on requires `PID_TUNING_SELECTED_MODE_NONE`. KEY4 remains outside this build combination and is not claimed to be covered by the direct-wheel identity helper.

### Task 5: Align documentation with the accepted semantics

**Files:**
- Modify: `Project/CODE/motion_model.h:79-107, 313-347, 470`
- Modify: `Project/CODE/motion_model.c:1977-2045, 2460-2509`
- Modify: `docs/plans/2026-07-14-four-direction-formal-motion-bias-design.md:1-130`
- Modify: `docs/plans/2026-07-14-four-direction-formal-motion-bias.md:1-105`

**Step 1:** Replace all “rotate/rotation” descriptions for BODY straight bias with “per-axis shear/exact inverse shear”.

**Step 2:** Remove the reference to `move_omnidirectional()` as the authority for angle sign. State the user-confirmed physical FWD-to-LEFT convention directly.

**Step 3:** Mark the old formal-bias design and plan as superseded by the new documents. Do not rewrite unrelated historical decisions.

**Step 4:** Add a clear warning beside the legacy segment speed-direction helper: its current calibrated behavior is preserved and it must not be reused as the per-tick physical bias selector.

**Step 5:** Keep all user values unchanged: LEFT=-30 degrees, four distances=200cm, first departure=35cm.

### Task 6: Perform static and build verification

**Files:**
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/CODE/motion_model.h`
- Verify: `Project/USER/src/main.c`
- Build: `Project/MDK/RT106X.uvprojx`

**Step 1:** Run `git diff --check`.

**Step 2:** Run targeted `rg` checks proving:

- no dominant-axis bias selector remains;
- no `cos_value` main-axis rotation remains;
- `t_long/t_lat` are selected independently from physical input signs;
- BODY helper definitions and calls remain;
- inverse shear is after BODY multiply and before PoseObserver;
- `omega`, ABS and `g_speed_pid_direction` do not enter shear helpers;
- only odometry consumption promotes pending selection.
- correction-off contains no physical adapter/shear symbol, state, call or branch;
- comments state that wheel saturation breaks the unsaturated linear-model guarantee.

**Step 3:** Complete the project four-item checklist:

1. Decision values: physical direction table and shear signs are correct.
2. Helper selection: per-tick bias does not consume the legacy segment helper.
3. Global residue: packed pending/odometry selection initializes to identity and direct-wheel bypass clears pending identity.
4. Flow symmetry: FWD/BACK/LEFT/RIGHT and fallback retain one shared experiment/control structure.

**Step 4:** Temporarily set both gates off and full rebuild. Compare Program Size and relevant generated code with Task 1. Restore final user values afterward.

**Step 5:** Build the final user configuration: correction on, experiment on, LEFT=-30, distances=200cm. Expected: `0 Error(s), 0 Warning(s)`.

**Step 6:** Temporarily set experiment on/correction off and verify the intended compile-time `#error`; restore final user configuration and rebuild once more.

**Step 7:** Confirm final source values and `git status` before documentation/commit.

### Task 7: Update changelog, commit and merge

**Files:**
- Modify: `CHANGELOG.md`
- Create: `docs/实验日志/20260714/body-straight-shear/README.md`

**Step 1:** Add a top changelog entry covering root cause, equivalence boundary, shear formulas, BODY deferral, build evidence and required board tests.

**Step 2:** Archive build summaries, source checks, four-item checklist and board-test procedure in the experiment log. Do not store temporary AXF/object artifacts.

**Step 3:** Stage only intended source/docs plus the already committed user configuration ancestry. Review `git diff --cached`.

**Step 4:** Commit the implementation with `❗EXCEPTION❗` because the user-authorized bias model consumes the existing BIAS tuning values. Mention that no coefficient value changed.

**Step 5:** Verify the feature branch is clean and contains the config, design and implementation commits in order.

**Step 6:** Fast-forward `main` to the feature branch, verify branch parity, and do not push unless explicitly requested.
