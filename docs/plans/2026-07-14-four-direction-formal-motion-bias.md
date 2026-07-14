# Four-Direction Formal Motion Bias Implementation Plan

> **Superseded:** The dominant-direction rotation tasks in this plan are replaced by
> [`2026-07-14-body-straight-shear-equivalence.md`](2026-07-14-body-straight-shear-equivalence.md).
> The KEY5 distance experiment remains valid; use the newer plan for implementation and verification.

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Replace the timed KEY5 bypass with a distance-based formal-motion calibration flow and apply its four body-direction bias angles symmetrically to command generation and odometry.

**Architecture:** The experiment generates a body-relative continuous position target and reuses the formal MOVE profile, position loop, HOLD, ramp, and speed-direction selection. A separate compile-time correction gate rotates every standard body-velocity command before mecanum command scaling and applies the inverse rotation after odometry scaling; its PWA target mirror uses the same forward transform, while direct wheel-RPM diagnostics remain excluded. A separate experiment gate owns KEY5 only during calibration.

**Tech Stack:** C, RT-Thread, RT1064/ARMCLANG V6.24, Keil MDK, PowerShell structural checks.

---

### Task 1: Replace the tuning surface

**Files:**
- Modify: `Project/CODE/motion_model.h:79-135`

**Step 1:** Add `BODY_STRAIGHT_BIAS_CORRECTION_ENABLED`, default `0`.

**Step 2:** Replace four `SPEED`, four `DURATION_MS`, and four experiment bias macros with four independent `DISTANCE_CM` macros plus four `BODY_STRAIGHT_*_BIAS_DEG` macros.

**Step 3:** Document the two-stage workflow: both gates on for calibration; experiment off and correction on for task deployment.

**Step 4:** Reject experiment-on/correction-off at compile time; retain the existing POSITION_LOOP and ENABLE_DEPART conflict guards.

**Step 5:** Add a `main.c` compile-time error when either experiment or correction is enabled outside `PID_TUNING_MODE_NONE`.

**Step 6:** Verify `rg` finds no remaining experiment `SPEED` or `DURATION_MS` macros.

### Task 2: Add symmetric formal motion bias transforms

**Files:**
- Modify: `Project/CODE/motion_model.c:1847-1935`

**Step 1:** Add a macro-gated dominant-body-direction selector using the existing `SPEED_PID_DIR_*` ordering and tie-break (`|fwd| >= |left|` means longitudinal).

**Step 2:** Add macro-gated cached sine/cosine arrays plus `pending_direction` and `odometry_direction`, initialized to NONE by a new init API called before `pit_init()`.

**Step 3:** Add a pure forward rotation helper that returns the selected direction without mutating the pipeline, plus an inverse helper that accepts an explicit direction. Preserve `omega` unchanged and treat a zero translation vector as NONE.

**Step 4:** Call forward rotation at the start of `apply_mecanum_kinematics()`, before existing four-way divide compensation, then publish the selected direction to `pending_direction` after calculating the command transform.

**Step 5:** In `update_position()`, apply inverse rotation using `odometry_direction` after existing four-way multiply compensation and before PoseObserver integration, then promote `pending_direction` to `odometry_direction` for the next encoder frame.

**Step 6:** Call the same forward helper in `pwa_planner_lf_target_pulse_from_body()` before its existing divide compensation, so diagnostics mirror the actuator path.

**Step 7:** Make direct `mecanum_apply_wheel_speed_rpm()` publish pending NONE without changing its four wheel targets; reject correction-on PID tuning builds so KEY4 post-update overrides cannot create stale bias metadata.

**Step 8:** Verify the PIT_CH0 ordering still remains encoder sample → command generation → odometry consume, and no new statement changes that control flow.

**Step 9:** Verify `update_motion_state()` may update pending but cannot promote odometry direction; promotion exists only in `update_position()` after inverse correction.

**Step 10:** With the gate disabled, verify no helper, call, cache, direction state, data, or branch remains in the compiled path.

### Task 3: Replace the timed runner with a formal distance runner

**Files:**
- Modify: `Project/USER/src/main.c:103-183`

**Step 1:** Keep the existing direction latch/SWITCH3 selection and immediate latch clear.

**Step 2:** For each symmetric direction case, choose only direction name, `SPEED_PID_DIR_*`, body forward/left unit components, and that direction's `DISTANCE_CM`: BACK=(-1,0), FWD=(+1,0), LEFT=(0,+1), RIGHT=(0,-1).

**Step 3:** Read a valid pose and capture the HOLD heading, then use physical heading only (no board offset): `dx_global=fwd_cm*sin(theta)+left_cm*cos(theta)`, `dy_global=fwd_cm*cos(theta)-left_cm*sin(theta)`; add the result to the pose for an absolute continuous target.

**Step 4:** Prepare MOVE bucket from continuous distance squared against `SHORT_BUCKET_EUCLID_MAX_GRID_SQ * GRID_X_UNIT^2` without grid rounding, and assign the selected `SPEED_PID_DIR_*` directly so arbitrary starting heading cannot invoke the virtual-board direction helper.

**Step 5:** Call `motion_cancel_clear()`, lock the captured heading, execute `move_to_position_continuous()`, stop, and route success/failure through one cleanup that restores NORMAL, `g_is_long_push=0`, FORWARD, and segment preview.

**Step 6:** Reject non-positive/NaN/Inf distance and invalid pose through the same cleanup; log distance, start, target, selected body direction, bias gate, and actual `MoveResult`.

### Task 4: Verify all deployment states

**Files:**
- Verify: `Project/CODE/motion_model.h`
- Verify: `Project/CODE/motion_model.c`
- Verify: `Project/USER/src/main.c`
- Build: `Project/MDK/RT106X.uvprojx`

**Step 1:** Run `git diff --check` and static source checks for four direction mappings, control/odometry transform order, one-tick direction pipeline, PWA pure-helper reuse, no bias use in `omega`, direct-wheel NONE, and latch/runner cleanup.

**Step 2:** Evaluate the implemented rotation equations for FWD/BACK/LEFT/RIGHT and near-45-degree vectors with temporary non-zero angles; pass the control-selected direction explicitly to inverse and require round-trip recovery within floating-point tolerance.

**Step 3:** Rebuild the untouched `d729b09` configuration and record its `Program Size` baseline.

**Step 4:** Rebuild with both gates off; require 0 errors/0 warnings and exact baseline size equality.

**Step 5:** Temporarily build experiment on + correction on + PID mode NONE; require 0 errors/0 warnings. Also verify experiment-on/correction-off fails at the intended `#error`.

**Step 6:** Temporarily build experiment off + correction on; require 0 errors/0 warnings.

**Step 7:** Restore both gates to `0`, rebuild once more, and verify clean final source state plus exact KEY5 nested POSITION_LOOP/formal departure block equality against `d729b09`.

### Task 5: Update documentation and commit

**Files:**
- Modify: `CHANGELOG.md`
- Modify: `docs/plans/2026-07-14-omni-direction-time-experiment-design.md`
- Modify: `docs/plans/2026-07-14-omni-direction-time-experiment.md`

**Step 1:** Replace the timed-bypass changelog entry with the formal distance/bias architecture and three-state build evidence.

**Step 2:** Complete the repository four-item checklist: physical values, helper semantics, global cleanup, and four-way structural symmetry.

**Step 3:** Commit with `❗EXCEPTION❗` because this user-authorized redesign adds distance and body-bias tuning macros.
