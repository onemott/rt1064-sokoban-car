# Fix Automatic Departure Thread Restart Spec

## Why
When the robot returns to the start zone and successfully confirms the `NOMAP` state, it triggers the departure sequence. After leaving the start zone and receiving a new map from OpenART, the system fails to restart the solving process automatically. This happens because the current automatic trigger in `serial_uart.c` calls `solve_now()`, which relies on a `openmv_path_busy` flag and dynamically creates a thread named `"omvpath"`. If the previous thread did not exit cleanly or the flag wasn't reset properly under certain edge cases, or if there's a conflict with the manual `semantic_solve` command (which creates a `"solver"` thread), the new solving cycle will not start. We need a unified and reliable way to restart the solving process automatically.

## What Changes
- **Replace `solve_now()` with `semantic_solve()`**: In `serial_uart.c`, when a valid map is received and the robot is ready to depart automatically (`start_zone_offset_time_ms != 0`), replace the call to `solve_now()` with `semantic_solve()`.
- **Add extern declaration**: Add `extern void semantic_solve(void);` in `serial_uart.c` to resolve compilation dependencies.
- **Ensure thread safety in `semantic_solve()`**: `semantic_solve()` currently creates a thread named `"solver"`. We need to ensure that calling it multiple times (e.g., next level) either successfully recreates the thread or that the previous thread has completely exited and its resources (especially the name in the RT-Thread object container) are freed. RT-Thread's `rt_thread_create` might fail if a thread with the exact same name already exists and hasn't been fully reclaimed by the idle thread. To be completely safe, we can append a static counter to the thread name or ensure the previous thread is fully dead. Given RT-Thread's behavior, if the thread function returns, it becomes `RT_THREAD_CLOSE` and the idle thread reclaims it. If it happens too fast, we might need a small delay or dynamic naming. However, a simpler approach is to check if the thread already exists using `rt_thread_find("solver")`. If it does, we shouldn't create a new one or we should wait. But since the previous level *must* have finished to reach this point, `rt_thread_find` should return NULL.

## Impact
- Affected code: 
  - `Project/CODE/serial_uart.c`

## MODIFIED Requirements
### Requirement: Automatic Level Restart
**Before**: Upon receiving a new map after an automatic departure, the system calls `solve_now()`.
**After**: Upon receiving a new map after an automatic departure, the system calls `semantic_solve()` to restart the exact same solving thread used by the manual MSH command, ensuring consistency and avoiding fragmented entry points.
