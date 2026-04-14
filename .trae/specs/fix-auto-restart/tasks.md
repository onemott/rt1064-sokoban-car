# Tasks
- [x] Task 1: Update automatic departure logic to use `semantic_solve`
  - [x] SubTask 1.1: Replace `extern void solve_now(void);` with `extern void semantic_solve(void);` in `serial_uart.c` at line 573.
  - [x] SubTask 1.2: Replace the call `solve_now();` with `semantic_solve();` in `serial_uart.c` at line 581.
- [x] Task 2: Ensure `semantic_solve` thread creation is safe for repeated calls
  - [x] SubTask 2.1: In `semantic_solver_port.cpp`, add a check using `rt_thread_find("solver")` inside `semantic_solve()`. If it returns non-NULL, print a warning and return to avoid creating duplicate threads with the same name which can crash the RT-Thread object system.
