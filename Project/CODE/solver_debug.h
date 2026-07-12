#ifndef _SOLVER_DEBUG_H_
#define _SOLVER_DEBUG_H_

#ifdef __cplusplus
extern "C" {
#endif

/* MSH command functions (extern "C" for FinSH export) */
int sdbg_list(int argc, char** argv);
int sdbg_load(int argc, char** argv);
int sdbg_solve(int argc, char** argv);
int sdbg_step(int argc, char** argv);
int sdbg_back(int argc, char** argv);
int sdbg_auto(int argc, char** argv);
int sdbg_stop(int argc, char** argv);
int sdbg_reset(int argc, char** argv);
int sdbg_info(int argc, char** argv);
int sdbg_ai(int argc, char** argv);

#ifdef __cplusplus
}
#endif

#endif /* _SOLVER_DEBUG_H_ */
