#ifndef _SOLVER_DEBUG_H_
#define _SOLVER_DEBUG_H_

#include "semantic_solver_v30_port.h" // V30_ENABLED 宏 (默认 0, 不参与编译)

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
#if V30_ENABLED
int sdbg_v30_test(int argc, char** argv);
int sdbg_v30_graph(int argc, char** argv);
int sdbg_v30_bomtable(int argc, char** argv);
int sdbg_v30_solve(int argc, char** argv);
#endif

#ifdef __cplusplus
}
#endif

#endif /* _SOLVER_DEBUG_H_ */
