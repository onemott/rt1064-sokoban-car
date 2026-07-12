#ifndef _FAULT_MONITOR_H_
#define _FAULT_MONITOR_H_

#include <stdint.h>
#include "rtthread.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FAULT_MONITOR_MAGIC 0x464D4F4Eu

typedef enum
{
    FAULT_MONITOR_TYPE_NONE = 0,
    FAULT_MONITOR_TYPE_HARD = 1,
    FAULT_MONITOR_TYPE_BUS = 2,
    FAULT_MONITOR_TYPE_USAGE = 3,
    FAULT_MONITOR_TYPE_NMI = 4,
} fault_monitor_type_t;

typedef enum
{
    FAULT_BC_BOOT = 0x00000001u,
    FAULT_BC_KEY4_MAIN = 0x4B010001u,
    FAULT_BC_KEY4_SAFE_ENTER = 0x4B010002u,
    FAULT_BC_KEY4_PHASE0_ENTER = 0x4B010003u,
    FAULT_BC_KEY4_PHASE0_ACCEPT = 0x4B010004u,
    FAULT_BC_OMVPATH_ENTRY = 0x4B010005u,
    FAULT_BC_OMVPATH_MAP_READY = 0x4B010006u,
    FAULT_BC_OMVPATH_ALLOC_OK = 0x4B010007u,
    FAULT_BC_OMVPATH_CTOR_BEGIN = 0x4B010008u,
    FAULT_BC_OMVPATH_CTOR_OK = 0x4B010009u,
    FAULT_BC_OMVPATH_SOLVE_BEGIN = 0x4B01000Au,
    FAULT_BC_OMVPATH_SOLVE_RETURN = 0x4B01000Bu,
    FAULT_BC_OMVPATH_SEND_PATH = 0x4B01000Cu,
} fault_breadcrumb_t;

typedef struct
{
    uint32_t magic;
    uint32_t fault_type;
    uint32_t breadcrumb;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t shcsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t exc_return;
    uint32_t r0;
    uint32_t r1;
    uint32_t r2;
    uint32_t r3;
    uint32_t r12;
    uint32_t lr;
    uint32_t pc;
    uint32_t psr;
    char stage_tag[24];
    char thread_name[12];
} fault_monitor_snapshot_t;

void fault_monitor_mark(uint32_t breadcrumb, const char *stage_tag);
const fault_monitor_snapshot_t *fault_monitor_get_snapshot(void);
rt_err_t fault_monitor_exception_hook(void *context);
void fault_monitor_capture_simple(uint32_t fault_type, const char *stage_tag);
void fault_monitor_halt(void);
void fault_monitor_print_snapshot(const char *prefix);

#ifdef __cplusplus
}
#endif

#endif
