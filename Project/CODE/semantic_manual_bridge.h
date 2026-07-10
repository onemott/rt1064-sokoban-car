#ifndef _SEMANTIC_MANUAL_BRIDGE_H_
#define _SEMANTIC_MANUAL_BRIDGE_H_

#include "project_compile_switches.h"
#include "common.h"
#include <stdint.h>

// Classic execution failure details on IPS_phone LINE14.
// 0 removes the snapshot state, failure-site writes, and detailed display path.
typedef enum
{
    CLASSIC_EXEC_DIAG_NONE = 0,
    CLASSIC_EXEC_DIAG_RECENTER,
    CLASSIC_EXEC_DIAG_MOVE_CALL,
    CLASSIC_EXEC_DIAG_MOVE_RESULT,
    CLASSIC_EXEC_DIAG_RECENTER_QUEUE,
    CLASSIC_EXEC_DIAG_POSE_SYNC,
    CLASSIC_EXEC_DIAG_MANUAL_PAUSE,
    CLASSIC_EXEC_DIAG_PLAN_FALLBACK
} ClassicExecDiagStage;

#if CLASSIC_EXEC_IPS_DIAG_ENABLED
typedef struct
{
    int valid;
    int stage;
    int move_result;
    int target_row;
    int target_col;
    int observed_row;
    int observed_col;
} ClassicExecDiagSnapshot;
#endif

#ifdef __cplusplus
extern "C" {
#endif

int semantic_manual_request_phase0_start_from_source(const char* source_tag, uint32_t now_tick_ms);
const char* semantic_manual_get_state_name(void);
void semantic_set_demo_enabled(int enabled);

#if CLASSIC_EXEC_IPS_DIAG_ENABLED
int classic_exec_diag_snapshot_read(ClassicExecDiagSnapshot* out);
const char* classic_exec_diag_stage_label(int stage);
const char* classic_exec_diag_result_label(int move_result);
#endif

#ifdef __cplusplus
}
#endif

#endif
