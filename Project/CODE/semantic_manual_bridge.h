#ifndef _SEMANTIC_MANUAL_BRIDGE_H_
#define _SEMANTIC_MANUAL_BRIDGE_H_

#include "common.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int semantic_manual_request_phase0_start_from_source(const char* source_tag, uint32_t now_tick_ms);
const char* semantic_manual_get_state_name(void);
void semantic_set_demo_enabled(int enabled);

#ifdef __cplusplus
}
#endif

#endif
