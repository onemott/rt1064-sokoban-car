
#ifndef _isr_h
#define _isr_h
#include "common.h"

extern float AngleSetpoint_backup;
extern float AngleSetpoint_for_fine ;

extern uint8  pit_ms_flag;
extern uint16 BoxCenter_pid_ms_count;
extern uint16 Distance_pid_ms_count;
#endif
