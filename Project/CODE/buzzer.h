#ifndef _buzzer_h
#define _buzzer_h

#include "headfile.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BUZZER_PIN B11
extern rt_mailbox_t buzzer_mailbox;

void buzzer_init(void);
void buzzer_try_send(int beep_count);

#ifdef __cplusplus
}
#endif

#endif