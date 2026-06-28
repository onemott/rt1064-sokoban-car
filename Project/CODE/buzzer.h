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

/* 莫斯码 0-9 数字播放, 用于区分多种报错类型 (与 buzzer_try_send 共用同一线程/邮箱)
 *   buzzer_play_morse_digit(d): 播放单个数字  d ∈ [0,9]
 *   buzzer_play_morse_code(c):  播放十进制错误码  c ∈ [0,9999]
 *                               数字之间留 letter gap, 末尾留 word gap
 * 时间基: 单位 = 150ms (DOT=1u, DASH=3u, intra=1u, letter=3u, word=7u)
 * 完整一个数字最长约 5*(3+1)+6 = 26u ≈ 3.9s; 4 位数最坏约 16s
 * 非阻塞: 内部入邮箱后立即返回, 实际播放在 buzzer 线程进行
 */
void buzzer_play_morse_digit(int digit);
void buzzer_play_morse_code(int code);

#ifdef __cplusplus
}
#endif

#endif