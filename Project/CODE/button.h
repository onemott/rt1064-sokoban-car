#ifndef _button_h
#define _button_h

#include "headfile.h"

void button_init(void);
extern rt_sem_t key1_sem;
extern rt_sem_t key2_sem;
extern rt_sem_t key3_sem;
extern rt_sem_t key4_sem;
extern rt_sem_t key5_sem;

typedef enum         // 枚举 按键 索引 
{
    Up_= 1,
    Down_ = 3,
    Left_ = 4,
    Right_ = 2,
	Middle_ = 5
}key_enum;
// 菜单开关信号量
extern rt_sem_t menu_key1_sem;
extern rt_sem_t menu_key2_sem;
extern rt_sem_t menu_key3_sem;
extern rt_sem_t menu_key4_sem;
extern rt_sem_t menu_key5_sem;

key_enum key_sem_scan(void);

#endif