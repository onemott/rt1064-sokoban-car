#include "buzzer.h"
#include "rtthread.h"


rt_mailbox_t buzzer_mailbox =RT_NULL;

 void buzzer_try_send(int beep_count) {
     if (buzzer_mailbox != RT_NULL) {
         rt_mb_send(buzzer_mailbox, beep_count);
     }
 }

 void buzzer_entry(void *parameter) {
  int mb_data;
  while (1) {
    // 接收邮箱数据，如果没有数据则持续等待并释放CPU控制权
    rt_mb_recv(buzzer_mailbox, (rt_ubase_t *)&mb_data, RT_WAITING_FOREVER);

    // 防止内存损坏或异常值导致蜂鸣器死循环鸣叫，限制单次最大鸣叫次数
    if (mb_data <= 0) continue;
    if (mb_data > 10) mb_data = 10;

    while (mb_data > 0) {
      mb_data--;
      gpio_set(BUZZER_PIN, 1); // 打开蜂鸣器
      rt_thread_mdelay(50);    // 延时
      gpio_set(BUZZER_PIN, 0); // 关闭蜂鸣器
      rt_thread_mdelay(50);    // 延时
    }
  }
}

void buzzer_init(void) {
  rt_thread_t tid = RT_NULL;

  // 创建邮箱
  buzzer_mailbox = rt_mb_create("buzzer", 20, RT_IPC_FLAG_FIFO);

  // 创建蜂鸣器的线程
  tid = rt_thread_create("buzzer", buzzer_entry, RT_NULL, 2048, 12, 2);

  // 启动线程
  if (RT_NULL != tid) {
    rt_thread_startup(tid);
  }
}
MSH_CMD_EXPORT(buzzer_init, buzzer_init);