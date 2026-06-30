#include "My_all_headfile.h" 
#include "semantic_manual_bridge.h"

#define KEY_1 C12 // 定义主板上按键对应引脚
#define KEY_2 C15 // 定义主板上按键对应引脚
#define KEY_3 C14 // 定义主板上按键对应引脚
#define KEY_4 C13 // 定义主板上按键对应引脚
#define KEY_5 C30 // 定义主板上按键对应引脚
#define PHY_KEY4_DEDUP_MS 300u

// 开关状态变量
uint8 key1_status = 1;
uint8 key2_status = 1;
uint8 key3_status = 1;
uint8 key4_status = 1;
uint8 key5_status = 1;

// 开关状态变量
uint8 switch1_status = 1;
uint8 switch2_status = 1;

// 上一次开关状态变量
uint8 key1_last_status;
uint8 key2_last_status;
uint8 key3_last_status;
uint8 key4_last_status;
uint8 key5_last_status;

// 开关信号量
rt_sem_t key1_sem;
rt_sem_t key2_sem;
rt_sem_t key3_sem;
rt_sem_t key4_sem;
rt_sem_t key5_sem;

// 菜单开关信号量
rt_sem_t menu_key1_sem;
rt_sem_t menu_key2_sem;
rt_sem_t menu_key3_sem;
rt_sem_t menu_key4_sem;
rt_sem_t menu_key5_sem;
static uint32_t s_phy_key4_last_release_tick_ms = 0u;

void button_entry(void *parameter) {

  // 保存按键状态
  key1_last_status = key1_status;
  key2_last_status = key2_status;
  key3_last_status = key3_status;
  key4_last_status = key4_status;
  key5_last_status = key5_status;

  // 读取当前按键状态
  key1_status = gpio_get(KEY_1);
  key2_status = gpio_get(KEY_2);
  key3_status = gpio_get(KEY_3);
  key4_status = gpio_get(KEY_4);
  key5_status = gpio_get(KEY_5);
  switch1_status = gpio_get(SWITCH1);
  switch2_status = gpio_get(SWITCH2);
	
  // 检测到按键按下之后并放开 释放一次信号量
  if (key1_status && !key1_last_status) {
		rt_sem_release(key1_sem);
//	  if(switch1_status==0&&switch2_status==0)
//	  {
//		rt_sem_release(menu_key1_sem);
//		rt_sem_trytake(key1_sem);//把信号量消耗掉
//	  }
    rt_mb_send(buzzer_mailbox, 1);
  }
  if (key2_status && !key2_last_status) {
		rt_sem_release(key2_sem);
//	if(switch1_status==0&&switch2_status==0)
//	{
//		rt_sem_release(menu_key2_sem);
//		rt_sem_trytake(key2_sem);//把信号量消耗掉
//	}
    rt_mb_send(buzzer_mailbox, 1);
  }
  if (key3_status && !key3_last_status) {
		rt_sem_release(key3_sem);
//	  if(switch1_status==0&&switch2_status==0)
//	  {
//	    rt_sem_release(menu_key3_sem);
//		rt_sem_trytake(key3_sem);//把信号量消耗掉
//	  }
    rt_mb_send(buzzer_mailbox, 1);
  }
  if (key4_status && !key4_last_status) {
    uint32_t now_tick_ms = rt_tick_get();
    uint32_t delta_ms = (now_tick_ms >= s_phy_key4_last_release_tick_ms) ?
                        (now_tick_ms - s_phy_key4_last_release_tick_ms) : 0u;

    if (s_phy_key4_last_release_tick_ms != 0u && delta_ms < PHY_KEY4_DEDUP_MS) {
      rt_kprintf("[KEY4 PHY] reject=dedup tick=%u delta=%u\r\n",
                 (unsigned int)now_tick_ms,
                 (unsigned int)delta_ms);
    } else {
      s_phy_key4_last_release_tick_ms = now_tick_ms;
      // 2026-06-27 [ISR-safety-fix]
      //   button_entry 是 hard timer (无 RT_TIMER_FLAG_SOFT_TIMER), 跑在 SysTick ISR.
      //   原 dac9bc2 在此直调 semantic_manual_request_phase0_start_from_source(...),
      //   当 SWITCH4=ON + state=MAP_READY 时会一路深入到 rt_sem_create / rt_thread_delay,
      //   触发 "shall not be used in ISR" assertion (ipc.c:271).
      //   契约: timer ISR 只做边沿检测+防抖+释放 sem, 业务交给 main.c key4_sem 主循环
      //   (在线程上下文里调同一个 semantic_manual_request_..., 行为完全一致).
      rt_sem_release(key4_sem);
      rt_mb_send(buzzer_mailbox, 1);
    }
  }
    if (key5_status && !key5_last_status) {
		rt_sem_release(key5_sem);
//	 if(switch1_status==0&&switch2_status==0)
//	 {
//	   rt_sem_release(menu_key5_sem);
//	   rt_sem_trytake(key5_sem);//把信号量消耗掉
//	 }
    rt_mb_send(buzzer_mailbox, 1);
  }
}
key_enum key_sem_scan(void) //只有&&!gpio_get(SWITCH1)&&!gpio_get(SWITCH2)下才能控制菜单
{
	key_enum res ; 
	if(rt_sem_trytake(menu_key1_sem) == RT_EOK)
	{
		res = Up_;
	}else
		if(rt_sem_trytake(menu_key2_sem) == RT_EOK)
	{
		res = Right_;
	}else
		if(rt_sem_trytake(menu_key3_sem) == RT_EOK)
	{
		res = Down_;
	}else
		if(rt_sem_trytake(menu_key4_sem) == RT_EOK)
	{
		res = Left_;
	}else
		if(rt_sem_trytake(menu_key5_sem) == RT_EOK)
	{
		res = Middle_;
	}
	return res ;
}
void button_init(void) {
  rt_timer_t timer1;

  gpio_init(KEY_1, GPI, GPIO_HIGH, GPI_FLOATING_IN); // 初始化为GPIO浮空输入 默认上拉高电平
  gpio_init(KEY_2, GPI, GPIO_HIGH, GPI_FLOATING_IN);
  gpio_init(KEY_3, GPI, GPIO_HIGH, GPI_FLOATING_IN);
  gpio_init(KEY_4, GPI, GPIO_HIGH, GPI_FLOATING_IN);
  gpio_init(KEY_5, GPI, GPIO_HIGH, GPI_FLOATING_IN);

  key1_sem = rt_sem_create("key1", 0, RT_IPC_FLAG_FIFO); // 创建按键的信号量，当按键按下就释放信号量，在需要使用按键的地方获取信号量即可
  key2_sem = rt_sem_create("key2", 0, RT_IPC_FLAG_FIFO);
  key3_sem = rt_sem_create("key3", 0, RT_IPC_FLAG_FIFO);
  key4_sem = rt_sem_create("key4", 0, RT_IPC_FLAG_FIFO);
  key5_sem = rt_sem_create("key5", 0, RT_IPC_FLAG_FIFO);

  menu_key1_sem = rt_sem_create("menu_k1", 0, RT_IPC_FLAG_FIFO); // 创建菜单按键的信号量，当按键按下就释放信号量，在需要使用按键的地方获取信号量即可
  menu_key2_sem = rt_sem_create("menu_k2", 0, RT_IPC_FLAG_FIFO);
  menu_key3_sem = rt_sem_create("menu_k3", 0, RT_IPC_FLAG_FIFO);
  menu_key4_sem = rt_sem_create("menu_k4", 0, RT_IPC_FLAG_FIFO);
  menu_key5_sem = rt_sem_create("menu_k5", 0, RT_IPC_FLAG_FIFO);

  timer1 = rt_timer_create("button", button_entry, RT_NULL, 20,
                           RT_TIMER_FLAG_PERIODIC);

  if (RT_NULL != timer1) {
    rt_timer_start(timer1);
  }
}

// button_init 已在 main.c 启动流程自动调用, 不再 MSH_CMD_EXPORT 导出:
//   导出后控制台误敲 button_init 会重复 rt_timer_create + 5×rt_sem_create,
//   旧 timer/sem 泄漏 + 两个 20ms timer 同时 release 同一 sem 致按键双触发。
//   运行时无需重建按键, 直接去掉误触发入口比加 static 守门更干净。
