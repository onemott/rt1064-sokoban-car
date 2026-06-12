#include "My_all_headfile.h" 
#include "semantic_manual_bridge.h"
#include "serial_uart.h"  // [start-zone-key-control] DepartDirection + g_depart_direction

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

#if ENABLE_LEGACY_KEY_LEGACY
  // [legacy 模式 2026-06-12 前] 物理按键 release key*_sem, 给可能的 menu/调试用
  //   比赛正式版 (ENABLE_LEGACY_KEY_LEGACY=0) 走下面的 #else 分支
  if (key1_status && !key1_last_status) {
		rt_sem_release(key1_sem);
    rt_mb_send(buzzer_mailbox, 1);
  }
  if (key2_status && !key2_last_status) {
		rt_sem_release(key2_sem);
    rt_mb_send(buzzer_mailbox, 1);
  }
  if (key3_status && !key3_last_status) {
		rt_sem_release(key3_sem);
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
      {
        int key4_ret = semantic_manual_request_phase0_start_from_source("phy", now_tick_ms);
        if (key4_ret != 0) {
          rt_sem_release(key4_sem);
        }
      }
      rt_mb_send(buzzer_mailbox, 1);
    }
  }
  if (key5_status && !key5_last_status) {
		rt_sem_release(key5_sem);
    rt_mb_send(buzzer_mailbox, 1);
  }
#else
  // 2026-06-12 [start-zone-key-control] 比赛正式版: KEY1/3/5 直接消费, 跟发车对接
  //   KEY1: 设 g_depart_direction = DEPART_DIR_UP  (覆盖 SWITCH3)
  //   KEY2: 跟发车无关, 不消费 (legacy 模式才有 key2_sem)
  //   KEY3: 设 g_depart_direction = DEPART_DIR_DOWN (覆盖 SWITCH3)
  //   KEY4: phase0 启动 (跟 legacy 一致, 不受 ENABLE_LEGACY_KEY_LEGACY 影响)
  //   KEY5: 触发发车 (调 trigger_leave_start_zone, 跟原流程一致)
  //   设计: 现场 "放好车 → KEY1/3 一次 → 立刻 KEY5", 单调按没冲突
  if (key1_status && !key1_last_status) {
    g_depart_direction = DEPART_DIR_UP;
    rt_mb_send(buzzer_mailbox, 1);
  }
  if (key2_status && !key2_last_status) {
    // KEY2 当前无功能 (legacy 模式才用)
    rt_mb_send(buzzer_mailbox, 1);
  }
  if (key3_status && !key3_last_status) {
    g_depart_direction = DEPART_DIR_DOWN;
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
      {
        // 比赛正式版: KEY4 物理检测, 只调 phase0 启动 (跟 legacy 一样的入口)
        //   跟 key4_sem 完全无关 (没消费方, 也不创建, 跟发车也无关)
        int key4_ret = semantic_manual_request_phase0_start_from_source("phy", now_tick_ms);
        (void)key4_ret;  // phase0 启动返回值不消费, 跟 legacy 模式行为一致
      }
      rt_mb_send(buzzer_mailbox, 1);
    }
  }
  if (key5_status && !key5_last_status) {
    extern void trigger_leave_start_zone(void);
    trigger_leave_start_zone();
    rt_mb_send(buzzer_mailbox, 1);
  }
#endif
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

#if ENABLE_LEGACY_KEY_LEGACY
  // 2026-06-12 [start-zone-key-control] legacy 模式: key*_sem + menu_key*_sem 全部创建
  //   比赛正式版 (ENABLE_LEGACY_KEY_LEGACY=0) 走 #else 分支, 也创建 sem (但只是 stub, 见下)
  key1_sem = rt_sem_create("key1", 0, RT_IPC_FLAG_FIFO);
  key2_sem = rt_sem_create("key2", 0, RT_IPC_FLAG_FIFO);
  key3_sem = rt_sem_create("key3", 0, RT_IPC_FLAG_FIFO);
  key4_sem = rt_sem_create("key4", 0, RT_IPC_FLAG_FIFO);
  key5_sem = rt_sem_create("key5", 0, RT_IPC_FLAG_FIFO);

  menu_key1_sem = rt_sem_create("menu_k1", 0, RT_IPC_FLAG_FIFO);
  menu_key2_sem = rt_sem_create("menu_k2", 0, RT_IPC_FLAG_FIFO);
  menu_key3_sem = rt_sem_create("menu_k3", 0, RT_IPC_FLAG_FIFO);
  menu_key4_sem = rt_sem_create("menu_k4", 0, RT_IPC_FLAG_FIFO);
  menu_key5_sem = rt_sem_create("menu_k5", 0, RT_IPC_FLAG_FIFO);
#else
  // 比赛正式版: 5 个 key sem 都创建**成 stub** (initial=0, 没人 release)
  //   为什么: display_demo.c:801,823 + parameter_wifi_adjustment.c:20 三个地方
  //   rt_sem_trytake(key3_sem) 在 main loop 调, RT-Thread 的 rt_sem_trytake 内部会
  //   RT_ASSERT(sem != RT_NULL) (见 ipc.c:336), 传 RT_NULL 触发 assertion 死机
  //   (commit dac9bc2 + 65c9116 用户实测的 (sem != RT_NULL) assertion failed at
  //   function:rt_sem_take, line number:336 就是这个根因)
  //   修法: 创建 stub sem, 永远不会被 release, trytake 永远拿不到, 但不会 NULL assertion 死机.
  //   menu_key*_sem 同样创建 stub (key_sem_scan() 没人调, 死代码, 但为了保险也创建).
  key1_sem = rt_sem_create("key1", 0, RT_IPC_FLAG_FIFO);
  key2_sem = rt_sem_create("key2", 0, RT_IPC_FLAG_FIFO);
  key3_sem = rt_sem_create("key3", 0, RT_IPC_FLAG_FIFO);
  key4_sem = rt_sem_create("key4", 0, RT_IPC_FLAG_FIFO);
  key5_sem = rt_sem_create("key5", 0, RT_IPC_FLAG_FIFO);

  menu_key1_sem = rt_sem_create("menu_k1", 0, RT_IPC_FLAG_FIFO);
  menu_key2_sem = rt_sem_create("menu_k2", 0, RT_IPC_FLAG_FIFO);
  menu_key3_sem = rt_sem_create("menu_k3", 0, RT_IPC_FLAG_FIFO);
  menu_key4_sem = rt_sem_create("menu_k4", 0, RT_IPC_FLAG_FIFO);
  menu_key5_sem = rt_sem_create("menu_k5", 0, RT_IPC_FLAG_FIFO);
#endif

  timer1 = rt_timer_create("button", button_entry, RT_NULL, 20,
                           RT_TIMER_FLAG_PERIODIC);

  if (RT_NULL != timer1) {
    rt_timer_start(timer1);
  }
}

MSH_CMD_EXPORT(button_init, button init)
