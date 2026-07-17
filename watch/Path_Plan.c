#include "headfile.h"

memory_pool_t g_memory_pool = {0};
rount rounts[MAX_ROUNT] = {0};
rount ident_rounts[MAX_ROUNT] = {0};
IdentifyTask ident_tasks[MAX_BOX_NUM * 2] = {0};
bool creat_rount[MAX_POT_PATH] = {0};
int8 Lir[4] = {-WIDTH, 1, WIDTH, -1};
int8 Dir[4] = {1 - WIDTH, 1 + WIDTH, -1 + WIDTH, -1 - WIDTH};
State Start_state = {0};
point CAR = {0};
uint8 BOX_NUM = 0;
uint8 END_NUM = 0;
uint8 TNT_NUM = 0;
point END[MAX_BOX_NUM] = {0};
bomb_loc bomb_list[MAX_WALL] = {0};
int8 box_number[MAX_BOX_NUM];
int8 end_number[MAX_BOX_NUM];
static BFSNode queue[400];
extern bool AHEAD_DIR;
static point end_point[4];


//
//通过local更新某点对应x,y并通过point返回
//
point update1(uint8 local)
{
  point node;
  node.local = local;
  node.x = local % WIDTH;
  node.y = local / WIDTH;
  node.use = 0;
  return node;
}

//
//通过local更新某点对应x,y并通过point返回
//
point update2(uint8 x, uint8 y)
{
  point node;
  node.local = x + y * WIDTH;
  node.x = x;
  node.y = y;
  node.use = 0;
  return node;
}
//
// 初始化内存池
//
void memory_pool_init(void)
{
  end_point[0] = update2(4, 1);
  end_point[1] = update2(5, 1);
  end_point[2] = update2(4, 14);
  end_point[3] = update2(5, 14);
  // 如果已经初始化，直接返回
  if(g_memory_pool.initialized)
  {
    return;
  }
  
  // 初始化A1*点内存池
  g_memory_pool.A1_point_free_top = MAX_A1_POINTS;
  for(unsigned int i = 0; i < MAX_A1_POINTS; i ++)
  {
    g_memory_pool.A1_point_free_stack[i] = i;
  }
  
  // 初始化A2*点内存池
  g_memory_pool.A2_point_free_top = MAX_A2_POINTS;
  for(unsigned int i = 0; i < MAX_A2_POINTS; i ++)
  {
    g_memory_pool.A2_point_free_stack[i] = i;
  }
  
  g_memory_pool.initialized = true;
}

//
// 分配一个A*点
//
A_point* alloc_A_point(uint8 num)
{
  if(!g_memory_pool.initialized)
  {
    memory_pool_init();
  }
    
  A_point* node = NULL;
  uint16 index;

  switch(num)
  {
    case 1:
      if(g_memory_pool.A1_point_free_top == 0)
      {
        return NULL; // 内存耗尽
      }
      index = g_memory_pool.A1_point_free_stack[--g_memory_pool.A1_point_free_top];
      node = &g_memory_pool.A1_point_pool[index];
      memset(node, 0, sizeof(A_point));
      break;

    case 2:
      if(g_memory_pool.A2_point_free_top == 0)
      {
        return NULL; // 内存耗尽
      }
      index = g_memory_pool.A2_point_free_stack[--g_memory_pool.A2_point_free_top];
      node = &g_memory_pool.A2_point_pool[index];
      memset(node, 0, sizeof(A_point));
      break;
  
    default:
      break;
  }
    
  return node;
}

//
// 释放一个A*点
//
void free_A_point(A_point* node, uint8 num)
{
  if (node == NULL || !g_memory_pool.initialized)
  {
    return;
  }
    
  ptrdiff_t index; // 计算出的索引

  switch(num)
  {
    case 1:
      index = node - g_memory_pool.A1_point_pool;

      // 验证指针有效性
      if(index >= 0 && index < MAX_A1_POINTS)
      {
        // 将索引压入空闲栈
        if(g_memory_pool.A1_point_free_top < MAX_A1_POINTS)
        {
          g_memory_pool.A1_point_free_stack[g_memory_pool.A1_point_free_top ++] = (uint16)index;
        }
      }
      break;

    case 2:
      index = node - g_memory_pool.A2_point_pool;

      // 验证指针有效性
      if(index >= 0 && index < MAX_A2_POINTS)
      {
        // 将索引压入空闲栈
        if(g_memory_pool.A2_point_free_top < MAX_A2_POINTS)
        {
          g_memory_pool.A2_point_free_stack[g_memory_pool.A2_point_free_top ++] = (uint16)index;
        }
      }
      break;
  
    default:
      break;
  }
}

//
// 获取A*点池空闲数量
//
uint16 get_A_point_free_count(uint8 num)
{
    switch (num)
    {
    case 1:
      return g_memory_pool.A1_point_free_top;

    case 2:
      return g_memory_pool.A2_point_free_top;
    
    default:
      return 0;
    }
}

//
// 重置A*点池
//
void A_point_pool_reset(uint8 num)
{
  switch (num)
  {
  case 1:
    g_memory_pool.A1_point_free_top = MAX_A1_POINTS;
    for(uint16 i = 0; i < MAX_A1_POINTS; i ++)
    {
      g_memory_pool.A1_point_free_stack[i] = i;
    }
    break;
  
  case 2:
    g_memory_pool.A2_point_free_top = MAX_A2_POINTS;
    for(uint16 i = 0; i < MAX_A2_POINTS; i ++)
    {
      g_memory_pool.A2_point_free_stack[i] = i;
    }
    break;
  
  default:
    break;
  }
}

//
// A* Close列表维护 (逻辑简化版)
// 逻辑：初始节点dir=0，其余非0。非0情况下判断是否与父节点同向堆叠。
//
void A_mainten(A_close_list *close, uint16 *close_num, A_point *first)
{
  if(first == NULL)
  {
    return;
  }
  
  uint16 current_idx = *close_num;
  
  // 1. 基础数据赋值
  close[current_idx].dir = first->dir;
  close[current_idx].local = first->local;
  close[current_idx].car_local = first->car_local;

  // 2. 根据 dir 判断节点类型
  if(first->dir == -1) 
  {
    // 初始节点：dir为0，无父节点，层级为0
    close[current_idx].parent = 0;
    close[current_idx].list = 0;
  }
  else
  {
    // 非初始节点：dir非0，一定存在父节点
    uint16 p_idx = first->parent;
    
    // 先默认指向父节点
    close[current_idx].parent = p_idx;
    close[current_idx].list = close[p_idx].list + 1;

    // 判断是否需要堆叠 (方向相同)
    // 注意：必须确保父节点索引有效 (小于当前索引)
    if(p_idx < current_idx)
    {
      if(close[p_idx].dir == first->dir)
      {
        // 堆叠：修改parent指向祖父节点，层级随之减少
        close[current_idx].parent = close[p_idx].parent;
        close[current_idx].list = close[close[current_idx].parent].list + 1;
      }
    }
  }

  *close_num += 1;
  return;
}

//
//优先队列维护
//

//A*
void A_priorty(A_open_list *open, A_point *add)
{
  if(open == NULL || add == NULL)
	{
    return;  // 安全检查
  }
  
  add->next = NULL;
  
  if(open->first == NULL)
  {
    open->first = add;
  }
  else if(open->first->next == NULL) 
  {
    open->first->next = add;
	}
  else
	{
		A_point *prev = open->first;
  	A_point *current = open->first->next;
    
    while(current != NULL && current->f <= add->f)
  	{
    	prev = current;
    	current = current->next;
  	}
  
  	add->next = current;
  	prev->next = add;
	}
  return;
}

//
//地图修改
//
void map_change(const bool *map, bool *map_copy, State *state)
{
  memcpy(map_copy, map, HEIGHT * WIDTH * sizeof(bool));
  for(uint8 i = 0; state->dest[i] != 0; i ++)
  {
    map_copy[state->dest[i]] = 0;
  }
  for(uint8 i = 0; i < BOX_NUM; i ++)
  {
    if(state->box[i].use == 1)
    {
      continue;
    }
    map_copy[state->box[i].local] = 1;
  }
  for(uint8 i = 0; i < TNT_NUM; i ++)
  {
    if(state->tnt[i].use == 1)
    {
      continue;
    }
    map_copy[state->tnt[i].local] = 1;
  }
}

void rount_plan(rount *Rount, float *value, A_close_list *close, uint16 close_num)
{
  uint16 num = close_num - 1;
  while(close[num].list != 0)
  {
    point p1 = update1(close[num].local);
    point p2 = update1(close[close[num].parent].local);
    int8 x = p1.x - p2.x;
    int8 y = p2.y - p1.y;
    float loc = func_abs(x + y);
    if(value != NULL)
    {
      *value += loc;
    }
    if(Rount != NULL)
    {
      Rount[close[num].list - 1].loc = loc;
      Rount[close[num].list - 1].dir = angle_limit(close[num].dir * 90);
    }
    num = close[num].parent;
  }
}

void car_search(A_open_list *open, A_close_list *close, uint16 close_num, bool *map, point *end)
{
  for(uint8 i = 0; i < 4; i ++)
  {
    uint8 new_local = open->first->local + Lir[i];
    uint8 x = new_local % WIDTH;
    uint8 y = new_local / WIDTH;
    
    // 检查地图边界和障碍物
    if(x >= WIDTH || y >= HEIGHT || map[new_local] == 1)
    {
      continue;
    }
    
    A_point *new_node = alloc_A_point(2);

    new_node->local = new_local;
    new_node->dir = i;
    new_node->g = open->first->g + 1 + (open->first->dir == new_node->dir ? 0 : 1);
    new_node->h = func_abs(x - (end->x)) + func_abs(y - (end->y));
    new_node->f = new_node->g + new_node->h;
    new_node->parent = close_num; 
    new_node->next = NULL;

    A_priorty(open, new_node);

    map[new_local] = 1;
  }
  return;
}

//
// 车辆行进
//
bool CarRountSearch(const bool *map, bool *map_copy, State *state, rount *Rount, float *value, point *begin, point *End)
{
  // 1. 初始化内存池
  A_point_pool_reset(2);

  // 2. 初始化 Open/Close 表
  A_open_list open;
  open.first = NULL;
  
  uint16 close_num = 0;
  A_close_list close[MAX_2_POINTS];
  
  if(map != NULL && state != NULL)
    map_change(map, map_copy, state);
  
  if(map_copy[begin->local] == 1 || map_copy[End->local] == 1)
    return 0;
  
  if(begin->local == End->local)//若终点等于起点，返回1
    return 1;

  // 3. 创建并初始化起点
  A_point *start_node = alloc_A_point(2);
  if(start_node == NULL)
  {
    return false; 
  }
  
  start_node->local = begin->local;
  start_node->dir = -1;
  start_node->g = 0;
  start_node->h = func_abs((begin->x) - (End->x)) + func_abs((begin->y) - (End->y));
  start_node->f = start_node->h;
  start_node->parent = close_num; 
  start_node->next = NULL;

  A_priorty(&open, start_node);

  uint16 time = 0; 

  // 4. A* 搜索主循环
  while(open.first != NULL && open.first->h != 0)
  {
    car_search(&open, close, close_num, map_copy, End);

    A_mainten(close, &close_num, open.first);
    A_point *to_free = open.first;
    open.first = open.first->next;
    free_A_point(to_free, 2);

    time++;
    if(time > TIME_MAX)
    {
      return false; 
    }
  }

  // 5. 路径回溯与输出填充
  if(open.first != NULL && open.first->h == 0)
  {
    // 将终点加入 Close 表
    A_mainten(close, &close_num, open.first);
    
    // 调用路径重构函数
    if(Rount != NULL || value != NULL)
      rount_plan(Rount, value, close, close_num);
    return true;
  }
  else
  {
    return false;
  }
}

//
//去重检测
//
void Check_And_Process(A_open_list *open, A_point *add, A_close_list *close, uint16 close_num, bool *map, bool *map_copy) {
    // 第一步：搜索 Close 表，比较 local 和 car_local
    for (uint16 i = 0; i < close_num; i++) {
        if (close[i].local == add->local && close[i].car_local == add->car_local) {
            free_A_point(add, 1);
            return;
        }
    }

    // 第二步：扫描 Open 链表，同样比较 local 和 car_local
    if (open->first != NULL && open->first->next != NULL) {
        A_point *prev = open->first;
        A_point *current = open->first->next;
        while (current != NULL) {
            if (current->local == add->local && current->car_local == add->car_local) {
                // 保留 f 值较小的节点
                if (add->f < current->f) {
								    prev->next = current->next;
                    free_A_point(current, 1);
        						A_priorty(open, add);
                } else {
                    free_A_point(add, 1);
                }
                return;
            }
            prev = current;
            current = current->next;
        }
    }

    // 第三步：无重复，加入优先队列
    A_priorty(open, add);
}

//
//箱子节点整理+首路径判断
//
void A_path_reconstruct(A_close_list *close, uint16 close_num, point *start, point *end, point *push_start, point *push_end)
{
    if(close_num <= 0) return;

    // 从最后一步开始回溯 (close_num - 1 是终点在close表中的索引)
    uint16 num = close_num - 1;

    while(close[num].list != 0)
    {
        // 1. 通过 local 计算当前节点和父节点的坐标
        uint8 cur_x = close[num].local % WIDTH;
        uint8 cur_y = close[num].local / WIDTH;
        uint8 par_x = close[close[num].parent].local % WIDTH;
        uint8 par_y = close[close[num].parent].local / WIDTH;

        // 2. 计算推动向量 (从父节点指向当前节点)
        int8 push_x = func_limit(cur_x - par_x, 1);
        int8 push_y = func_limit(cur_y - par_y, 1);

        // ---------------------------------------------------------
        // 4. 填充 start 数组
        // start 记录：推完当前这一步后，小车的位置
        // 位置 = 当前箱子位置 + 小车偏移
        // ---------------------------------------------------------
        // 只要是 list > 0 的节点，都代表一次推动的结束
        if(num != close_num - 1)
        {
        	uint16 idx = close[num].list - 1;
        	start[idx] = update2(cur_x - push_x, cur_y - push_y);
				}
				else
				{
        	*push_end = update2(cur_x - push_x, cur_y - push_y);
				}

        // ---------------------------------------------------------
        // 5. 填充 end 数组 或 push_start
        // 位置 = 推动前箱子位置(父节点) + 小车偏移
        // 含义：为了执行当前推动，小车需要预先到达的位置
        // ---------------------------------------------------------
        if(close[close[num].parent].list != 0)
        {
            // 如果父节点不是起点，说明这是中间步骤
            // 将此位置记录在 end 数组中，对应上一步结束后的"下一步准备动作"
            uint16 end_idx = close[close[num].parent].list - 1;
            end[end_idx] = update2(par_x - push_x, par_y - push_y);
        }
        else
        {
            // 如果父节点是起点 (list=0)，说明这是第一步推动
            // 这个准备位置就是 push_start
            *push_start = update2(par_x - push_x, par_y - push_y);
        }

        // 继续回溯
        num = close[num].parent;
    }
}

//
//启发式搜索
//     0为箱子搜索  1为墙体搜索
void A_search(A_open_list *open, A_close_list *close, uint16 close_num, bool *map, bool *map_copy, point *end, point *skip_list, uint8 skip_count, bool type)
{
  //map更新
  map[open->first->local] = 1;
  
  for(uint8 i = 0; i < 4; i ++)
  {
    uint8 new_local = open->first->local + Lir[i];
    uint8 x = new_local % WIDTH;
    uint8 y = new_local / WIDTH;
    
    // 检查地图边界和障碍物
    if(x >= WIDTH || y >= HEIGHT)
    {
      continue;
    }
    
    if(map[new_local] == 1)
    {
      if(type && new_local != end->local)
        continue;
      else if(!type)
        continue;
    }
    
    // ==========================================
    // 【新增】：跳过点队列检查（放在JPS之前，节省大量算力）
    // ==========================================
    if(skip_list != NULL && skip_count > 0) 
    {
      bool skip = 0;
      for(uint8 s = 0; s < skip_count; s++)
        if(new_local == skip_list[s].local)
        {
          skip = 1;
          break;
        }
      if(skip)
        continue;
    }
    // ==========================================
    
    //能否到达推动位置
    float value = 0;
    point begin = update1(open->first->car_local);
    point end1 = update1(open->first->local - Lir[i]);
    memcpy(map_copy, map, HEIGHT * WIDTH * sizeof(bool));
    if(CarRountSearch(NULL, map_copy, NULL, NULL, &value, &begin, &end1) == 1)
    {
      // 建立新状态
      A_point *new_point = alloc_A_point(1);
      if(new_point == NULL)
      {
        return; // 内存分配失败
      }
      new_point->dir = i;
      new_point->local = new_local;
      new_point->car_local = open->first->local;
      new_point->parent = close_num;
      new_point->g = open->first->g + value + 1;
      if(type == 0)
      {
        new_point->h = func_abs(x - end->x) + func_abs(y - end->y);
      }
      else
      {
        if(map[new_local] == 1)
        {
          new_point->h = 0;
        }
        else
        {
          new_point->h = 1;
        }
      }
      new_point->f = new_point->g + new_point->h;
      new_point->next = NULL;
      Check_And_Process(open, new_point, close, close_num, map, map_copy);
    }
  }
  
  //map更新
  map[open->first->local] = 0;
  return;
}

//
// 箱子折线行进
//
bool RountSearch(const bool *map, bool *map_1copy, bool *map_2copy, State *state, point *begin, point *End, point *start, point *end, point *push_start, point *push_end, point *skip_list, uint8 skip_count, bool type)
{
  // 1. 初始化内存池
  A_point_pool_reset(1);

  // 2. 初始化 Open/Close 表
  A_open_list open;
  open.first = NULL;
  
  uint16 close_num = 0;
  A_close_list close[MAX_1_POINTS];
  
  map_change(map, map_1copy, state);

  // 3. 创建并初始化起点
  A_point *start_node = alloc_A_point(1);
  if(start_node == NULL)
  {
    return false; 
  }
  
  start_node->local = begin->local;
  start_node->car_local = state->car.local;
  start_node->dir = -1;
  start_node->g = 0;
  start_node->h = func_abs((begin->x) - (End->x)) + func_abs((begin->y) - (End->y));
  start_node->f = start_node->h;
  start_node->parent = close_num; 
  start_node->next = NULL;

  A_priorty(&open, start_node);

  uint16 time = 0; 

  // 4. A* 搜索主循环
  while(open.first != NULL && open.first->h != 0)
  {
    A_search(&open, close, close_num, map_1copy, map_2copy, End, skip_list, skip_count, type);

    A_mainten(close, &close_num, open.first);
    A_point *to_free = open.first;
    open.first = open.first->next;
    free_A_point(to_free, 1);

    time++;
    if(time > TIME_MAX)
    {
      return false; 
    }
  }

  // 5. 路径回溯与输出填充
  if(open.first != NULL && open.first->h == 0)
  {
    // 将终点加入 Close 表
    A_mainten(close, &close_num, open.first);
    
    // 调用路径重构函数
    if(start != NULL && end != NULL && push_start != NULL && push_end != NULL)
      A_path_reconstruct(close, close_num, start, end, push_start, push_end);
    return true;
  }
  else
  {
    return false;
  }
}

// 参数类型改为 rount **ptr，逻辑更通顺
void Process_Single_Box_Path(point *start_arr, point *end_arr, point *box, point *push_end, bool *map, bool *map_copy, rount **ptr)
{
    uint8 step = 0;
    
    // 遍历该箱子的每一步推动
    while(end_arr[step].local != 0)
    {
        // -----------------------------------------------------------
        // 改动部分 1：处理 JPS 寻路 (走到推动起点)
        // -----------------------------------------------------------

        // 传入 NULL, NULL，因为我们已经手动修改了 map_1copy
        memcpy(map_copy, map, HEIGHT * WIDTH * sizeof(bool));
        if(CarRountSearch(NULL, map_copy, NULL, *ptr, NULL, &start_arr[step], &end_arr[step]))
        {
          // 跳过已写入的 JPS 路径段
          while((*ptr)->loc != 0) (*ptr)++;
        }

        // -----------------------------------------------------------
        // 改动部分 3：更新状态与地图 (为下一次循环做准备)
        // -----------------------------------------------------------
        map[box->local] = 0;

        // -----------------------------------------------------------
        // 改动部分 2：处理推动过程 (写入推动路径)
        // -----------------------------------------------------------
        
        if(start_arr[step + 1].local != 0)
        {
          // 计算推动向量
          int8 dx = start_arr[step + 1].x - end_arr[step].x;
          int8 dy = start_arr[step + 1].y - end_arr[step].y;
          
          // 写入推动路径段
          (*ptr)->loc = sqrtf((float)(dx * dx + dy * dy));
          (*ptr)->dir = atan2f((float)dx, (float)- dy) / TRANSFORM; 
          (*ptr) ++; // 指针后移
          
          *box = update2(box->x + dx, box->y + dy);
        }
        else
        {
          // 计算推动向量
          int8 dx = push_end->x - end_arr[step].x;
          int8 dy = push_end->y - end_arr[step].y;
          
          // 写入推动路径段
          (*ptr)->loc = sqrtf((float)(dx * dx + dy * dy));
          (*ptr)->dir = atan2f((float)dx, (float)- dy) / TRANSFORM; 
          (*ptr) ++; // 指针后移
          
          *box = update2(box->x + dx, box->y + dy);
        }
        
        // 箱子新位置 变成了障碍物
        map[box->local] = 1;

        step++;
    }
}

// ==================== 辅助哈希函数 ====================
uint32 get_state_hash(State *s) {
    uint32 h = s->car.local * 131;
    uint16 box_codes[MAX_BOX_NUM];
    uint8 cnt = 0;
    for (uint8 i = 0; i < BOX_NUM; i++) {
        if (!s->box[i].use) {
            box_codes[cnt++] = s->box[i].local;
        }
    }
    // 排序（冒泡，数量少）
    for (uint8 i = 0; i < cnt; i++) {
        for (uint8 j = i+1; j < cnt; j++) {
            if (box_codes[i] > box_codes[j]) {
                uint16 t = box_codes[i];
                box_codes[i] = box_codes[j];
                box_codes[j] = t;
            }
        }
    }
    for (uint8_t i = 0; i < cnt; i++) {
        h = h * 131 + box_codes[i];
    }
    return h;
}

void enumerate_push_only(const bool *map, bool *map_1copy, bool *map_2copy, State *state, uint8 depth, float current_cost, rount *current_path, uint8 *order, uint8 *assign, bool *box_used, bool *target_used, uint8 n, PartialSolution *best) {
    if(depth > best->depth || (depth == best->depth && current_cost < best->cost)) {
        best->depth = depth;
        best->cost = current_cost;
        memcpy(best->path, current_path, sizeof(rount) * MAX_ROUNT);
        best->final_state = *state;
    }
    if(depth == n) return;
    for(uint8 i = 0; i < n; i++) {
        if(box_used[i]) continue;
        for(uint8 j = 0; j < n; j++) {
            if(!creat_rount[i + j * n]) continue;
            if(target_used[j]) continue;
            point start_arr[BOX_ROUNT] = {0};
            point end_arr[BOX_ROUNT] = {0};
            point push_start, push_end;
            
            
            point skip_list[MAX_BOX_NUM];
            uint8 skip_count = 0;
            for (uint8 k = 0; k < BOX_NUM; k++) {
                if (k == j || target_used[k]) continue;
                if (creat_rount[i + k * BOX_NUM] == 1) {
                    skip_list[skip_count++] = END[k];
                }
            }

            bool ok = RountSearch(map, map_1copy, map_2copy, state,
                                  &state->box[i], &END[j],
                                  &start_arr[0], &end_arr[0],
                                  &push_start, &push_end, skip_list, skip_count, false);
            
						
						if(!ok)
                continue;
            rount move_path[MAX_ROUNT];
            memset(move_path, 0, sizeof(move_path));
            if(state->car.local != push_start.local) {
                if(!CarRountSearch(map, map_1copy, state, move_path, NULL, &state->car, &push_start))
                    continue;
            }
            rount full_path[MAX_ROUNT];
            memset(full_path, 0, sizeof(full_path));
            rount *ptr = full_path;
            uint16 idx = 0;
            while(move_path[idx].loc != 0) *ptr++ = move_path[idx++];
            
            point backup_box = state->box[i];
            if(start_arr[0].local != 0) {
                int8 dx = start_arr[0].x - push_start.x;
                int8 dy = start_arr[0].y - push_start.y;
                ptr->loc = sqrt(dx*dx + dy*dy);
                ptr->dir = atan2(dx, -dy) / TRANSFORM;
                ptr++;
                state->box[i] = update2(state->box[i].x + dx, state->box[i].y + dy);
                map_change(map, map_1copy, state);
                
                Process_Single_Box_Path(&start_arr[0], &end_arr[0], &state->box[i], &push_end, map_1copy, map_2copy, &ptr);
            } else {
                int8 dx = push_end.x - push_start.x;
                int8 dy = push_end.y - push_start.y;
                ptr->loc = sqrt(dx*dx + dy*dy);
                ptr->dir = atan2(dx, -dy) / TRANSFORM;
                ptr++;
          			state->box[i] = update2(state->box[i].x + dx, state->box[i].y + dy);
         			  map_change(map, map_1copy, state);
            }
            state->box[i] = backup_box;
            ptr->loc = 0;
            
            float cost = 0;
            for(idx = 0; full_path[idx].loc != 0; idx++) cost += full_path[idx].loc;
            
            State next_state = *state;
            next_state.box[i].use = 1;
            next_state.car = push_end;
            
            rount new_path[MAX_ROUNT];
            memcpy(new_path, current_path, sizeof(rount) * MAX_ROUNT);
            ptr = new_path;
            while(ptr->loc != 0) ptr++;
            memcpy(ptr, full_path, sizeof(rount) * (idx + 1));
            
            box_used[i] = true;
            target_used[j] = true;
            order[depth] = i;
            assign[depth] = j;
            enumerate_push_only(map, map_1copy, map_2copy, &next_state, depth+1, current_cost + cost, new_path, order, assign, box_used, target_used, n, best);
            box_used[i] = false;
            target_used[j] = false;
        }
    }
}

PartialSolution search_push_only(const bool *map, bool *map_1copy, bool *map_2copy, State *state) {
    PartialSolution best;
    best.depth = 0;
    best.cost = 0;
    memset(best.path, 0, sizeof(best.path));
    best.final_state = *state;

    uint8 n = BOX_NUM;
    uint8 order[MAX_BOX_NUM];
    uint8 assign[MAX_BOX_NUM];
    bool box_used[MAX_BOX_NUM] = {false};
    bool target_used[MAX_BOX_NUM] = {false};
    rount empty_path[MAX_ROUNT] = {0};

    enumerate_push_only(map, map_1copy, map_2copy, state, 0, 0.0f, empty_path,
                        order, assign, box_used, target_used, n, &best);
    return best;
}

// 检查箱子从新位置能否推回原位置（作为初步剪枝）
// 返回值：true 表示可以推回（可能不是死锁），false 表示无法推回（应剪枝）
bool can_push_back(const bool *map, bool *map_1copy, bool *map_2copy, State *state, int box_idx, point new_pos) {
    // 临时标记箱子消失（RountSearch 会将其视为墙）
    state->box[box_idx].use = 1;
    bool ok = RountSearch(map, map_1copy, map_2copy, state,
                          &new_pos, &state->box[box_idx],
                          NULL, NULL, NULL, NULL, NULL, 0, false);
    state->box[box_idx].use = 0;
    return ok;
}

// ==================== 生成推动一格动作 ====================
// 生成所有可能的推动一格动作
uint8 generate_one_step_moves(const bool *map, bool *map_1copy, bool *map_2copy, State *state, OneStepAction moves[]) {
    uint8 count = 0;
    const int8 dx[4] = {0, 0, -1, 1};
    const int8 dy[4] = {-1, 1, 0, 0};
    bool temp_map[HEIGHT][WIDTH];

    for (uint8 i = 0; i < BOX_NUM; i++) {
        if (state->box[i].use) continue;  // 箱子已消失
        for (uint8 dir = 0; dir < 4; dir++) {
            int nx = state->box[i].x + dx[dir];
            int ny = state->box[i].y + dy[dir];
            // 边界检查
            if (nx < 0 || nx >= WIDTH || ny < 0 || ny >= HEIGHT) continue;

            // 检查目标格子是否可通行（不是墙，不是其他箱子）
            map_change(map, &temp_map[0][0], state);
            if (temp_map[ny][nx] == 1) continue;

            // 推动点：玩家需要站的位置（箱子背后）
            point push_point = update2(state->box[i].x - dx[dir], state->box[i].y - dy[dir]);
            if (push_point.x < 0 || push_point.x >= WIDTH || push_point.y < 0 || push_point.y >= HEIGHT) continue;

            // 新箱子位置
            point box_pushed = update2(nx, ny);

            // ========== 剪枝操作==========
            if (!can_push_back(map, map_1copy, map_2copy, state, i, box_pushed)) {
                continue; // 无法推回原位置，剪枝
            }
            // =====================================
            
            // 计算玩家移动到推动点的路径和代价
            float walk_cost = 0;
            if (state->car.local != push_point.local) {
                if (!CarRountSearch(map, map_1copy, state, NULL, &walk_cost, &state->car, &push_point)) {
                    continue;  // 玩家无法到达推动点
                }
            }

            // 保存动作信息
            moves[count].new_state = *state;
            moves[count].new_state.box[i] = box_pushed;  // 更新箱子位置
            moves[count].new_state.car = state->box[i];   // 玩家站在箱子原位置
            moves[count].box_idx = i;
            moves[count].dir = dir;
            moves[count].cost = walk_cost + 1.0f;  // 推动代价（1.0f）
            count++;
        }
    }
    return count;
}

void calculate_path_for_action(const bool *map, bool *map_1copy, bool *map_2copy, State *state, uint8 box_idx, uint8 dir, rount *out_path) {
    const int8 dx[4] = {0, 0, -1, 1};
    const int8 dy[4] = {-1, 1, 0, 0};

    // 推动点（玩家需站的位置）
    point push_point = update2(state->box[box_idx].x - dx[dir], state->box[box_idx].y - dy[dir]);
    // 新箱子位置
    point box_pushed = update2(state->box[box_idx].x + dx[dir], state->box[box_idx].y + dy[dir]);

    // 计算玩家移动到推动点的路径
    rount move_path[MAX_ROUNT];
    memset(move_path, 0, sizeof(move_path));
    float walk_cost = 0;
    if (state->car.local != push_point.local) {
        if (!CarRountSearch(map, map_1copy, state, move_path, &walk_cost, &state->car, &push_point)) {
            memset(out_path, 0, sizeof(rount));  // 应不会发生（已剪枝）
            return;
        }
    }

    // 拼接移动路径和推动路径
    rount full_path[MAX_ROUNT];
    memset(full_path, 0, sizeof(full_path));
    rount *ptr = full_path;
    uint8 idx = 0;
    while (move_path[idx].loc != 0) *ptr++ = move_path[idx++];  // 玩家移动到推动点

    // 添加推动动作
    ptr->loc = 1.0f;  // 推动距离（1格）
    float angle = atan2f(dx[dir], -dy[dir]) / TRANSFORM;  // 推动方向
    ptr->dir = angle;
    ptr++;
    ptr->loc = 0;  // 终止符（推动动作结束）

    state->car = state->box[box_idx];
    state->box[box_idx] = box_pushed;

    memcpy(out_path, full_path, sizeof(full_path));
}

bool bfs_to_pushable(const bool *map, bool *map_1copy, bool *map_2copy, State *start_state, rount *out_path, State *out_state) {
    static BFSNode queue[MAX_QUEUE];
    int tail = 0; // 不需要 head 了
    static int visited_hash[MAX_QUEUE];
    int visited_count = 0;
    static bool visited[MAX_QUEUE] = {false}; // ?? 新增：标记该节点是否已作为根节点向外扩展过
    uint8 time = 0;

    // 初始化根节点
    BFSNode start_node;
    start_node.state = *start_state;
    start_node.parent_idx = -1;
    start_node.box_idx = 0;
    start_node.dir = 0;
    start_node.cost = 0; // 起点代价为0
    queue[tail++] = start_node;
    visited_hash[visited_count++] = get_state_hash(&start_node.state);

    while (1) {
        // ?? 核心改动：在 [0, tail) 范围内，找 cost 最小且未被 visited 的节点
        int min_idx = -1;
        float min_cost = 1e10; // 一个很大的数
        for (int i = 0; i < tail; i++) {
            if (!visited[i] && queue[i].cost < min_cost) {
                min_cost = queue[i].cost;
                min_idx = i;
            }
        }

        // 如果全找完了都没找到，说明无解
        if (min_idx == -1) break; 

        // 标记该节点已被处理，以后别再选它了
        visited[min_idx] = true; 
        BFSNode cur = queue[min_idx]; // 取出当前最优节点

        // 检查是否可直接推到终点
        PartialSolution test = search_push_only(map, map_1copy, map_2copy, &cur.state);
        if (test.depth > 0) {
            *out_state = cur.state;
            
            push_state path_actions[MAX_PUSH_STATE];  
            uint8 action_count = 0;
            int8 idx = min_idx;  // ?? 注意：这里换成 min_idx
            while (idx > 0) {
                path_actions[action_count].box_idx = queue[idx].box_idx;
                path_actions[action_count].dir = queue[idx].dir;
                idx = queue[idx].parent_idx;
                action_count ++;
            }

            rount total_path[MAX_ROUNT];
            memset(total_path, 0, sizeof(total_path));
            rount *ptr = total_path;
            State middle_state = *start_state;
            for (uint8 i = 0; i < action_count; i ++) {
                uint8 box_idx = path_actions[action_count - 1 - i].box_idx;  
                uint8 dir = path_actions[action_count - 1 - i].dir;
                rount action_path[MAX_ROUNT];
                calculate_path_for_action(map, map_1copy, map_2copy, &middle_state, box_idx, dir, action_path);
                uint16 j = 0;
                while (action_path[j].loc != 0) {
                    *ptr++ = action_path[j];
                    j++;
                }
            }
            memcpy(out_path, total_path, sizeof(total_path));
            return true;
        }

        // 生成所有推动动作
        OneStepAction moves[16];
        int num = generate_one_step_moves(map, map_1copy, map_2copy, &cur.state, moves);
        for (int i = 0; i < num; i++) {
            int h = get_state_hash(&moves[i].new_state);
            bool visited_hash_hit = false;
            for (int j = 0; j < visited_count; j++) {
                if (visited_hash[j] == h) { visited_hash_hit = true; break; }
            }
            if (visited_hash_hit) continue;
            visited_hash[visited_count++] = h;

            // 创建新节点
            BFSNode next;
            next.state = moves[i].new_state;
            next.parent_idx = min_idx;  // ?? 注意：这里换成 min_idx
            next.box_idx = moves[i].box_idx;
            next.dir = moves[i].dir;
            next.cost = cur.cost + moves[i].cost; // 累加真实代价
            queue[tail++] = next;
        }
        time ++;
      if(time > TIME_MAX)
      {
        return false;
      }
    }
    return false;
}


// ==================== 主函数：全局搜索（支持中间状态） ====================
void global_Search_with_intermediate(const bool *map, bool *map_1copy, bool *map_2copy, State *initial_state, bool use_bfs, rount *out_path) {
    State current_state = *initial_state;
    rount total_path[MAX_ROUNT];
    memset(total_path, 0, sizeof(total_path));
    rount *total_ptr = total_path;
    uint8 time = 0;

    while (1) {
        map_change(map, map_1copy, &current_state);
        memcpy(map_2copy, map_1copy, HEIGHT * WIDTH * sizeof(bool));

        PartialSolution part = search_push_only(map, map_1copy, map_2copy, &current_state);
        if (part.depth == BOX_NUM) {
            uint16 i = 0;
            while (part.path[i].loc != 0) {
                *total_ptr++ = part.path[i];
                i++;
            }
            break;
        }
        if (!use_bfs) {
            // 不允许 BFS，无解
            out_path[0].loc = 0;
            return;
        }
        if (part.depth > 0) {
            uint16 i = 0;
            while (part.path[i].loc != 0) {
                *total_ptr++ = part.path[i];
                i++;
            }
            current_state = part.final_state;
        } else {
            rount bfs_path[MAX_ROUNT];
            State new_state;
            if (bfs_to_pushable(map, map_1copy, map_2copy, &current_state, bfs_path, &new_state)) {
                uint16 i = 0;
                while (bfs_path[i].loc != 0) {
                    *total_ptr++ = bfs_path[i];
                    i++;
                }
                current_state = new_state;
            } else {
                out_path[0].loc = 0;
                return;
            }
        }
        time ++;
        if(time > TIME_MAX)
        {
          return;
        }
    }

    // 将路径复制到输出参数
    memcpy(out_path, total_path, sizeof(rount) * (total_ptr - total_path));
    out_path[total_ptr - total_path].loc = 0;
}

void wall_get(const bool *map)
{
    int8 search[9] = {-1 - WIDTH, -WIDTH, 1 - WIDTH, -1, 0, 1, -1 + WIDTH, WIDTH, 1 + WIDTH};
    int8 x_search[9] = {-1, 0, 1, -1, 0, 1, -1, 0, 1};
    int8 y_search[9] = {-1, -1, -1, 0, 0, 0, 1, 1, 1};
    uint8 num = 0;
    for (uint8 i = WIDTH; i < (HEIGHT - 1) * WIDTH; i++) {
        if (i % WIDTH == 0 || (i + 1) % WIDTH == 0) continue;
        else if (map[i] == 1) {
            uint8 x = i % WIDTH;
            uint8 y = i / WIDTH;
            bomb_list[num].local = i;
            for (uint8 j = 0, k = 0; j < 9; j++) {
                if (x + x_search[j] == 0 || x + x_search[j] == WIDTH - 1 ||
                    y + y_search[j] == 0 || y + y_search[j] == HEIGHT - 1 || map[i + search[j]] == 0) {
                    continue;
                } else {
                    bomb_list[num].affect[k] = i + search[j];
                    k++;
                }
            }
            num++;
        }
    }
}

// 将爆炸中心墙体 local 的影响应用到状态 state
void apply_explosion(State *state, uint8 wall_local) {
    // 找到 bomb_list 中对应的墙体
    int8 idx = -1;
    for (uint8 i = 0; i < MAX_WALL; i++) {
        if (bomb_list[i].local == wall_local) { idx = i; break; }
    }
    if (idx == -1) return;
    for (uint8 i = 0; i < 9; i++) {
        uint8 aff = bomb_list[idx].affect[i];
        if (aff == 0) continue;
        // 检查是否已存在
        bool exists = false;
        for (uint8 j = 0; state->dest[j] != 0; j++) {
            if (state->dest[j] == aff) { exists = true; break; }
        }
        if (!exists) {
            uint8 j = 0;
            while (state->dest[j] != 0) j++;
            state->dest[j] = aff;
        }
    }
}

// 比较函数
int cmp_candidate(const void *a, const void *b) {
    return ((BombCandidate*)a)->est_cost - ((BombCandidate*)b)->est_cost;
}

int cmp_combo(const void *a, const void *b) {
    return ((BombCombo*)a)->total_est_cost - ((BombCombo*)b)->total_est_cost;
}

// 检查两个墙体是否在彼此的3x3爆炸范围内（切比雪夫距离 ≤ 1 即重叠）
bool walls_overlap(uint8 wall1_local, uint8 wall2_local) {
    uint8 x1 = wall1_local % WIDTH, y1 = wall1_local / WIDTH;
    uint8 x2 = wall2_local % WIDTH, y2 = wall2_local / WIDTH;
    return func_abs(x1 - x2) <= 1 && func_abs(y1 - y2) <= 1;
}

// 生成所有组合（每个炸弹选一个墙）
uint16 generate_combos(BombCandidate candidates[MAX_TNT_NUM][MAX_WALL], uint8 cand_counts[MAX_TNT_NUM], BombCombo combos[]) {
    uint8 combo_count = 0;
    uint8 indices[MAX_TNT_NUM] = {0};
    while (1) {
        // 检查当前索引是否有效
        bool valid = true;
        for (uint8 b = 0; b < TNT_NUM; b++) {
            if (indices[b] >= cand_counts[b]) {
                valid = false;
                break;
            }
        }
        if (!valid) {
            // 索引无效，移动到下一组
            uint8 b = 0;
            while (b < TNT_NUM) {
                indices[b]++;
                if (indices[b] < cand_counts[b]) break;
                indices[b] = 0;
                b++;
            }
            if (b == TNT_NUM) break;
            continue;
        }

        // 收集本次组合的墙体列表
        uint8 walls[MAX_TNT_NUM];
        for (uint8 b = 0; b < TNT_NUM; b++) {
            walls[b] = candidates[b][indices[b]].wall_local;
        }

        // 检查墙体之间是否爆炸范围重叠
        bool overlap = false;
        for (uint8 i = 0; i < TNT_NUM - 1; i++) {
            for (uint8 j = i + 1; j < TNT_NUM; j++) {
                if (walls_overlap(walls[i], walls[j])) {
                    overlap = true;
                    break;
                }
            }
            if (overlap) break;
        }

        if (!overlap) {
            BombCombo combo;
            combo.total_est_cost = 0;
            for (uint8 b = 0; b < TNT_NUM; b++) {
                combo.items[b].bomb_idx = b;
                combo.items[b].wall_local = walls[b];
                combo.items[b].est_cost = candidates[b][indices[b]].est_cost;
                combo.total_est_cost += combo.items[b].est_cost;
            }
            combos[combo_count++] = combo;
        }

        // 移动到下一个组合
        uint8 b = 0;
        while (b < TNT_NUM) {
            indices[b]++;
            if (indices[b] < cand_counts[b]) break;
            indices[b] = 0;
            b++;
        }
        if (b == TNT_NUM) break;
    }
    return combo_count;
}

// 炸弹推动路径规划（联合 BFS）
bool get_bomb_push_path(const bool *map, bool *map_1copy, bool *map_2copy,
                        State *state, uint8 bomb_idx, uint8 wall_local,
                        rount *out_path, float *out_cost) {
    // 目标墙体坐标
    point target = update1(wall_local);
    // 用于接收推动关键点
    point start_arr[BOX_ROUNT] = {0};
    point end_arr[BOX_ROUNT] = {0};
    point push_start, push_end;

    // 调用 RountSearch，type = true（炸弹模式，允许推墙）
    bool ok = RountSearch(map, map_1copy, map_2copy, state,
                          &state->tnt[bomb_idx], &target,
                          start_arr, end_arr, &push_start, &push_end,
                          NULL, 0, true);
    if (!ok) return false;

    // 生成玩家移动到 push_start 的路径
    rount move_path[MAX_ROUNT];
    memset(move_path, 0, sizeof(move_path));
    if (state->car.local != push_start.local) {
        if (!CarRountSearch(map, map_1copy, state, move_path, NULL, &state->car, &push_start))
            return false;
    }

    // 合并路径：先移动，再推动
    rount full_path[MAX_ROUNT];
    memset(full_path, 0, sizeof(full_path));
    rount *ptr = full_path;
    uint8 idx = 0;
    // 复制移动路径段
    while (move_path[idx].loc != 0) {
        *ptr++ = move_path[idx++];
    }

    // 处理推动部分（与推箱子路径生成完全一致）
    point backup_tnt = state->tnt[bomb_idx];
    if (start_arr[0].local != 0) {
        // 有多步推动：先执行第一次推动
        int8 dx = start_arr[0].x - push_start.x;
        int8 dy = start_arr[0].y - push_start.y;
        ptr->loc = sqrt(dx*dx + dy*dy);
        ptr->dir = atan2(dx, -dy) / TRANSFORM;
        ptr++;
        state->tnt[bomb_idx] = update2(state->tnt[bomb_idx].x + dx, state->tnt[bomb_idx].y + dy);
        map_change(map, map_1copy, state);
        // 后续推动
        Process_Single_Box_Path(start_arr, end_arr, &state->tnt[bomb_idx], &push_end,
                                map_1copy, map_2copy, &ptr);
    } else {
        // 一次推动到终点
        int8 dx = push_end.x - push_start.x;
        int8 dy = push_end.y - push_start.y;
        ptr->loc = sqrt(dx*dx + dy*dy);
        ptr->dir = atan2(dx, -dy) / TRANSFORM;
        ptr++;
        state->tnt[bomb_idx] = update2(state->tnt[bomb_idx].x + dx, state->tnt[bomb_idx].y + dy);
        map_change(map, map_1copy, state);
    }
    state->tnt[bomb_idx] = backup_tnt;
    ptr->loc = 0;
    
    // 更新状态：应用爆炸效果，玩家移动到炸弹原位置，炸弹消失
  	apply_explosion(state, wall_local);
    state->car = push_end;
    state->tnt[bomb_idx].use = 1;

    // 计算总代价
    float cost = 0;
    for (uint8 i = 0; full_path[i].loc != 0; i++) cost += full_path[i].loc;

    memcpy(out_path, full_path, sizeof(rount) * MAX_ROUNT);
    *out_cost = cost;
    return true;
}
                        
bool next_permutation(uint8 *arr, uint8 n) {
    int8 i = n - 2;
    while (i >= 0 && arr[i] >= arr[i+1]) i--;
    if (i < 0) return false;
    uint8 j = n - 1;
    while (arr[j] <= arr[i]) j--;
    uint8 tmp = arr[i]; arr[i] = arr[j]; arr[j] = tmp;
    for (uint8 l = i+1, r = n-1; l < r; l++, r--) {
        tmp = arr[l]; arr[l] = arr[r]; arr[r] = tmp;
    }
    return true;
}

// 炸弹求解主函数（基于曼哈顿距离估计代价）
// 炸弹求解主函数（基于曼哈顿距离估计代价）
bool solve_with_bombs_est(const bool *map, bool *map_1copy, bool *map_2copy, State *initial_state) {
    // 1. 收集每个炸弹的候选墙（曼哈顿距离，去重，未炸）
    BombCandidate candidates[MAX_TNT_NUM][MAX_WALL];
    uint8 cand_counts[MAX_TNT_NUM] = {0};

    for (uint8 b = 0; b < TNT_NUM; b++) {
        for (uint8 w = 0; w < MAX_WALL; w++) {
            if (bomb_list[w].local == 0) break;
            uint8 wall_local = bomb_list[w].local;
            bool destroyed = false;
            for (uint8 i = 0; initial_state->dest[i] != 0; i++) {
                if (initial_state->dest[i] == wall_local) { destroyed = true; break; }
            }
            if (destroyed) continue;
            point bomb_pt = initial_state->tnt[b];
            point wall_pt = update1(wall_local);
            uint8 dist = func_abs(bomb_pt.x - wall_pt.x) + func_abs(bomb_pt.y - wall_pt.y);
            candidates[b][cand_counts[b]].wall_local = wall_local;
            candidates[b][cand_counts[b]].est_cost = dist;
            cand_counts[b]++;
        }
        qsort(candidates[b], cand_counts[b], sizeof(BombCandidate), cmp_candidate);
        // 限制候选墙数量
        if (cand_counts[b] > 5) cand_counts[b] = 5;
    }

    // 2. 生成所有组合（笛卡尔积，并过滤爆炸重叠）
    BombCombo combos[125];
    uint8 combo_count = generate_combos(candidates, cand_counts, combos);
    qsort(combos, combo_count, sizeof(BombCombo), cmp_combo);

    // 3. 按总估计代价升序尝试每个组合
    for (uint8 c = 0; c < combo_count; c++) {
        BombCombo *combo = &combos[c];
        // 提取墙体列表（按炸弹索引）
        uint8 walls[MAX_TNT_NUM];
        for (uint8 b = 0; b < TNT_NUM; b++) {
            walls[b] = combo->items[b].wall_local;
        }

        // 生成所有炸弹顺序的排列
        uint8 order[MAX_TNT_NUM];
        for (uint8 i = 0; i < TNT_NUM; i++) order[i] = i;

        do {
            State cur_state = *initial_state;   // 当前状态（会随顺序更新）
            bool valid = true;
            float total_bomb_cost = 0;
            rount bomb_total_path[MAX_ROUNT];
            memset(bomb_total_path, 0, sizeof(bomb_total_path));
            rount *bomb_ptr = bomb_total_path;

            // 按当前排列顺序处理炸弹
            for (uint8 idx = 0; idx < TNT_NUM; idx++) {
                uint8 bomb_idx = order[idx];
                uint8 wall_local = walls[bomb_idx];

                // 检查墙体是否已被之前的爆炸摧毁
                bool already_destroyed = false;
                for (uint8 j = 0; cur_state.dest[j] != 0; j++) {
                    if (cur_state.dest[j] == wall_local) { already_destroyed = true; break; }
                }
                if (already_destroyed) {
                    valid = false;
                    break;
                }

                // 验证炸弹能否推到该墙体（基于当前状态）
                rount bomb_path[MAX_ROUNT];
                float bomb_cost;
                if (!get_bomb_push_path(map, map_1copy, map_2copy, &cur_state, bomb_idx, wall_local, bomb_path, &bomb_cost)) {
                    valid = false;
                    break;
                }
                total_bomb_cost += bomb_cost;

                // ===== 修复：将本次炸弹路径追加到 bomb_total_path =====
                rount *src = bomb_path;
                while (src->loc != 0) {
                    *bomb_ptr++ = *src++;
                }
            }
            if (!valid) continue;

            // 确保炸弹路径以零终止
            *bomb_ptr = (rount){0, 0};

            // 调用无炸弹求解器（禁用 BFS，因为已通过炸弹打破僵局）
            uint8 saved_tnt = TNT_NUM;
            TNT_NUM = 0;
            rount box_path[MAX_ROUNT];
            global_Search_with_intermediate(map, map_1copy, map_2copy, &cur_state, false, box_path);
            TNT_NUM = saved_tnt;

            if (box_path[0].loc != 0) {
                // 合并总路径：炸弹路径 + 推箱子路径
                rount total_path[MAX_ROUNT];
                memset(total_path, 0, sizeof(total_path));
                rount *ptr = total_path;
                rount *tmp = bomb_total_path;
                while (tmp->loc != 0) {
                    *ptr++ = *tmp++;
                }
                tmp = box_path;
                while (tmp->loc != 0) {
                    *ptr++ = *tmp++;
                }
                *ptr = (rount){0, 0};
                memcpy(rounts, total_path, sizeof(rount) * MAX_ROUNT);
                return true;
            }
        } while (next_permutation(order, TNT_NUM));
    }
    return false;
}

//
// 物体识别路径规划
// 主要目的是规划识别物体图像时的最短路径，经过 box 和 END 四周至少一次
// full_scan: 为 true 则识别全部 2*BOX_NUM 个，为 false 则识别 BOX_NUM-1 个（留一个推测）
//
uint8 object_identify(const bool *map, bool *map_1copy, bool *map_2copy, State *state, bool full_scan)
{
    memset(box_number, -1, MAX_BOX_NUM * sizeof(int8));
    memset(end_number, -1, MAX_BOX_NUM * sizeof(int8));
  
    rount *ptr = ident_rounts;
    point current_pos = CAR;
    uint8 ident_task_num = 0;
    memset(ident_tasks, 0, sizeof(ident_tasks));
    
    // 需要访问的 box 和 END 数量
    uint8 total_targets = 2 * BOX_NUM;
    if (BOX_NUM <= 1) {
        // !full_scan && BOX_NUM <= 1 时不进行扫描
        ptr->loc = 0;
        return 1;
    }
    if(!full_scan)
        total_targets --;
    
    // 标记已访问的目标索引
    bool box_visited[MAX_BOX_NUM] = {false};
    bool end_visited[MAX_BOX_NUM] = {false};
    
    uint8 visited_count = 0;
    
    // 偏移量：上、下、左、右
    int8 dx[] = {0, 0, -1, 1};
    int8 dy[] = {-1, 1, 0, 0};

    // 预处理地图，之后不再改变
    map_change(map, map_1copy, state);

    while(visited_count < total_targets)
    {
        float min_obj_dist = 999999.0f;
        int8 best_obj_idx = -1;
        bool is_box_target = true;
        
        // 第一步：寻找距离最近的物体 (BOX 或 END)
        for(uint8 i = 0; i < BOX_NUM; i++)
        {
            // 检查未访问的 box
            if(!box_visited[i])
            {
                memcpy(map_2copy, map_1copy, HEIGHT * WIDTH * sizeof(bool));
                map_2copy[state->box[i].local] = 0; // 临时清除
                
                float dist = 0;
                if(CarRountSearch(NULL, map_2copy, NULL, NULL, &dist, &current_pos, &state->box[i]))
                {
                    if(dist < min_obj_dist)
                    {
                        min_obj_dist = dist;
                        best_obj_idx = i;
                        is_box_target = true;
                    }
                }
            }
            
            // 检查未访问的 END
            if(!end_visited[i])
            {
                float dist = 0;
                memcpy(map_2copy, map_1copy, HEIGHT * WIDTH * sizeof(bool));
                if(CarRountSearch(NULL, map_2copy, NULL, NULL, &dist, &current_pos, &END[i]))
                {
                    if(dist < min_obj_dist)
                    {
                        min_obj_dist = dist;
                        best_obj_idx = i;
                        is_box_target = false;
                    }
                }
            }
        }
        
        // 第二步：对选定的物体的四个方位进行进一步判断，选择最佳观察点
        if(best_obj_idx != -1)
        {
            point target_obj = is_box_target ? state->box[best_obj_idx] : END[best_obj_idx];
            float min_obs_dist = 999999.0f;
            point best_obs_point = {0};
            bool found_obs = false;

            for(uint8 d = 0; d < 4; d++)
            {
                int8 ox = target_obj.x + dx[d];
                int8 oy = target_obj.y + dy[d];
                
                if(ox <= 0 || ox >= WIDTH - 1 || oy <= 0 || oy >= HEIGHT - 1)
                  continue;
                point obs = update2(ox, oy);
                if(map_1copy[obs.local] == 0)
                {
                    float dist = 0;
                    point obs = update2(ox, oy);
                    memcpy(map_2copy, map_1copy, HEIGHT * WIDTH * sizeof(bool));
                    if(CarRountSearch(NULL, map_2copy, NULL, NULL, &dist, &current_pos, &obs))
                    {
                        if(dist < min_obs_dist)
                        {
                            min_obs_dist = dist;
                            best_obs_point = obs;
                            found_obs = true;
                        }
                    }
                }
            }

            if(found_obs)
            {
                memcpy(map_2copy, map_1copy, HEIGHT * WIDTH * sizeof(bool));
                CarRountSearch(NULL, map_2copy, NULL, ptr, NULL, &current_pos, &best_obs_point);
                while(ptr->loc != 0) ptr++;
                current_pos = best_obs_point;
                
                // 记录识别任务 (车到达的位置及转向角度)
                ident_tasks[ident_task_num].x = best_obs_point.x;
                ident_tasks[ident_task_num].y = best_obs_point.y;
                ident_tasks[ident_task_num].ident_dir = -atan2f((float)(target_obj.x - current_pos.x), (float)-(target_obj.y - current_pos.y)) / TRANSFORM;
                ident_tasks[ident_task_num].is_box = is_box_target;
                ident_tasks[ident_task_num].index = best_obj_idx;
                ident_task_num++;

                if(is_box_target) box_visited[best_obj_idx] = true;
                else end_visited[best_obj_idx] = true;
                
                visited_count++;
            }
            else
            {
                if(is_box_target) box_visited[best_obj_idx] = true;
                else end_visited[best_obj_idx] = true;
                visited_count++;
            }
        }
        else
        {
            return 0;
        }
    }
    
    ptr->loc = 0; // 终止符
    return 2;
}

void aim_set(void)
{
  uint8 is_box = 0;
  uint8 idex;
  uint8 box_sum = 0;
  uint8 end_sum = 0;
  for(uint8 i = 0; i < BOX_NUM; i ++)
  {
    if(box_number[i] == -1)
    {
      is_box = 1;
      idex = i;
    }
    else
      box_sum += box_number[i];
    
    if(end_number[i] == -1)
    {
      is_box = 2;
      idex = i;
    }
    else
      end_sum += end_number[i];
  }
  
  if(is_box != 0)
  {
    if(is_box == 1)
      box_number[idex] = end_sum - box_sum;
    else
      end_number[idex] = box_sum - end_sum;
  }
  
  for(uint8 i = 0; i < BOX_NUM; i ++)
    for(uint8 j = 0; j < BOX_NUM; j ++)
      if(box_number[i] == end_number[j])
        creat_rount[i + j * BOX_NUM] = 1;
}

void end_path_search(const bool *map, bool *map_copy, State *state, rount *Rount)
{
  float best_value = -1;
  int8 chos = -1;
  for(uint8 i = 0; i < 4; i ++)
  {
    float now_value = 0;
    if(CarRountSearch(map, map_copy, state, NULL, &now_value, &CAR, &end_point[i]))
    {
      if(chos == -1 || now_value < best_value)
      {
        chos = i;
        best_value = now_value;
      }
    }
  }
  if(chos != -1)
  {
    CarRountSearch(map, map_copy, state, Rount, NULL, &CAR, &end_point[chos]);
    rount *prt = Rount;
    while(prt->loc != 0)prt++;
    prt->dir = end_point[chos].x > 4.5 ? 90 : -90;
    prt->loc = 0.5;
    //出发方向赋值
    if(chos <= 1)
      AHEAD_DIR = 1;
    else
      AHEAD_DIR = 0;
  }
}
