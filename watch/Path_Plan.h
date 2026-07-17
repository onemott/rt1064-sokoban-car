#ifndef __PATH_PLAN_H
#define __PATH_PLAN_H
#include "zf_common_typedef.h"

typedef struct A_point A_point;

#define HEIGHT                 16                        // ï¿½ï¿½
#define WIDTH                  12                        // ï¿½ï¿½
#define MAX_BOX_NUM            5                         // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
#define MAX_TNT_NUM            5                         // Õ¨ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
#define MAX_POT_PATH       MAX_BOX_NUM * MAX_BOX_NUM     // ï¿½ï¿½ï¿½ï¿½Â·ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
#define TIME_MAX             HEIGHT * WIDTH              // ï¿½ï¿½Ê±ï¿½Ğ¶ï¿½
#define MAP_SIZE             TIME_MAX

//ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ÖµÆ«Ğ¡
#define MAX_A1_POINTS  200           // ï¿½ï¿½ï¿½A*ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Â·ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
#define MAX_A2_POINTS  200           // ï¿½ï¿½ï¿½A*ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ğ§ï¿½ï¿½Õ¨Ì½ï¿½ï¿½ï¿½ï¿½
#define MAX_1_POINTS   200           // ï¿½ï¿½ï¿½Â·ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿
#define MAX_2_POINTS   200           // ï¿½ï¿½ï¿½Â·ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½(ï¿½ï¿½ï¿½ï¿½)

#define MAX_ROUNT      50           // ï¿½ï¿½ï¿½Â·ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
#define BOX_ROUNT      20            // ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Â·ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½
#define MAX_WALL  (HEIGHT - 2) * (WIDTH - 2)          // ï¿½ï¿½ï¿½Ç½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½

#define MAX_QUEUE      50            //×î´óĞÂ×´Ì¬ÊıÁ¿
#define MAX_PUSH_STATE 20            //×î´ó½¨Á¢ĞÂ×´Ì¬ÍÆ¶¯´ÎÊı

//×¢ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½mapï¿½ï¿½0Îªï¿½Õ£ï¿½1ÎªÇ½
//mapÎªboolï¿½ï¿½ï¿½ï¿½

//×´Ì¬ï¿½á¹¹ï¿½ï¿½

typedef struct
{
  uint8 x;
  uint8 y;
  uint8 local;
  
  bool use;
} point;

typedef struct
{
  point car;
  point box[MAX_BOX_NUM];
  point tnt[MAX_TNT_NUM];
  
  uint8 dest[MAX_TNT_NUM * 9];
} State;

//ï¿½ï¿½ï¿½ï¿½Ê½ï¿½á¹¹ï¿½ï¿½

struct A_point
{
  int8 dir;
  uint8 local;
  uint8 car_local;
  
  uint16 parent;
  
  float g;
  uint8 h;
  float f;
  
  A_point *next;
};

//ï¿½ï¿½ï¿½È¶ï¿½ï¿½ï¿½

typedef struct
{
  A_point *first;
} A_open_list;

//ï¿½Õ¶ï¿½ï¿½ï¿½

typedef struct
{
  int8 dir;
  uint8 local;
  uint8 car_local;
  
  uint16 parent;
  uint16 list;
} A_close_list;

//ï¿½ï¿½Õ¨Ó°ï¿½ï¿½

typedef struct
{
  uint8 local;
  uint8 affect[9];
} bomb_loc;

//ï¿½Ú´ï¿½ï¿½

typedef struct {
  A_point A1_point_pool[MAX_A1_POINTS];
  uint16 A1_point_free_stack[MAX_A1_POINTS];
  uint16 A1_point_free_top;
  
  A_point A2_point_pool[MAX_A2_POINTS];
  uint16 A2_point_free_stack[MAX_A2_POINTS];
  uint16 A2_point_free_top;
  
  bool initialized;
} memory_pool_t;

//è·¯å¾„

typedef struct {
  float dir;      //è§’åº¦ï¼šä»¥åŒ—ä¸º0ï¼Œé¡ºæ—¶é’ˆæ—‹è½¬ï¼Œæ­£ï¼›ç„¶ååˆå§‹æ–¹å‘æœä¸Šï¼Œç„¶åå åŠ pid
  float loc;      //æ­¤æ—¶ä½¿ç”¨è·ç¦»
} rount;

// ==================== Êı¾İ½á¹¹ ====================
typedef struct {
    uint8 depth;                // ÒÑÍê³ÉµÄÏä×ÓÊı
    float cost;                 // ×Ü´ú¼Û
    rount path[MAX_ROUNT];      // Â·¾¶¶Î
    State final_state;          // Ö´ĞĞºóµÄ×´Ì¬
} PartialSolution;

typedef struct {
    State state;        // µ±Ç°×´Ì¬£¨Ïä×Ó¡¢Íæ¼ÒÎ»ÖÃ£©
    int8 parent_idx;   // ¸¸½ÚµãÔÚ¶ÓÁĞÖĞµÄË÷Òı£¨-1±íÊ¾¸ù½Úµã£©
    uint8 box_idx;      // ÍÆ¶¯µÄÏä×ÓË÷Òı
    uint8 dir;          // ÍÆ¶¯·½Ïò£¨0:ÉÏ,1:ÏÂ,2:×ó,3:ÓÒ£©
    float cost;         // µ±Ç°×Ü´ú¼Û
} BFSNode;

typedef struct {
    State new_state;    // ÍÆ¶¯ºóµÄĞÂ×´Ì¬
    uint8 box_idx;      // ÍÆ¶¯µÄÏä×ÓË÷Òı
    uint8 dir;          // ÍÆ¶¯·½Ïò
    float cost;         // ¶¯×÷´ú¼Û£¨Íæ¼ÒÒÆ¶¯+ÍÆ¶¯£©
} OneStepAction;

// è¯†åˆ«ä»»åŠ¡ç»“æ„ä½“
typedef struct {
    uint8 x;               // è§‚å¯Ÿç‚¹ x åæ ‡ (è½¦åˆ°è¾¾çš„ä½ç½®)
    uint8 y;               // è§‚å¯Ÿç‚¹ y åæ ‡ (è½¦åˆ°è¾¾çš„ä½ç½®)
    float ident_dir;       // è½¬å‘è§’åº¦
    bool is_box;           // æ˜¯å¦ä¸ºç®±å­ (true: box, false: END)
    uint8 index;           // å¯¹åº”ç‰©ä½“åœ¨æ•°ç»„ä¸­çš„åºå·
} IdentifyTask;

typedef struct {
  uint8 box_idx;
  uint8 dir;
} push_state;

// Õ¨µ¯Ïà¹ØÊı¾İ½á¹¹
typedef struct {
    uint8 wall_local;
    uint8 est_cost;
} BombCandidate;

typedef struct {
    uint8 bomb_idx;
    uint8 wall_local;
    uint8 est_cost;
} ComboItem;

typedef struct {
    ComboItem items[MAX_TNT_NUM];
    uint8 total_est_cost;
} BombCombo;

//å…¨å±€å˜é‡
extern memory_pool_t g_memory_pool;
extern rount rounts[MAX_ROUNT];
extern rount ident_rounts[MAX_ROUNT]; 
extern IdentifyTask ident_tasks[MAX_BOX_NUM * 2];
extern bool creat_rount[MAX_POT_PATH];
extern int8 Lir[4];
extern int8 Dir[4];
extern State Start_state;
extern point CAR;
extern uint8 BOX_NUM;
extern uint8 END_NUM;
extern uint8 TNT_NUM;
extern point END[MAX_BOX_NUM];
extern bomb_loc bomb_list[MAX_WALL];
extern int8 box_number[MAX_BOX_NUM];
extern int8 end_number[MAX_BOX_NUM];


point update1(uint8 local);
point update2(uint8 x, uint8 y);
void memory_pool_init(void);                
A_point* alloc_A_point(uint8 num);       
void free_A_point(A_point* node, uint8 num);
uint16 get_A_point_free_count(uint8 num);   
void A_point_pool_reset(uint8 num);         
void A_mainten(A_close_list *close, uint16 *close_num, A_point *first);
void A_priorty(A_open_list *open, A_point *add);
void rount_plan(rount *Rount, float *value, A_close_list *close, uint16 close_num);
void map_change(const bool *map, bool *map_copy, State *state);
void car_search(A_open_list *open, A_close_list *close, uint16 close_num, bool *map, point *end);
bool CarRountSearch(const bool *map, bool *map_copy, State *state, rount *Rount, float *value, point *begin, point *End);
void Check_And_Process(A_open_list *open, A_point *add, A_close_list *close, uint16 close_num, bool *map, bool *map_copy);
void A_path_reconstruct(A_close_list *close, uint16 close_num, point *start, point *end, point *push_start, point *push_end);
void A_search(A_open_list *open, A_close_list *close, uint16 close_num, bool *map, bool *map_copy, point *end, point *skip_list, uint8 skip_count, bool type);
bool RountSearch(const bool *map, bool *map_1copy, bool *map_2copy, State *state, point *begin, point *End, point *start, point *end, point *push_start, point *push_end, point *skip_list, uint8 skip_count, bool type);
void Process_Single_Box_Path(point *start_arr, point *end_arr, point *box, point *push_end, bool *map, bool *map_copy, rount **ptr);
uint32 get_state_hash(State *s);
void enumerate_push_only(const bool *map, bool *map_1copy, bool *map_2copy, State *state, uint8 depth, float current_cost, rount *current_path, uint8 *order, uint8 *assign, bool *box_used, bool *target_used, uint8 n, PartialSolution *best);
PartialSolution search_push_only(const bool *map, bool *map_1copy, bool *map_2copy, State *state);
                                bool can_push_back(const bool *map, bool *map_1copy, bool *map_2copy, State *state, int box_idx, point new_pos);
                                void calculate_path_for_action(const bool *map, bool *map_1copy, bool *map_2copy, State *state, uint8 box_idx, uint8 dir, rount *out_path);
uint8 generate_one_step_moves(const bool *map, bool *map_1copy, bool *map_2copy, State *state, OneStepAction moves[]);
bool bfs_to_pushable(const bool *map, bool *map_1copy, bool *map_2copy, State *start_state, rount *out_path, State *out_state);
void global_Search_with_intermediate(const bool *map, bool *map_1copy, bool *map_2copy, State *initial_state, bool use_bfs, rount *out_path);
//Õ¨µ¯²¿·Ö
void wall_get(const bool *map);
void apply_explosion(State *state, uint8 wall_local);
int cmp_candidate(const void *a, const void *b);
int cmp_combo(const void *a, const void *b);
bool walls_overlap(uint8 wall1_local, uint8 wall2_local);
uint16 generate_combos(BombCandidate candidates[MAX_TNT_NUM][MAX_WALL], uint8 cand_counts[MAX_TNT_NUM], BombCombo combos[]);
bool get_bomb_push_path(const bool *map, bool *map_1copy, bool *map_2copy,
                        State *state, uint8 bomb_idx, uint8 wall_local,
                        rount *out_path, float *out_cost);
bool next_permutation(uint8 *arr, uint8 n);
bool solve_with_bombs_est(const bool *map, bool *map_1copy, bool *map_2copy, State *initial_state);
//Ê¶±ğ²¿·Ö
uint8 object_identify(const bool *map, bool *map_1copy, bool *map_2copy, State *state, bool full_scan);
void aim_set(void);
void end_path_search(const bool *map, bool *map_copy, State *state, rount *Rount);

#endif
