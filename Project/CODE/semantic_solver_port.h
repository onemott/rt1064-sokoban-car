#pragma once

// 调试宏：设置为 1 启用 Phase 0 视觉校准后的暂停机制，0 则禁用（默认不暂停）
#define ENABLE_PHASE0_PAUSE 0

// 校准开关：设置为 1 启用 Phase 0 视觉校准，0 则跳过校准直接使用里程计位置
#define ENABLE_PHASE0_CALIBRATION 0

// 自动执行开关：设置为 1 启用接收地图后自动执行任务，0 则等待手动调试指令
#define ENABLE_AUTO_SOLVE 0

// 按键单步调试开关：
// 1 = 启用“按键5发车拿图 / 按键4启动 Phase0 / 按键3继续下一断点”
// 0 = 关闭按键单步调试，求解器不在断点处暂停
#define ENABLE_BUTTON_STEP_DEBUG 1

// 导出宏供其他文件使用
#define IS_AUTO_SOLVE_ENABLED() (ENABLE_AUTO_SOLVE)

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "point.h"
#include "motion_model.h"

// SDRAM Allocation Helpers (Declared here, defined in cpp)
extern "C" {
    void* solver_malloc(size_t size);
    void solver_free(void* ptr);
}

extern "C" void semantic_preview_map_openmv(const char* map_16x12);
extern "C" void semantic_solve_openmv_path(const char* map_16x12);
extern "C" void semantic_preview_map_openmv_wifi(const char* map_16x12);
extern "C" void semantic_solve_openmv_path_wifi(const char* map_16x12);
extern "C" void semantic_update_map_cache(const char* map_data);
extern "C" void semantic_init_pos_from_map(const char* map_data);
extern "C" int semantic_manual_is_enabled(void);
extern "C" void semantic_manual_on_wait_map(void);
extern "C" void semantic_manual_on_map_ready(void);
extern "C" int semantic_manual_phase0_start(void);
extern "C" int semantic_manual_continue(void);
extern "C" int semantic_manual_get_state(void);
extern "C" const char* semantic_manual_get_state_name(void);
extern "C" void semantic_set_demo_enabled(int enabled);
extern "C" void semantic_set_mode(int argc, char** argv); // 0=Classic, 1=Semantic

// Global Placement New
inline void* operator new(size_t, void* ptr) { return ptr; }
inline void operator delete(void*, void*) {}

// -----------------------------------------------------------------------------
// Minimal Container Implementations (No STL)
// -----------------------------------------------------------------------------

// Simple Vector (Dynamic Array)
template <typename T>
class SimpleVector {
public:
    T* data;
    int size;
    int capacity;

    SimpleVector(int initial_cap = 16) {
        size = 0;
        capacity = initial_cap;
        data = (T*)solver_malloc(sizeof(T) * capacity);
        if (data) memset(data, 0, sizeof(T) * capacity);
    }

    // Copy Constructor
    SimpleVector(const SimpleVector& other) {
        size = other.size;
        capacity = other.capacity;
        data = (T*)solver_malloc(sizeof(T) * capacity);
        if (data) {
            memset(data, 0, sizeof(T) * capacity);
            for(int i=0; i<size; ++i) data[i] = other.data[i];
        }
    }

    // Assignment Operator
    SimpleVector& operator=(const SimpleVector& other) {
        if (this != &other) {
            // Reallocate only if needed, or free then alloc
            // For simplicity/safety with current heap issues:
            if (data) {
                 for(int i=0; i<size; ++i) data[i].~T();
                 solver_free(data);
                 data = NULL;
            }
            
            size = other.size;
            capacity = other.capacity;
            if (capacity > 0) {
                data = (T*)solver_malloc(sizeof(T) * capacity);
                if (data) {
                    memset(data, 0, sizeof(T) * capacity);
                    for(int i=0; i<size; ++i) data[i] = other.data[i];
                }
            } else {
                data = NULL;
            }
        }
        return *this;
    }

    ~SimpleVector() {
        if (data) {
            for(int i=0; i<size; ++i) data[i].~T();
            solver_free(data);
            data = NULL; // Mark as freed
        }
    }

    void push_back(const T& val) {
        if (size >= capacity) {
            int new_capacity = capacity == 0 ? 16 : capacity * 2;
            T* new_data = (T*)solver_malloc(sizeof(T) * new_capacity);
            if (new_data) {
                memset(new_data, 0, sizeof(T) * new_capacity);
                for(int i=0; i<size; ++i) {
                    new_data[i] = data[i];
                    data[i].~T(); // Destroy old instance after copy
                }
                if (data) solver_free(data);
                data = new_data;
                capacity = new_capacity;
            } else {
                // Allocation failed, handling?
                return; 
            }
        }
        if (data) data[size++] = val;
    }

    void clear() { 
        for(int i=0; i<size; ++i) data[i].~T();
        size = 0; 
    }
    bool empty() const { return size == 0; }
    
    T& operator[](int index) { return data[index]; }
    const T& operator[](int index) const { return data[index]; }
};

// Simple Queue (Deque wrapper)
template <typename T>
class SimpleQueue {
public:
    SimpleVector<T> container;
    int front_idx;

    SimpleQueue() : front_idx(0) {}

    void push(const T& val) { container.push_back(val); }
    
    void pop() {
        if (front_idx < container.size) front_idx++;
        // Optional: periodic cleanup/memmove if needed, but for BFS usually fine if memory allows
    }

    T front() {
        return container[front_idx];
    }

    bool empty() { return front_idx >= container.size; }
    void clear() { container.clear(); front_idx = 0; }
};

// -----------------------------------------------------------------------------
// Semantic Solver Definitions
// -----------------------------------------------------------------------------

enum class ActionType {
    MOVE,
    PUSH,
    EXPLODE
};

struct Action {
    ActionType type;
    point pos; 
    char box_char; 
    point player_to; 
};

// Fixed size limits for static maps to avoid complex map implementation
#define MAX_BOXES 16
#define MAX_TARGETS 16

struct BoxEntry {
    char id;
    point pos;
    bool active;
    bool show_id;
    bool verified;     // New: Has been identified by camera
    char real_id;      // New: The actual ID ('A'-'J')
};

struct TargetEntry {
    char id;
    point pos;
    bool show_id;
    bool verified;     // New: Has been identified by camera
    char real_id;      // New: The actual ID ('0'-'9')
};

class SemanticSolver {
public:
    int rows, cols;
    // Map data: fixed size 2D array pointer (allocated in parse_map)
    char** grid; 
    
    // Simple Arrays for objects
    BoxEntry boxes[MAX_BOXES];
    int box_count;
    
    TargetEntry targets[MAX_TARGETS];
    int target_count;
    
    point bombs[MAX_BOXES]; // Treat bombs like boxes for storage
    int bomb_count;
    
    point player;
    
    // Mapping: Box Char -> Target Char
    struct { char box; char target; } mapping[MAX_BOXES];
    int mapping_count;

    // Identification State
    volatile bool waiting_for_id;
    volatile char incoming_id;
    
    // Game Mode: 0 = Classic (No ID), 1 = Semantic (With ID)
    int game_mode;

    SemanticSolver(const char* map_str);
    ~SemanticSolver();
    
    void parse_map(const char* map_str);
    void infer_mapping();
    void print_grid() const;
    void draw_grid_lcd() const; // LCD drawing
    void solve();
    void set_path_capture(SimpleVector<point>* capture);
    void notify_id(char id); // Callback for WiFi/UART

private:
    mutable bool grid_drawn;

    // Helper methods
    bool is_wall(int r, int c) const;
    bool is_bomb(point p) const;
    point get_box_pos(char id) const;
    void set_box_pos(char id, point p);
    
    // Search
    SimpleVector<point> get_neighbors(point p);
    SimpleVector<point> bfs_path(point start, point end, const SimpleVector<point>& obstacles);
    int heuristic(point a, point b);
    
    SimpleVector<point> astar_path_through_walls(point start, point end);
    
    // Task System
    enum class TaskType { TASK_BOX, TASK_BOMB };
    struct Task {
        TaskType type;
        char id;       
        point target;  
        int priority;  
        int cost;
        int benefit;
    };
    
    SimpleVector<Task> evaluate_tasks(const SimpleVector<char>& pending_tasks);
    int calculate_bomb_benefit(point wall_pos, point box_pos, point box_target);
    SimpleVector<point>* path_capture;

    struct SubtaskResult {
        bool success;
        char box_char;
        point new_box_pos;
        SimpleVector<Action> path;
        point new_player_pos;
    };
    
    SubtaskResult solve_subtask(char box_char, point target_pos_override = point(-1, -1));
    SubtaskResult solve_subtask_by_pos(point start_pos, point target_pos);
    
    struct BufferResult {
        bool success;
        char box_char;
        point target_pos;
        SimpleVector<Action> path;
        point new_player_pos;
    };
    BufferResult find_buffer_move();
    
    bool execute_bomb_task(point target_wall);
    bool execute_plan_step_by_step(const SimpleVector<Action>& plan, float final_offset_x = 0.0f, float final_offset_y = 0.0f);
    
    // Helpers
    bool is_occupied(point p) const;
    bool is_dead_end(point p);
    SimpleVector<point> bfs_path_ignore_boxes(point start, point end);
    SimpleVector<point> get_walls_in_path(const SimpleVector<point>& path);
    int get_path_cost(point start, point end);
    
    // Pure Pursuit & Smoothing
    SimpleVector<PathPoint> generate_smoothed_path(const SimpleVector<point>& grid_path);
    bool execute_pure_pursuit_plan(const SimpleVector<Action>& raw_plan, float final_offset_x = 0.0f, float final_offset_y = 0.0f);
    
    // Mobility Analysis
    void compute_reachable(point start, bool visited[32][32]);
    int count_pushable_moves_for_box(char box_id);
    
    // Logging System
    static const int LOG_HISTORY = 20;
    static const int LOG_WIDTH = 128;
    char log_buffer[LOG_HISTORY][LOG_WIDTH];
    int log_head = 0; // Index of the NEWEST message
    void solver_log(const char* fmt, ...);

    // Solver pose sync state machine:
    // WAIT_RELOCALIZE means ">1 grid mismatch without fresh global confirmation", so the solver
    // must stop discrete execution and request one explicit relocalization check before hard desync.
    enum class PoseSyncState {
        ALIGNED = 0,
        SOFT_SYNCED,
        WAIT_RELOCALIZE,
        DESYNC_LATCHED
    };
    PoseSyncState pose_sync_state;
    point pose_sync_last_expected;
    point pose_sync_last_observed;
    void reset_pose_sync_state();
    bool handle_pose_sync_after_motion(point& player_pos, point expected_pos, const char* stage_tag);
    
    // Dead Loop Prevention
    char last_buffer_id = 0;
    point last_buffer_from = point(-1, -1);
    
    // Status Reporting
    char last_action_status[64];
};
