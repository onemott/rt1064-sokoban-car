# 差异报告: `comp/yusai-2026-06-04` ↔ `comp/juesai2-2026-06-05`

基线: 共同祖先 `73774ee` (4-move-vision 比赛前最后冻结点)

## 统计

```
 Project/CODE/motion_model.c           |  22 ++++--
 Project/CODE/semantic_solver_port.cpp | 127 ++++++++++++++++++++++++++++++++--
 2 files changed, 138 insertions(+), 11 deletions(-)
```

## 详细 diff

```diff
diff --git a/Project/CODE/motion_model.c b/Project/CODE/motion_model.c
index 29daabb..ffe758f 100644
--- a/Project/CODE/motion_model.c
+++ b/Project/CODE/motion_model.c
@@ -263,7 +263,7 @@ float last_body_vx = 0.0f, last_body_vy = 0.0f, last_body_omega = 0.0f;
 const MotionProfileConfig g_profile_normal_move = {
     1.5f,   // v_max  1.0 1.2f
     8.0f,   // a_acc
-    1.8f,   // a_dec 0.9
+    2.0f,   // a_dec 0.9
     0.05f,  // arrive_speed
     8.0f    // min_profile_distance(cm)
 };
@@ -271,7 +271,7 @@ const MotionProfileConfig g_profile_long_push = {
 
     1.5f,   // v_max 1.0 1.2f
     8.0f,   // a_acc  6 
-    1.8f,   // a_dec 0.9
+    2.0,   // a_dec 0.9
     0.05f,  // arrive_speed
     8.0f    // min_profile_distance(cm)
 };
@@ -279,12 +279,20 @@ const MotionProfileConfig g_profile_long_push = {
 // 目的: 接触箱侧瞬间不冲, 横向过冲留缓冲. 速度牺牲 1 档换精度.
 // 与 long_push (a_acc=6) 的区别: 起步更肉 (a_acc=3), 末端更早刹车 (a_dec=3),
 // 巡航速度上限更低 (v_max=0.6), 任何距离都走梯形 (min_profile_distance=0).
+//const MotionProfileConfig g_profile_short_slide = {
+//    1.2f,   // v_max 2218 0.6f 0.8f
+//    6.0f,   // a_acc
+//    1.8f,   // a_dec 0.9
+//    0.05f,  // arrive_speed
+//    0.0f    // min_profile_distance(cm) — 哪怕 1 格也走梯形
+//};
+
 const MotionProfileConfig g_profile_short_slide = {
-    1.2f,   // v_max 2218 0.6f 0.8f
-    6.0f,   // a_acc
-    1.8f,   // a_dec 0.9
-    0.05f,  // arrive_speed
-    0.0f    // min_profile_distance(cm) — 哪怕 1 格也走梯形
+    0.7f,   // v_max
+    3.0f,   // a_acc
+    3.0f,   // a_dec
+    0.05f,  // arrive_speed     // 不动
+    0.0f    // min_profile_distance  // 不动
 };
 extern int openmv_frame_dt_ms;
 extern volatile uint32_t openmv_car_update_tick_ms;
diff --git a/Project/CODE/semantic_solver_port.cpp b/Project/CODE/semantic_solver_port.cpp
index a4413a0..859388c 100644
--- a/Project/CODE/semantic_solver_port.cpp
+++ b/Project/CODE/semantic_solver_port.cpp
@@ -32,6 +32,23 @@
 #define TURN_FACE_BIAS_180_CCW_DEG   (1.0f)   // 逆时针 180° 旋转前, current_angle += 此值
 //------------------------------------------------
 
+// [LONG-MOVE-SEG 2026-06-06] 长距离全局点位移动拆段
+//   目的: 把单次 > LONG_MOVE_SEGMENT_THRESHOLD_CM 的全局点位移动按主轴方向
+//         拆成多段, 每段都走完整的"段前视觉引导 + 段内里程计闭环 + 段后复检"流程.
+//         通过在每段起点都重置 odom/KF (move_to_grid_visual_guided_float 内部
+//         段前会调用 pose_observer_reset + simple_kf_init) 来切断长距离 odom
+//         漂移累积.
+//   触发条件: 主轴距离 > 阈值 且 副轴距离 < LONG_MOVE_SEGMENT_1D_NOISE_CM
+//             (视为 1D 移动). 2D 移动 (副轴 > 噪声容差) 不拆段, 走原有
+//             "内部多段 (最多 5 段)" 机制 (move_to_grid_visual_guided_float 内部).
+//   关闭: 设 LONG_MOVE_SEGMENT_ENABLED = 0 即可恢复单次行为, 不影响任何现有逻辑.
+//   调试: SDBG 日志前缀 [LONG-MOVE-SEG].
+#define LONG_MOVE_SEGMENT_ENABLED          (1)    // 总开关: 0=关闭(单次行为), 1=开启(长距离拆段)
+#define LONG_MOVE_SEGMENT_THRESHOLD_CM     (60.0f) // 单段最大主轴距离 (cm), 默认 60cm = 3 格
+#define LONG_MOVE_SEGMENT_1D_NOISE_CM      (0.5f)  // 副轴 < 此值视为单轴移动 (cm), 默认 5mm (远低于 ABS 噪声, 等价于"副轴必须为 0")
+#define LONG_MOVE_SEGMENT_MAX_SUBMOVES     (8)     // 单次全局移动最大拆段数 (防极端情况)
+//------------------------------------------------
+
 extern "C" {
     #include "zf_gpio.h"
 }
@@ -833,10 +850,13 @@ static bool semantic_manual_consume_visual_segment_limits_float(float target_row
                                                                 float target_col_1based,
                                                                 MoveResult *result);
 
-static bool semantic_execute_visual_guided_float(float target_row_1based,
-                                                 float target_col_1based,
-                                                 uint8_t axis_lock_enable,
-                                                 MoveResult *result)
+// [LONG-MOVE-SEG 2026-06-06] 单次执行路径 (原行为), 拆段循环体复用此函数.
+//   跟原 semantic_execute_visual_guided_float 函数体完全一致, 拆段包装只负责
+//   切目标, 不修改内部任何逻辑. 关闭拆段时, 拆段包装直接调此函数, 行为 0 差异.
+static bool semantic_execute_visual_guided_float_single(float target_row_1based,
+                                                        float target_col_1based,
+                                                        uint8_t axis_lock_enable,
+                                                        MoveResult *result)
 {
     if (result == RT_NULL) {
         return false;
@@ -872,6 +892,105 @@ static bool semantic_execute_visual_guided_float(float target_row_1based,
     return true;
 }
 
+// [LONG-MOVE-SEG 2026-06-06] 拆段包装. 检测主轴距离, 大于阈值且为 1D 移动时
+//   按主轴步进切子目标, 每段都走 semantic_execute_visual_guided_float_single
+//   (原行为). 其它情况 (短距离 / 2D / 无 ABS) 直接调 single, 等价原行为.
+//   关闭时: LONG_MOVE_SEGMENT_ENABLED = 0 整段 #if 0 掉, 调用方零感知.
+static bool semantic_execute_visual_guided_float(float target_row_1based,
+                                                 float target_col_1based,
+                                                 uint8_t axis_lock_enable,
+                                                 MoveResult *result)
+{
+    if (result == RT_NULL) {
+        return false;
+    }
+
+#if !LONG_MOVE_SEGMENT_ENABLED
+    // 拆段关闭: 原行为, 单次调用
+    return semantic_execute_visual_guided_float_single(target_row_1based,
+                                                       target_col_1based,
+                                                       axis_lock_enable,
+                                                       result);
+#else
+    // 拆段开启: 先读 ABS 当前格, 计算主轴距离 + 副轴噪声判断
+    OpenmvAbsDebugSnapshot snap;
+    int have_snap = (openmv_abs_debug_snapshot_read(&snap) && snap.valid && snap.parse_ok);
+    if (!have_snap) {
+        // 无 ABS: 不拆段, 跟原行为一致 (move_to_grid_visual_guided_float 内部仍会等 ABS)
+        SDBG_LOG("[LONG-MOVE-SEG] no ABS, skip split target=(%.2f,%.2f)\n",
+                   (double)target_row_1based, (double)target_col_1based);
+        return semantic_execute_visual_guided_float_single(target_row_1based,
+                                                           target_col_1based,
+                                                           axis_lock_enable,
+                                                           result);
+    }
+
+    const float cur_row_g = snap.abs_row;
+    const float cur_col_g = snap.abs_col;
+    const float dr = target_row_1based - cur_row_g;
+    const float dc = target_col_1based - cur_col_g;
+    const float abs_dr = fabsf(dr);
+    const float abs_dc = fabsf(dc);
+    const float max_axis = (abs_dr > abs_dc) ? abs_dr : abs_dc;
+    const float min_axis = (abs_dr > abs_dc) ? abs_dc : abs_dr;
+    const float threshold_cells = LONG_MOVE_SEGMENT_THRESHOLD_CM / GRID_X_UNIT;
+    const float noise_cells = LONG_MOVE_SEGMENT_1D_NOISE_CM / GRID_X_UNIT;
+
+    // 短距离 / 2D 移动: 不拆段
+    const int is_single_axis = (min_axis < noise_cells) ? 1 : 0;
+    if (!is_single_axis || max_axis <= threshold_cells) {
+        return semantic_execute_visual_guided_float_single(target_row_1based,
+                                                           target_col_1based,
+                                                           axis_lock_enable,
+                                                           result);
+    }
+
+    // 长距离 1D 移动: 拆段. 副轴保持当前值 (即丢掉 < 5mm 噪声), 主轴按步进到目标.
+    const int is_col_dominant = (abs_dc >= abs_dr);
+    int n_steps = (int)ceilf(max_axis / threshold_cells);
+    if (n_steps < 1) n_steps = 1;
+    if (n_steps > LONG_MOVE_SEGMENT_MAX_SUBMOVES) n_steps = LONG_MOVE_SEGMENT_MAX_SUBMOVES;
+
+    SDBG_LOG("[LONG-MOVE-SEG] split 1D: target=(%.2f,%.2f) cur=(%.2f,%.2f) dr=%.2f dc=%.2f n=%d threshold=%.0fcm dominant=%s\n",
+               (double)target_row_1based, (double)target_col_1based,
+               (double)cur_row_g, (double)cur_col_g,
+               (double)dr, (double)dc,
+               n_steps, (double)LONG_MOVE_SEGMENT_THRESHOLD_CM,
+               is_col_dominant ? "col" : "row");
+
+    for (int k = 0; k < n_steps; ++k) {
+        float progress_cells = (float)(k + 1) * threshold_cells;
+        if (progress_cells > max_axis) progress_cells = max_axis;
+
+        float sub_r, sub_c;
+        if (is_col_dominant) {
+            sub_r = cur_row_g;  // 副轴保持当前值 (1D 移动无副轴分量)
+            sub_c = cur_col_g + ((dc >= 0.0f) ? progress_cells : -progress_cells);
+        } else {
+            sub_r = cur_row_g + ((dr >= 0.0f) ? progress_cells : -progress_cells);
+            sub_c = cur_col_g;  // 副轴保持当前值
+        }
+
+        SDBG_LOG("[LONG-MOVE-SEG] sub %d/%d target=(%.2f,%.2f) progress=%.2fcells\n",
+                   k + 1, n_steps, (double)sub_r, (double)sub_c, (double)progress_cells);
+
+        if (!semantic_execute_visual_guided_float_single(sub_r, sub_c, axis_lock_enable, result)) {
+            SDBG_LOG("[LONG-MOVE-SEG] sub %d/%d interrupted, abort chain\n", k + 1, n_steps);
+            return false;
+        }
+        if (!semantic_move_result_allows_progress(*result)) {
+            // 任一子段失败: 保留原调用方"看到失败 result"的语义, 退出循环
+            SDBG_LOG("[LONG-MOVE-SEG] sub %d/%d failed result=%s, abort chain\n",
+                       k + 1, n_steps, move_result_name(*result));
+            return true;
+        }
+    }
+    SDBG_LOG("[LONG-MOVE-SEG] all %d sub-moves done, final result=%s\n",
+               n_steps, move_result_name(*result));
+    return true;
+#endif /* LONG_MOVE_SEGMENT_ENABLED */
+}
+
 static bool semantic_manual_consume_visual_segment_limits(int target_row, int target_col, MoveResult *result)
 {
     if (result == RT_NULL) {
```
