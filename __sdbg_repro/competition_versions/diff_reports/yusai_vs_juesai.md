# 差异报告: `comp/yusai-2026-06-04` ↔ `comp/juesai-2026-06-05`

基线: 共同祖先 `73774ee` (4-move-vision 比赛前最后冻结点)

## 统计

```
 Project/CODE/motion_model.c           | 22 +++++++++++++++-------
 Project/CODE/semantic_solver_port.cpp |  2 +-
 2 files changed, 16 insertions(+), 8 deletions(-)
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
index a4413a0..76faf73 100644
--- a/Project/CODE/semantic_solver_port.cpp
+++ b/Project/CODE/semantic_solver_port.cpp
@@ -15,7 +15,7 @@
 // 范围建议 [-5.0, +5.0], 超过 ±5° 风险较大; 设为 0.0f 即关闭补偿。
 //#define SECOND_DEPARTURE_ANGLE_BIAS_DEG  (3.2f)
 //------------------------------------------------
-#define SECOND_DEPARTURE_ANGLE_BIAS_DEG  (0.0f)
+#define SECOND_DEPARTURE_ANGLE_BIAS_DEG  (1.0f)
 
 // 2026-06-05: turn_to_face_static 通用偏置 (按"实际旋转方向 + 角度"分类).
 //   目的: 在调 turn_to_angle 之前, 对 current_angle 手动偏置, 补偿陀螺仪积分漂移
```
