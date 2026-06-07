# 差异报告: `main` ↔ `comp/yusai-2026-06-04`

## 上下文

- `main` HEAD: `e7af290` (含本次 README commit, 但 src 文件未变, 等价于 a801a6b 的 src 状态)
  - 比赛后: 6 个 commit, 主要在 solver/serial/CHANGELOG
- `comp/yusai-2026-06-04` HEAD: `c6dc12d`
  - 比赛现场: 1 个 commit, 比赛预赛版 (v0.2.0-prelim) 工作区修改快照
- 共同祖先: `73774ee` (比赛前最后冻结点)

## 统计 (源码 .c/.cpp/.h only)

```
 Project/CODE/My_all_headfile.h        |   1 -
 Project/CODE/motion_model.h           |   6 +-
 Project/CODE/semantic_solver_port.cpp | 160 +++++++++++++++++++++-------------
 Project/CODE/semantic_solver_port.h   |   8 +-
 Project/CODE/serial_uart.c            | 150 ++++++++++++++++---------------
 Project/CODE/serial_uart.h            |   4 +-
 Project/CODE/speed_control.c          |  70 +++++++--------
 Project/CODE/speed_control.h          |  44 +++++-----
 Project/CODE/zf_device_imu963ra.c     |   2 +-
 Project/USER/src/main.c               |  12 ++-
 10 files changed, 251 insertions(+), 206 deletions(-)
```
文件数: 10

## 详细 diff

```diff
diff --git a/Project/CODE/My_all_headfile.h b/Project/CODE/My_all_headfile.h
index afc85db..46e145e 100644
--- a/Project/CODE/My_all_headfile.h
+++ b/Project/CODE/My_all_headfile.h
@@ -9,7 +9,6 @@
 #include "rtthread.h"
 #include "speed_control.h"
 #include "zf_device_ips200.h"
-
 #include "display_demo.h"
 #include "button.h"
 #include "seekfree_assistant.h"
diff --git a/Project/CODE/motion_model.h b/Project/CODE/motion_model.h
index 68a8fce..4a3c530 100644
--- a/Project/CODE/motion_model.h
+++ b/Project/CODE/motion_model.h
@@ -102,7 +102,7 @@ extern "C" {
 // SECTION 4: Position Loop
 // ----------------------------------------------------------------------------
 #define INHERITED_ANGLE_PROTECTION_SEGMENTS  (2)     // 二次发车后强制 INHERITED_ANGLE 的段数, 0=关闭
-#define POS_KP      (-0.15f)   // 将位置误差(cm)映射为平移速度修正的比例增益
+#define POS_KP      (-0.155f)   // 将位置误差(cm)映射为平移速度修正的比例增益
 #define POS_KD      (-0.01f)  // 将误差变化率映射为平移速度修正的微分增益
 #define POS_TOLERANCE (0.707f)  // 到位容差(cm)：约合半格对角线
 #define POS_DEADBAND_CM_NORMAL  (0.707f)
@@ -148,10 +148,10 @@ extern "C" {
 #define VIS_GUIDE_CONTINUE_MAX_ERROR_GRID (1.2f) // 允许续跑下一段的最大剩余网格误差(每轴)
 
 #define VIS_GUIDE_SEGMENT_SCALE_1       (1.05f)  // 第1段：近满比例吃掉当前网格误差
-#define VIS_GUIDE_SEGMENT_SCALE_2       (1.0f)  // 第2段：默认吃掉一半剩余网格误差
+#define VIS_GUIDE_SEGMENT_SCALE_2       (0.7f)  // 第2段：默认吃掉一半剩余网格误差
 #define VIS_GUIDE_SEGMENT_SCALE_3       (0.5f)  // 第3段及兜底默认沿用最后一个显式配置
 #define VIS_GUIDE_SEGMENT_ARRIVAL_1    (0.30f) // 第1段到位+轴锁释放阈值(格)
-#define VIS_GUIDE_SEGMENT_ARRIVAL_2    (0.2f) // 第2段到位+轴锁释放阈值(格)
+#define VIS_GUIDE_SEGMENT_ARRIVAL_2    (0.30f) // 第2段到位+轴锁释放阈值(格)
 #define VIS_GUIDE_SEGMENT_ARRIVAL_3    (0.20f) // 第3段及兜底到位+轴锁释放阈值(格)
 #define VIS_GUIDE_POSTCHECK_WAIT_NEW_FRAME_MS (5000u) // 段结束后等待新 ABS 帧的最长时长
 #define VIS_GUIDE_POSTCHECK_STABLE_WINDOW_MS  (400u) // 停稳复检窗口时长
diff --git a/Project/CODE/semantic_solver_port.cpp b/Project/CODE/semantic_solver_port.cpp
index ad07829..a4413a0 100644
--- a/Project/CODE/semantic_solver_port.cpp
+++ b/Project/CODE/semantic_solver_port.cpp
@@ -13,6 +13,8 @@
 // 正值 = 往 - 方向(顺时针)补; 负值 = 往+ 方向(逆时针)补。
 // 2026-06-03 暂定 +3.0° (关一推完后目测车头偏左约 3°, 现场随时改)。
 // 范围建议 [-5.0, +5.0], 超过 ±5° 风险较大; 设为 0.0f 即关闭补偿。
+//#define SECOND_DEPARTURE_ANGLE_BIAS_DEG  (3.2f)
+//------------------------------------------------
 #define SECOND_DEPARTURE_ANGLE_BIAS_DEG  (0.0f)
 
 // 2026-06-05: turn_to_face_static 通用偏置 (按"实际旋转方向 + 角度"分类).
@@ -28,6 +30,7 @@
 #define TURN_FACE_BIAS_90_CCW_DEG    (0.8f)   // 逆时针 90° 旋转前, current_angle += 此值
 #define TURN_FACE_BIAS_180_CW_DEG    (1.0f)   // 顺时针 180° 旋转前, current_angle -= 此值
 #define TURN_FACE_BIAS_180_CCW_DEG   (1.0f)   // 逆时针 180° 旋转前, current_angle += 此值
+//------------------------------------------------
 
 extern "C" {
     #include "zf_gpio.h"
@@ -47,6 +50,9 @@ extern "C" {
     extern uint8 SysAnglePID_flag;  // From motion_model.c
     extern void set_position_integration(uint8_t enable); // From motion_model.c
     extern volatile float g_start_zone_recorded_heading_deg;
+	extern volatile uint8_t g_start_zone_recorded_heading_valid;
+	extern volatile int   start_zone_offset_direction;  // [fix-2026-06-05] SWITCH3 派生, 选返航区
+	
     extern volatile uint8_t g_start_zone_recorded_heading_valid;
     // 2026-06-01: 三元桶 + 信任度调度 (adaptive-trust-profile)
     extern int g_motion_profile_bucket;
@@ -214,7 +220,7 @@ static volatile bool openmv_path_busy = false;
 static char openmv_map_cache[256];
 static void openmv_show_path_on_lcd(const SimpleVector<point>& path);
 static volatile int g_demo_enabled = 1;
-static int g_game_mode = 0; // 0=Classic, 1=Semantic, 2=Bomb(绛変环Semantic,鐐稿脊鏁版嵁椹卞姩). 榛樿 Semantic锛孭hase 0 瑙傚療瑕嗙洊
+static int g_game_mode = 1; // 0=Classic, 1=Semantic, 2=Bomb(绛変环Semantic,鐐稿脊鏁版嵁椹卞姩). 榛樿 Semantic锛孭hase 0 瑙傚療瑕嗙洊
 extern "C" int g_classic_error_code = 0;  // Classic 妯″紡閿欒鐮?(CLS_ERR_*)锛宮ain.c LINE14 鏄剧ず
 
 
@@ -6184,7 +6190,15 @@ static bool turn_to_face_static(point player_pos, point target_pos) {
     // Angle 0: Robot Fwd aligns with Global Down (Y+)
     // Angle 90: Robot Fwd aligns with Global Right (X+)
 
+//    float target_angle = 0;
+//    if (dx > 0) target_angle = 0.0f;      // Down
+//    else if (dx < 0) target_angle = 180.0f; // Up
+//    else if (dy > 0) target_angle = 90.0f;  // Right
+//    else if (dy < 0) target_angle = -90.0f; // Left
 
+//    return turn_to_angle(target_angle);
+//}
+	//---------------------------------------
     float target_angle = 0;
     if (dx > 0) target_angle = 0.0f;      // Down
     else if (dx < 0) target_angle = 180.0f; // Up
@@ -6223,8 +6237,6 @@ static bool turn_to_face_static(point player_pos, point target_pos) {
 
     return turn_to_angle(target_angle);
 }
-  
-
 // ============================================================
 // 旋转陀螺仪漂移补偿 (2026-06-03) — 见 semantic_solver_port.h 顶部注释
 // ------------------------------------------------------------
@@ -6388,19 +6400,47 @@ static void select_nearest_return_target(
     ReturnTargetSelection* target)
 {
 #if RETURN_TO_ORIGINAL_ZONE
-    // 优先使用发车前录制的 ABS 绝对坐标作为返航终点(RECORDED 模式)
-    if (g_start_zone_recorded_valid) {
-        float rec_row = g_start_zone_recorded_abs_row_g0;
-        float rec_col = g_start_zone_recorded_abs_col_g0;
-        int anchor_row = (int)floorf(rec_row);
-        int anchor_col = (int)floorf(rec_col);
-        target->anchor_row_g0 = anchor_row;
-        target->anchor_col_g0 = anchor_col;
-        target->dock_row_g0    = rec_row;
-        target->dock_col_g0    = rec_col;
-        target->row_offset_g0  = rec_row - (float)anchor_row;
-        target->col_offset_g0  = rec_col - (float)anchor_col;
-        target->zone_tag       = "RECORDED";
+    // [fix-2026-06-05 省赛] RETURN_TO_ORIGINAL_ZONE=1: 不再用 ABS 录制坐标作为返航终点.
+    // ABS 录制在 leave_start_zone_thread_entry (2283) / stable_xxx_before_depart (2579/2633)
+    // 触发, 录制时车在发车区附近但 ABS 可能有 0.1~0.3 G0 偏差, 导致返航到偏差位置而不是
+    // RETURN_TARGET_LEFT/RIGHT 整数网格中心. 跟 =0 行为对比:
+    //   RETURN_TO_ORIGINAL_ZONE=0: 用 cur_x/cur_y 选最近
+    //   RETURN_TO_ORIGINAL_ZONE=1: 用 SWITCH3 派生方向选固定区
+    // 行为本体一致 (走 LEFT/RIGHT 候选数组 + 物理坐标 (col+1)*20), 区别只在上一步的选区策略.
+    //
+    // start_zone_offset_direction 语义 (serial_uart.c:1730):
+    //   1 = 第一次发车向左移出 (SWITCH3=HIGH, 车从右区 Zone 1 出发) → 返航回 RIGHT
+    //   2 = 第一次发车向右移出 (SWITCH3=LOW,  车从左区 Zone 2 出发) → 返航回 LEFT
+    //   0 = 异常 (未记录), 走下面 fallback 路径选最近
+    //
+    // 生命周期: start_zone_handoff_prepare_for_restart (serial_uart.c:1972) 清零,
+    // 但返航在 prepare_for_restart 之前 (select_nearest_return_target 在 solver 线程
+    // 调, 返航后才 g_auto_run_count++ 和 prepare_for_restart), 所以关卡一/二返航时
+    // 都能读到上一次发车时记录的方向.
+    if (start_zone_offset_direction == 1 || start_zone_offset_direction == 2) {
+        // 跟 fallback 一样的 LEFT/RIGHT 候选, 但只取 SWITCH3 选的那个
+        struct {
+            int row, col;
+            float row_offset, col_offset;
+            const char* tag;
+        } sw_candidates[2] = {
+            { RETURN_TARGET_RIGHT_ROW, RETURN_TARGET_RIGHT_COL,
+              RETURN_DOCK_RIGHT_ROW_OFFSET_G0, RETURN_DOCK_RIGHT_COL_OFFSET_G0, "RIGHT" },
+            { RETURN_TARGET_LEFT_ROW,  RETURN_TARGET_LEFT_COL,
+              RETURN_DOCK_LEFT_ROW_OFFSET_G0,  RETURN_DOCK_LEFT_COL_OFFSET_G0,  "LEFT"  },
+        };
+        // 1=向左移出 → 第一次从右区出发 → 选 RIGHT (idx=0)
+        // 2=向右移出 → 第一次从左区出发 → 选 LEFT  (idx=1)
+        int sw_idx = (start_zone_offset_direction == 1) ? 0 : 1;
+
+        target->anchor_row_g0 = sw_candidates[sw_idx].row;
+        target->anchor_col_g0 = sw_candidates[sw_idx].col;
+        target->row_offset_g0 = sw_candidates[sw_idx].row_offset;
+        target->col_offset_g0 = sw_candidates[sw_idx].col_offset;
+        target->dock_row_g0   = (float)sw_candidates[sw_idx].row + sw_candidates[sw_idx].row_offset;
+        target->dock_col_g0   = (float)sw_candidates[sw_idx].col + sw_candidates[sw_idx].col_offset;
+        target->zone_tag      = sw_candidates[sw_idx].tag;
+        g_last_return_zone_is_right = (target->zone_tag[0] == 'R') ? 1 : 0;
 
         char dock_row_buf[12];
         char dock_col_buf[12];
@@ -6410,24 +6450,16 @@ static void select_nearest_return_target(
         format_return_grid_x100(dock_col_buf, sizeof(dock_col_buf), target->dock_col_g0);
         format_return_grid_x100(row_offset_buf, sizeof(row_offset_buf), target->row_offset_g0);
         format_return_grid_x100(col_offset_buf, sizeof(col_offset_buf), target->col_offset_g0);
-        SDBG_LOG("[P3-RETURN] target=RECORDED cur_cm=(%d,%d) dock_g0=(%s,%s) offset_g0=(%s,%s)\n",
+        SDBG_LOG("[P3-RETURN] target=SWITCH3 zone=%s (offset_dir=%d) cur_cm=(%d,%d) dock_g0=(%s,%s) offset_g0=(%s,%s)\n",
+                   target->zone_tag, start_zone_offset_direction,
                    (int)cur_x, (int)cur_y,
                    dock_row_buf, dock_col_buf,
                    row_offset_buf, col_offset_buf);
-        // [fix-2026-06-05 省赛] RETURN_TO_ORIGINAL_ZONE=1 的 RECORDED 路径绕过了
-        // 6461 的 zone 赋值,必须根据 rec_col 显式写 g_last_return_zone_is_right,
-        // 否则二次发车方向 (serial_uart.c:2310) 永远用初值 0(LEFT),
-        // 第一次从右区发车 → 返航后车在右区 → 二次按 LEFT 方向"向右移出" → 撞墙.
-        // 阈值用 LEFT/RIGHT 宏中点,宏改时阈值自动跟.
-        g_last_return_zone_is_right =
-            (rec_col >= ((RETURN_TARGET_LEFT_COL + RETURN_TARGET_RIGHT_COL) * 0.5f)) ? 1 : 0;
-        SDBG_LOG("[P3-RETURN] RECORDED rec_col=%.2f -> g_last_return_zone_is_right=%d\n",
-                   (double)rec_col, g_last_return_zone_is_right);
         return;
     }
+    // start_zone_offset_direction==0: 异常 fallback, 走下面"选最近"路径
 #endif
-
-    // 2涓浐瀹氱洰鏍囩偣锛堢墿鐞嗗潗鏍?= (col+1)*20, (row+1)*20锛?
+    
     struct ReturnTarget {
         float x;
         float y;
@@ -7960,38 +7992,53 @@ void SemanticSolver::solve() {
     // 强制 turn 会让发车前原地多转 360° 内任意角, 既费时又容易把车转出发车区。
     // 2026-06-03: 加 SECOND_DEPARTURE_ANGLE_BIAS_DEG 漂移补偿 (宏定义在文件顶部)
     current_angle += SECOND_DEPARTURE_ANGLE_BIAS_DEG;
-    SDBG_LOG("[P3-RETURN] second departure: KEEP current_angle=%d (no turn to recorded heading), bias=%.2f°\n",
-               (int)current_angle, (double)SECOND_DEPARTURE_ANGLE_BIAS_DEG);
-    rt_thread_mdelay(200);
+//    SDBG_LOG("[P3-RETURN] second departure: KEEP current_angle=%d (no turn to recorded heading), bias=%.2f°\n",
+//               (int)current_angle, (double)SECOND_DEPARTURE_ANGLE_BIAS_DEG);
+//    rt_thread_mdelay(200);
 #endif
     imu_heading_default_set_deg(current_angle);
     SDBG_LOG("[P3-DIAG-08] head aligned\n");
     
-    // 閫氳繃涓插彛妯″潡鐨勬樉寮?handoff 鎺ュ彛閲嶆柊甯冮槻涓嬩竴杞彂杞︼紝
-    // 閬垮厤姹傝В鍣ㄧ洿鎺ユ搷浣滀覆鍙ｅ唴閮ㄦ爣蹇椾綅锛岄€犳垚鐘舵€佽亴璐ｆ贩鍙犮€?
-    start_zone_handoff_prepare_for_restart();
-    SDBG_LOG("[P3-DIAG-09] handoff re-armed\n");
-    
-    // 銆愪慨澶嶃€戯細蹇呴』鍚屾椂娓呯┖涓插彛鐨?last_map 缂撳瓨銆?
-    // 鍚﹀垯绗笁娆″彂杞︽椂锛屽鏋滆瑙夌鍙戞潵鐨?NOMAP 鍜岀浜屾鍙戣溅鍓嶇殑 NOMAP 涓€妯′竴鏍凤紝
-    // 闃叉姈閫昏緫 (strcmp(local_buf, openmv_last_map) == 0) 浼氫竴鐩存垚绔嬶紝鎴栬€呬竴鐩翠笉鎴愮珛锛屽鑷存棤娉曡Е鍙?
+//    // 閫氳繃涓插彛妯″潡鐨勬樉寮?handoff 鎺ュ彛閲嶆柊甯冮槻涓嬩竴杞彂杞︼紝
+//    // 閬垮厤姹傝В鍣ㄧ洿鎺ユ搷浣滀覆鍙ｅ唴閮ㄦ爣蹇椾綅锛岄€犳垚鐘舵€佽亴璐ｆ贩鍙犮€?
+//    start_zone_handoff_prepare_for_restart();
+//    SDBG_LOG("[P3-DIAG-09] handoff re-armed\n");
+//    
+//    // 銆愪慨澶嶃€戯細蹇呴』鍚屾椂娓呯┖涓插彛鐨?last_map 缂撳瓨銆?
+//    // 鍚﹀垯绗笁娆″彂杞︽椂锛屽鏋滆瑙夌鍙戞潵鐨?NOMAP 鍜岀浜屾鍙戣溅鍓嶇殑 NOMAP 涓€妯′竴鏍凤紝
+//    // 闃叉姈閫昏緫 (strcmp(local_buf, openmv_last_map) == 0) 浼氫竴鐩存垚绔嬶紝鎴栬€呬竴鐩翠笉鎴愮珛锛屽鑷存棤娉曡Е鍙?
     extern char openmv_last_map[256];
     extern volatile bool openmv_last_valid;
     openmv_last_map[0] = '\0';
     openmv_last_valid = false;
-    
-    // 鍙戦€侀噸鎵寚浠わ紝杩欎細瀵艰嚧瑙嗚绔繘鍏ュ鎵捐竟妗嗙姸鎬佸苟澶ф鐜囧彂閫?NOMAP
-    openmv_send_remap();
-    SDBG_LOG("[P3-DIAG-10] REMAP sent\n");
-    rt_thread_mdelay(200); // 绛夊緟瑙嗚绔鐞嗛噸缃寚浠?
-    
-    // 銆愬叧閿慨澶嶃€戯細寮€鍚噸鏂拌姹傚湴鍥炬爣蹇椾綅銆?
-    // 濡傛灉涓嶈皟鐢ㄦ鍑芥暟锛屽皬杞︿笉浼氬彂閫?REQ:MAP锛孫penART 绔篃涓嶄細鍥炲 NOMAP
-    openmv_request_map();
-    
-    // 褰撳墠姹傝В鍣ㄧ嚎绋嬪厜鑽ｉ€€浼戯紝璁╁嚭 CPU 缁?serial_uart.c 鐨勪覆鍙ｆ帴鏀剁嚎绋嬨€?
-    // 褰撲覆鍙ｇ嚎绋嬫敹鍒扮ǔ瀹氱殑 NOMAP 鏃讹紝瀹冧細璐熻矗鎷夎捣 trigger_leave_start_zone()銆?
-    SDBG_LOG("[P3-DIAG-11] Phase3 done\n");
+//    
+//    // 鍙戦€侀噸鎵寚浠わ紝杩欎細瀵艰嚧瑙嗚绔繘鍏ュ鎵捐竟妗嗙姸鎬佸苟澶ф鐜囧彂閫?NOMAP
+//    openmv_send_remap();
+////    SDBG_LOG("[P3-DIAG-10] REMAP sent\n");
+////    rt_thread_mdelay(200); // 绛夊緟瑙嗚绔鐞嗛噸缃寚浠?
+//    rt_thread_mdelay(20);
+//    // 銆愬叧閿慨澶嶃€戯細寮€鍚噸鏂拌姹傚湴鍥炬爣蹇椾綅銆?
+//    // 濡傛灉涓嶈皟鐢ㄦ鍑芥暟锛屽皬杞︿笉浼氬彂閫?REQ:MAP锛孫penART 绔篃涓嶄細鍥炲 NOMAP
+//    openmv_request_map();
+//    
+//    // 褰撳墠姹傝В鍣ㄧ嚎绋嬪厜鑽ｉ€€浼戯紝璁╁嚭 CPU 缁?serial_uart.c 鐨勪覆鍙ｆ帴鏀剁嚎绋嬨€?
+//    // 褰撲覆鍙ｇ嚎绋嬫敹鍒扮ǔ瀹氱殑 NOMAP 鏃讹紝瀹冧細璐熻矗鎷夎捣 trigger_leave_start_zone()銆?
+//    SDBG_LOG("[P3-DIAG-11] Phase3 done\n");
+
+//-------------------
+   // 【2026-06-05 省赛省时】返航到达 dock 后不再切到 ARMED_WAIT_NOMAP 等视觉端 NOMAP,
+   // 而是直接本地拉起 trigger_leave_start_zone(),leave_start_zone 线程会自己:
+   //   (1) 起步 delay(已砍到 200ms,见 serial_uart.c:2282)
+   //   (2) sync ABS(用返航录的 ABS 即可,不需要视觉端确认)
+   //   (3) 横移 40cm 出区
+   //   (4) move 完成后才发 REMAP/REQ:MAP 拿真图(走 handoff_mode=OFF 的旧路径)
+   // 这样省掉了视觉端 2 次稳定 NOMAP 的 ~430ms 防抖 + 1s 起步 delay = ~1.4s。
+   extern void trigger_leave_start_zone(void);
+   trigger_leave_start_zone();
+//   SDBG_LOG("[P3-DIAG-09/10/11] one-shot: bypass NOMAP wait, direct trigger leave_start\n");
+
+
+//-----------
 }
 
 // 瀹氫箟榛樿鍦板浘锛堢‖缂栫爜锛夛紝瀛樻斁鍦?SDRAM
@@ -8025,13 +8072,8 @@ extern "C" void semantic_solve(void) {
     
     // Create a thread with large stack (64KB) to prevent stack overflow
     // and run the solver in it.
-    // 2026-06-04: 线程优先级实验全部回退,恢复原值 20。
-    //   127943f/0da4001: 20 → 10 → 12(临时尝试"业务核心要更高优先级")
-    //   用户观察验证: solver 优先级提升没解决首点观察 4s 问题(根因在 OpenART 端
-    //                 物体模型 MobilenetV2 首帧 cold start,不是线程调度问题)
-    //   复原为原值 20,省赛期间冻结线程优先级实验,集中精力做其他事。
-    rt_thread_t tid = rt_thread_create("solver", semantic_solve_entry, RT_NULL,
-                                       64 * 1024,
+    rt_thread_t tid = rt_thread_create("solver", semantic_solve_entry, RT_NULL, 
+                                       64 * 1024, 
                                        20, 20);
     if (tid != RT_NULL) {
         rt_thread_startup(tid);
diff --git a/Project/CODE/semantic_solver_port.h b/Project/CODE/semantic_solver_port.h
index b4fe1d5..0c3abb0 100644
--- a/Project/CODE/semantic_solver_port.h
+++ b/Project/CODE/semantic_solver_port.h
@@ -84,11 +84,9 @@
 
 // 返航终点策略：
 // 0 = 返回最近发车区（从 LEFT/RIGHT 中选距离当前位置更近的，当前默认）
-// 1 = 返回原出发区（使用发车前录制的 ABS 实测坐标）
-// 警告：设为 1 时 `g_last_return_zone_is_right` 不会被更新（RECORDED 路径不写入），
-//       第二次发车方向将沿用初始值 0（=LEFT），存在左右发车区与发车方向失配的风险，
-//       切换前请同步更新 serial_uart.c::leave_start_zone_thread_entry 的方向逻辑。
-#define RETURN_TO_ORIGINAL_ZONE 0
+// 1 = 返回原出发区
+
+#define RETURN_TO_ORIGINAL_ZONE 1
 
 // 二次发车保持航向 (2026-06-01):
 //   1 = 继承第一关完成后的 current_angle，不主动 turn 回第一次发车录制的
diff --git a/Project/CODE/serial_uart.c b/Project/CODE/serial_uart.c
index 69fd127..f3809be 100644
--- a/Project/CODE/serial_uart.c
+++ b/Project/CODE/serial_uart.c
@@ -9,9 +9,7 @@
 #define OPENART_ACK_ENABLED 0
 
 // REQ:ID 重发间隔（ms），略大于各模型单帧推理耗时
-// 2026-06-04: OBJECT_REQ_RETRY_MS 400→800,Phase 0 首点观察实测物体模型首帧 ~4s,
-//              11 个 REQ 浪费串口带宽;拉大间隔减少无意义重发,总耗时仍受 OpenART 端推理限制
-#define OBJECT_REQ_RETRY_MS  800  // 物体模型实际首帧 ~4s(非注释里的 370ms),间隔放宽减少冗余重发
+#define OBJECT_REQ_RETRY_MS  400  // 物体模型 ~370ms/帧
 #define DIGIT_REQ_RETRY_MS   100  // 数字模型 ~75ms/帧
 #include <stdlib.h>
 #include <string.h>
@@ -2279,7 +2277,7 @@ static void leave_start_zone_thread_entry(void* parameter) {
               start_zone_handoff_mode_name(handoff_mode));
    
    // 延时等待小车放置稳定
-   rt_thread_mdelay(1000);
+//   rt_thread_mdelay(1000);
    if (!start_zone_sync_pose_from_live_abs("leave_start_before_depart")) {
        rt_kprintf("[NOMAP] No fresh ABS before departure, fallback to existing current_position.\r\n");
    }
@@ -2509,18 +2507,9 @@ static void openmv_map_thread_entry(void* parameter) {
                last_req_map_send_time = current_time;
            }
        }
-        // ------------------------------------
-
-        // 2026-06-04: omvmap 任务原 while(1) 无 sleep,优先级 15 > solver 20,
-        //              solver 一旦 sleep 100ms 就被 omvmap 抢光 CPU,
-        //              waiting_for_id 唤醒延迟抖动大。加 5ms sleep 让出 CPU,
-        //              对所有 100/800ms 重发节流(基于 current_time 比较)无影响。
-        // 2026-06-04: omvmap 优先级升到 12 后,反被 solver (10) 抢资源,
-        //              不再需要 5ms sleep 让 CPU;同时地图/ABS 数据是控制依据,
-        //              5ms sleep 会让数据延迟 5ms,删掉让处理更及时。
-        // rt_thread_mdelay(5);  // 已删除,见上
-
-        if (openmv_map_ready) {
+       // ------------------------------------
+
+       if (openmv_map_ready) {
            rt_enter_critical();
            strncpy(local_buf, openmv_map_buf, sizeof(local_buf) - 1);
            local_buf[sizeof(local_buf) - 1] = '\0';
@@ -2626,66 +2615,75 @@ static void openmv_map_thread_entry(void* parameter) {
                    // 收到有效地图后：
                    // 1. 按键单步调试模式：只缓存地图并停住，等待按键4启动 Phase0。
                    // 2. 自动模式：沿用原有逻辑直接启动求解器。
-                   if (start_zone_handoff_is_waiting_valid_map(handoff_state)) {
-                       if (handoff_state == START_ZONE_HANDOFF_DEPARTING_WAIT_MAP) {
-                           StartZoneHandoffMode handoff_mode = start_zone_handoff_get_mode();
-                           if (handoff_mode == START_ZONE_HANDOFF_MODE_CONSERVATIVE) {
-                               float body_speed_cmps = 0.0f;
-                               float pose_speed_cmps = 0.0f;
-                               int body_speed_scaled = 0;
-                               int pose_speed_scaled = 0;
-                               int cmd_thr_scaled = 0;
-                               int pose_thr_scaled = 0;
-                               int gate_allow = start_zone_handoff_conservative_gate_allow(&body_speed_cmps,
-                                                                                           &pose_speed_cmps);
-                               body_speed_scaled = (int)(fabsf(body_speed_cmps) * 100.0f + 0.5f);
-                               pose_speed_scaled = (int)(fabsf(pose_speed_cmps) * 100.0f + 0.5f);
-                               cmd_thr_scaled = (int)(fabsf(START_ZONE_HANDOFF_CONSERVATIVE_CMD_SPEED_MAX_CMPS) * 100.0f + 0.5f);
-                               pose_thr_scaled = (int)(fabsf(START_ZONE_HANDOFF_CONSERVATIVE_POSE_SPEED_MAX_CMPS) * 100.0f + 0.5f);
-                               rt_kprintf("[START-HANDOFF][CONSERVATIVE] gate=%s body_speed=%s%d.%02d pose_speed=%s%d.%02d thr=(%s%d.%02d,%s%d.%02d)\n",
-                                          gate_allow ? "ALLOW" : "REJECT",
-                                          (body_speed_cmps < 0.0f) ? "-" : "",
-                                          body_speed_scaled / 100,
-                                          body_speed_scaled % 100,
-                                          (pose_speed_cmps < 0.0f) ? "-" : "",
-                                          pose_speed_scaled / 100,
-                                          pose_speed_scaled % 100,
-                                          (START_ZONE_HANDOFF_CONSERVATIVE_CMD_SPEED_MAX_CMPS < 0.0f) ? "-" : "",
-                                          cmd_thr_scaled / 100,
-                                          cmd_thr_scaled % 100,
-                                          (START_ZONE_HANDOFF_CONSERVATIVE_POSE_SPEED_MAX_CMPS < 0.0f) ? "-" : "",
-                                          pose_thr_scaled / 100,
-                                          pose_thr_scaled % 100);
-                               if (!gate_allow) {
-                                   uart_putstr(USART_8, (const int8*)"ACK\n");
-                                   req_map_target = 0;
-                                   start_zone_handoff_set_state(START_ZONE_HANDOFF_DEPARTING_LEGACY,
-                                                                "conservative gate rejected seamless handoff, continue full departure",
-                                                                YELLOW,
-                                                                "保守回退 继续发车");
-                                   openmv_last_valid = false;
-                                   continue;
-                               }
-                           }
-
-                           start_zone_handoff_accept_valid_map_payload(local_buf);
-                           g_start_zone_map_ready_pending = 1u;
-                           start_zone_handoff_set_state(START_ZONE_HANDOFF_MAP_READY,
-                                                        "valid map stable during departure, request stop for handoff",
-                                                        GREEN,
-                                                        "已拿图 收口中");
-                           motion_cancel_request();
-                       } else if (handoff_state == START_ZONE_HANDOFF_DEPARTING_LEGACY) {
-                           uart_putstr(USART_8, (const int8*)"ACK\n");
-                           rt_kprintf("[START-HANDOFF][%s] Ignore departure map and keep legacy flow until stop.\n",
-                                      start_zone_handoff_mode_name(start_zone_handoff_get_mode()));
-                       } else {
-                           start_zone_handoff_accept_valid_map_payload(local_buf);
-                           start_zone_handoff_complete_with_valid_map();
-                       }
-                   } else {
-                       start_zone_handoff_accept_valid_map_payload(local_buf);
-                   }
+                    if (handoff_state == START_ZONE_HANDOFF_ARMED_WAIT_NOMAP) {
+                        // 2026-06-02 fix: 二次发车重扫 (state=ARMED_WAIT_NOMAP) 时,
+                        //   OpenART 一直送 valid map (车在 dock 中心, 摄像头能看见 AprilTag),
+                        //   永远不会送 NOMAP, 触发不了发车线程, 永远卡死
+                        //   把 valid map 当 "发车" 信号, 跟 NOMAP 一样走 trigger_leave_start_zone
+                        uart_putstr(USART_8, (const int8*)"ACK\n");
+                        req_map_target = 0;
+                        start_zone_sync_pose_from_live_abs("stable_validmap_before_depart");
+                        trigger_leave_start_zone();
+                    } else if (start_zone_handoff_is_waiting_valid_map(handoff_state)) {
+                        if (handoff_state == START_ZONE_HANDOFF_DEPARTING_WAIT_MAP) {
+                            StartZoneHandoffMode handoff_mode = start_zone_handoff_get_mode();
+                            if (handoff_mode == START_ZONE_HANDOFF_MODE_CONSERVATIVE) {
+                                float body_speed_cmps = 0.0f;
+                                float pose_speed_cmps = 0.0f;
+                                int body_speed_scaled = 0;
+                                int pose_speed_scaled = 0;
+                                int cmd_thr_scaled = 0;
+                                int pose_thr_scaled = 0;
+                                int gate_allow = start_zone_handoff_conservative_gate_allow(&body_speed_cmps,
+                                                                                            &pose_speed_cmps);
+                                body_speed_scaled = (int)(fabsf(body_speed_cmps) * 100.0f + 0.5f);
+                                pose_speed_scaled = (int)(fabsf(pose_speed_cmps) * 100.0f + 0.5f);
+                                cmd_thr_scaled = (int)(fabsf(START_ZONE_HANDOFF_CONSERVATIVE_CMD_SPEED_MAX_CMPS) * 100.0f + 0.5f);
+                                pose_thr_scaled = (int)(fabsf(START_ZONE_HANDOFF_CONSERVATIVE_POSE_SPEED_MAX_CMPS) * 100.0f + 0.5f);
+                                rt_kprintf("[START-HANDOFF][CONSERVATIVE] gate=%s body_speed=%s%d.%02d pose_speed=%s%d.%02d thr=(%s%d.%02d,%s%d.%02d)\n",
+                                           gate_allow ? "ALLOW" : "REJECT",
+                                           (body_speed_cmps < 0.0f) ? "-" : "",
+                                           body_speed_scaled / 100,
+                                           body_speed_scaled % 100,
+                                           (pose_speed_cmps < 0.0f) ? "-" : "",
+                                           pose_speed_scaled / 100,
+                                           pose_speed_scaled % 100,
+                                           (START_ZONE_HANDOFF_CONSERVATIVE_CMD_SPEED_MAX_CMPS < 0.0f) ? "-" : "",
+                                           cmd_thr_scaled / 100,
+                                           cmd_thr_scaled % 100,
+                                           (START_ZONE_HANDOFF_CONSERVATIVE_POSE_SPEED_MAX_CMPS < 0.0f) ? "-" : "",
+                                           pose_thr_scaled / 100,
+                                           pose_thr_scaled % 100);
+                                if (!gate_allow) {
+                                    uart_putstr(USART_8, (const int8*)"ACK\n");
+                                    req_map_target = 0;
+                                    start_zone_handoff_set_state(START_ZONE_HANDOFF_DEPARTING_LEGACY,
+                                                                 "conservative gate rejected seamless handoff, continue full departure",
+                                                                 YELLOW,
+                                                                 "保守回退 继续发车");
+                                    openmv_last_valid = false;
+                                    continue;
+                                }
+                            }
+
+                            start_zone_handoff_accept_valid_map_payload(local_buf);
+                            g_start_zone_map_ready_pending = 1u;
+                            start_zone_handoff_set_state(START_ZONE_HANDOFF_MAP_READY,
+                                                         "valid map stable during departure, request stop for handoff",
+                                                         GREEN,
+                                                         "已拿图 收口中");
+                            motion_cancel_request();
+                        } else if (handoff_state == START_ZONE_HANDOFF_DEPARTING_LEGACY) {
+                            uart_putstr(USART_8, (const int8*)"ACK\n");
+                            rt_kprintf("[START-HANDOFF][%s] Ignore departure map and keep legacy flow until stop.\n",
+                                       start_zone_handoff_mode_name(start_zone_handoff_get_mode()));
+                        } else {
+                            start_zone_handoff_accept_valid_map_payload(local_buf);
+                            start_zone_handoff_complete_with_valid_map();
+                        }
+                    } else {
+                        start_zone_handoff_accept_valid_map_payload(local_buf);
+                    }
                    
                    // 真实地图处理完毕，重置防抖状态，为下一次可能的新地图做准备
                    openmv_last_valid = false;
diff --git a/Project/CODE/serial_uart.h b/Project/CODE/serial_uart.h
index bb2581a..7b01580 100644
--- a/Project/CODE/serial_uart.h
+++ b/Project/CODE/serial_uart.h
@@ -4,7 +4,7 @@
 
 // --- 发车区配置 ---
 #define START_ZONE_DISTANCE_CM_FIRST  (45.0f)  // 第一次发车移出距离(cm)
-#define START_ZONE_DISTANCE_CM_SECOND (30.0f)  // 第二次及以后发车移出距离(cm)
+#define START_ZONE_DISTANCE_CM_SECOND (40.0f)  // 第二次及以后发车移出距离(cm)
 
 typedef enum {
     START_ZONE_HANDOFF_MODE_OFF = 0,
@@ -34,7 +34,7 @@ typedef enum {
 #define SD_ERR_MAX_RUN_REACHED       7  // 已达最大发车次数限制
 
 // 超时阈值(毫秒)：ARMED_WAIT_NOMAP 状态下等待 NOMAP 的最大时间
-#define SD_ARMED_NOMAP_TIMEOUT_MS    15000  // 15秒
+#define SD_ARMED_NOMAP_TIMEOUT_MS    60000  // 60秒
 
 // 发车交接模式默认保持当前行为，避免升级后无意改变现场语义。
 #define START_ZONE_HANDOFF_MODE_DEFAULT START_ZONE_HANDOFF_MODE_OFF
diff --git a/Project/CODE/speed_control.c b/Project/CODE/speed_control.c
index 695fc77..73cf043 100644
--- a/Project/CODE/speed_control.c
+++ b/Project/CODE/speed_control.c
@@ -1,27 +1,5 @@
 #include "My_all_headfile.h" 
 ALIGN(RT_ALIGN_SIZE)
-
-// Speed PID variables (Incremental)
-/* 四个轮子的增量式速度PID结构体，全部初始化为0 */
-PID_Incremental_t VLeft_F = {0};   /* 左前轮速度PID */
-PID_Incremental_t VLeft_B = {0};   /* 左后轮速度PID */
-PID_Incremental_t VRight_F = {0};  /* 右前轮速度PID */
-PID_Incremental_t VRight_B = {0};  /* 右后轮速度PID */
-
-/* 默认速度PID参数（全局变量，供调试或备用） */
-float speed_P = 30.39f;     /* 比例系数 */
-float speed_I = 5.503f;     /* 积分系数 */
-float speed_D = 0.0f;       /* 微分系数 */
-float speed_max_out = 8000.0f; /* 最大输出限幅，单位：脉冲/5ms */
-
-/* 四轮统一参数表，顺序：LF、RF、LB、RB，后续可通过调参工具动态修改 */
-SpeedPidParams g_speed_pid_params[4] = {
-    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 左前轮 */
-    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 右前轮 */
-    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 左后轮 */
-    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 右后轮 */
-};
-
 /* ==================================================================
  * 速度环增强：目标加速度前馈 + 全 4 轮均值交叉耦合同步 (2026-06-02)
  *
@@ -50,7 +28,7 @@ SpeedPidParams g_speed_pid_params[4] = {
  * 调参模式 (PID_TUNING_EXCLUSIVE_ENABLED) 下所有增强自动绕开,避免干扰单轮辨识。
  * ================================================================== */
 #define SPEED_FF_ENABLED        (0)         /* 方案1 总开关：1=启用，0=禁用 */
-#define SPEED_CC_ENABLED        (0)         /* 方案3 总开关：1=启用，0=禁用 */
+#define SPEED_CC_ENABLED        (1)         /* 方案3 总开关：1=启用，0=禁用 */
 #define SPEED_LOOP_DT_SEC       (0.005f)    /* 5ms 控制周期(PIT_CH0) */
 #define SPEED_REF_ACCEL_CAP     (50.0f)     /* ref_accel 物理上限(脉冲/cycle²)
                                               *   麦轮 + 5:1 齿比典型值:
@@ -81,9 +59,42 @@ SpeedPidParams g_speed_pid_params[4] = {
  *         直行常用 0.3-0.8 m/s, 横向平移 0.3-0.6 m/s, 阈值 0.10 留足够余量.
  *   关闭: 把这个宏改 100.0f (大于任何合理 |body_vy|) 或 SPEED_CC_ENABLED=0 都行. */
 #define SPEED_CC_DISABLE_STRAIGHT_THRESH (0.10f)
+// --- Wheel PID auto-zero (停车归零) ---
+// 增量式 PID 没有"停车归零"路径：Out 会按 Kp*Δe + Ki*e 累加，停稳后靠
+// 编码器反馈慢慢收敛，但 Ki 的小残量 + 编码器零点漂移会让 Out 卡在一个
+// 非零值；下一段起步时会"先按残留推力动一下"再跟上新 Target。
+// 兜底：target 持续为 0 且反馈 |feedback| <= 死区（脉冲/5ms）累计 N 拍后，
+// 强制把 Out 清零。N 选 30 拍 = 150ms，足以盖过 ramp 收完 (≈100ms) +
+// 编码器衰减 (≈50ms) 的物理过渡。
+// 关闭方式：把 WHEEL_PID_AUTOZERO_ENABLED 置 0 即可，不影响其他逻辑。
+#define WHEEL_PID_AUTOZERO_ENABLED       (0)      // 总开关：1=启用，0=禁用
+#define WHEEL_PID_AUTOZERO_DWELL_TICKS   (30u)    // 5ms × 30 = 150ms 静止判定窗
+#define WHEEL_PID_AUTOZERO_DEADBAND_PULSE (2.0f)   // 2 脉冲/5ms ≈ 0.077 m/s 轮缘速度
+
+// Speed PID variables (Incremental)
+/* 四个轮子的增量式速度PID结构体，全部初始化为0 */
+PID_Incremental_t VLeft_F = {0};   /* 左前轮速度PID */
+PID_Incremental_t VLeft_B = {0};   /* 左后轮速度PID */
+PID_Incremental_t VRight_F = {0};  /* 右前轮速度PID */
+PID_Incremental_t VRight_B = {0};  /* 右后轮速度PID */
+
+/* 默认速度PID参数（全局变量，供调试或备用） */
+float speed_P = 30.39f;     /* 比例系数 */
+float speed_I = 5.503f;     /* 积分系数 */
+float speed_D = 0.0f;       /* 微分系数 */
+float speed_max_out = 8000.0f; /* 最大输出限幅，单位：脉冲/5ms */
+
+/* 四轮统一参数表，顺序：LF、RF、LB、RB，后续可通过调参工具动态修改 */
+SpeedPidParams g_speed_pid_params[4] = {
+    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 左前轮 */
+    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 右前轮 */
+    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 左后轮 */
+    {30.39f, 5.503f, 0.0f, 8000.0f}, /* 右后轮 */
+};
+
 
 float g_speed_ff_gain = 0.2f;//1.0f;        /* 前馈增益 PWM/(脉冲/cycle²), 现场验证 1.0 稳 */
-float g_speed_cc_gain = 0.10f;       /* 交叉耦合, 起步 0.10, >0.20 易抖 */
+float g_speed_cc_gain = 0.25f;     //0.15  /* 交叉耦合, 起步 0.10, >0.20 易抖 */
 static float s_prev_speed_target[4] = {0.0f, 0.0f, 0.0f, 0.0f};  /* 上一拍 4 轮 Target, 顺序 LF/RF/LB/RB */
 
 /* v4 整个功能已在本次提交彻底删除 (单位换算 bug + 跟角度环冲突)。
@@ -354,17 +365,6 @@ void speed_set(void) {
   VRight_B.Target = -regular_to_pulse((mecanum_wheel_speed_rpm[3])); // 右后轮 PID 目标 =  -w_rr  (脉冲/5ms)
 }
 
-// --- Wheel PID auto-zero (停车归零) ---
-// 增量式 PID 没有"停车归零"路径：Out 会按 Kp*Δe + Ki*e 累加，停稳后靠
-// 编码器反馈慢慢收敛，但 Ki 的小残量 + 编码器零点漂移会让 Out 卡在一个
-// 非零值；下一段起步时会"先按残留推力动一下"再跟上新 Target。
-// 兜底：target 持续为 0 且反馈 |feedback| <= 死区（脉冲/5ms）累计 N 拍后，
-// 强制把 Out 清零。N 选 30 拍 = 150ms，足以盖过 ramp 收完 (≈100ms) +
-// 编码器衰减 (≈50ms) 的物理过渡。
-// 关闭方式：把 WHEEL_PID_AUTOZERO_ENABLED 置 0 即可，不影响其他逻辑。
-#define WHEEL_PID_AUTOZERO_ENABLED       (0)      // 总开关：1=启用，0=禁用
-#define WHEEL_PID_AUTOZERO_DWELL_TICKS   (30u)    // 5ms × 30 = 150ms 静止判定窗
-#define WHEEL_PID_AUTOZERO_DEADBAND_PULSE (2.0f)   // 2 脉冲/5ms ≈ 0.077 m/s 轮缘速度
 static uint16_t s_wheel_autozero_dwell[4] = {0u, 0u, 0u, 0u}; // 4 轮独立计数，顺序 LF/RF/LB/RB
 
 void PID_thread_entry_1(void *arg) {
diff --git a/Project/CODE/speed_control.h b/Project/CODE/speed_control.h
index e93bca6..4e801f1 100644
--- a/Project/CODE/speed_control.h
+++ b/Project/CODE/speed_control.h
@@ -23,6 +23,28 @@
 #define ENCODER_6 (QTIMER4_ENCODER1)
 #define ENCODER_6_LSB (QTIMER4_ENCODER1_CH1_C9)
 #define ENCODER_6_DIR (QTIMER4_ENCODER1_CH2_C10)
+#define PID_TUNING_SELECTED_MODE            PID_TUNING_MODE_NONE
+#define PID_TUNING_SELECTED_WHEEL           PID_TUNING_WHEEL_RB
+#define PID_TUNING_SPEED_STEP_PULSE         (120.0f)
+#define PID_TUNING_ANGLE_STEP_DEG           (10.0f)
+#define PID_TUNING_POSITION_STEP_COUNT      (800.0f)
+#define PID_TUNING_POSITION_KP              (0.35f)
+#define PID_TUNING_POSITION_KI              (0.000f)
+#define PID_TUNING_POSITION_KD              (0.020f)
+#define PID_TUNING_POSITION_MAX_INTEGRAL    (4000.0f)
+#define PID_TUNING_POSITION_MAX_SPEED_PULSE (600.0f)
+
+#if (PID_TUNING_SELECTED_MODE < PID_TUNING_MODE_NONE) || \
+    (PID_TUNING_SELECTED_MODE > PID_TUNING_MODE_WHEEL_POSITION)
+#error "PID_TUNING_SELECTED_MODE is invalid."
+#endif
+
+#if (PID_TUNING_SELECTED_WHEEL < PID_TUNING_WHEEL_LF) || \
+    (PID_TUNING_SELECTED_WHEEL > PID_TUNING_WHEEL_RB)
+#error "PID_TUNING_SELECTED_WHEEL is invalid."
+#endif
+
+#define PID_TUNING_EXCLUSIVE_ENABLED (PID_TUNING_SELECTED_MODE != PID_TUNING_MODE_NONE)
 
 
 extern float imu_gain;
@@ -60,28 +82,6 @@ typedef struct {
     float max_out;
 } SpeedPidParams;
 
-#define PID_TUNING_SELECTED_MODE            PID_TUNING_MODE_NONE
-#define PID_TUNING_SELECTED_WHEEL           PID_TUNING_WHEEL_RB
-#define PID_TUNING_SPEED_STEP_PULSE         (120.0f)
-#define PID_TUNING_ANGLE_STEP_DEG           (10.0f)
-#define PID_TUNING_POSITION_STEP_COUNT      (800.0f)
-#define PID_TUNING_POSITION_KP              (0.35f)
-#define PID_TUNING_POSITION_KI              (0.000f)
-#define PID_TUNING_POSITION_KD              (0.020f)
-#define PID_TUNING_POSITION_MAX_INTEGRAL    (4000.0f)
-#define PID_TUNING_POSITION_MAX_SPEED_PULSE (600.0f)
-
-#if (PID_TUNING_SELECTED_MODE < PID_TUNING_MODE_NONE) || \
-    (PID_TUNING_SELECTED_MODE > PID_TUNING_MODE_WHEEL_POSITION)
-#error "PID_TUNING_SELECTED_MODE is invalid."
-#endif
-
-#if (PID_TUNING_SELECTED_WHEEL < PID_TUNING_WHEEL_LF) || \
-    (PID_TUNING_SELECTED_WHEEL > PID_TUNING_WHEEL_RB)
-#error "PID_TUNING_SELECTED_WHEEL is invalid."
-#endif
-
-#define PID_TUNING_EXCLUSIVE_ENABLED (PID_TUNING_SELECTED_MODE != PID_TUNING_MODE_NONE)
 
 typedef struct {
     uint8_t enabled;
diff --git a/Project/CODE/zf_device_imu963ra.c b/Project/CODE/zf_device_imu963ra.c
index 0c4df03..330869b 100644
--- a/Project/CODE/zf_device_imu963ra.c
+++ b/Project/CODE/zf_device_imu963ra.c
@@ -460,7 +460,7 @@ uint8 imu963ra_init(void) {
   } while (0);
 
   for (uint16 i = 0; i < 200; i++) {
-    imu963ra_get_gyro();
+		imu963ra_get_gyro();
 		//===================================原始数据滤波
 		imu963ra_gyro_x /=10;
 		imu963ra_gyro_x *=10;
diff --git a/Project/USER/src/main.c b/Project/USER/src/main.c
index 82bf255..6017351 100644
--- a/Project/USER/src/main.c
+++ b/Project/USER/src/main.c
@@ -679,6 +679,7 @@ void main(void)
 			current_angle_start_flag = 1;
 			SysAnglePID_flag = 1;
 #endif
+
   //------------------------------------------------
     while (1)
     {
@@ -702,8 +703,15 @@ void main(void)
             extern void solver_test_turn_drift_cycle(float target_angle, uint32_t recog_ms);
             solver_test_turn_drift_cycle(90.0f, 1000u);
 #else
-
-//			display_overlay_toggle_mode();
+            // 任务执行中单次角度旋转测试 (无 anchor / 无延时 / 无归位)
+            // 现场按一次按键1, 走一次 turn_to_angle, 看 sdbg 日志:
+            //   rotated  : 1=真的转了, 0=已在 TURN_ARRIVAL_THRESHOLD_DEG 内没动
+            //   final_heading : 旋转结束后 current_angle 残值
+            // 改 target_angle 验证不同角度: 90.0f / 180.0f / -90.0f
+            extern void solver_test_turn_angle_only(float target_angle);
+			static int i = 0;
+            solver_test_turn_angle_only(90.0f*(++i));
+			
 #endif
         }
         else if(rt_sem_trytake(key2_sem) == RT_EOK)
```
