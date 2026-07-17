# openart_map_recognize_main_abs_always.py
# ==========================================
# ★ 当前地图端正在使用的版本（生产版本）
# ==========================================
import sensor, image, time, math
from ulab import numpy as np
from machine import UART

sensor.reset()  # 重置摄像头，恢复默认配置
sensor.set_pixformat(sensor.RGB565)  # 可改为 sensor.GRAYSCALE / sensor.BAYER / sensor.YUV422
sensor.set_framesize(sensor.QVGA)
sensor.set_framerate(60)
sensor.set_auto_whitebal(False)  # True/False；若 False 可追加 rgb_gain_db=(r,g,b) 手动设增益
sensor.set_auto_exposure(False, exposure_us=900)  # True/False；若 False 可改 exposure_us=任意整数微秒
sensor.set_auto_gain(False)  # True/False；若 False 可追加 gain_db=任意浮点增益值
sensor.skip_frames(time=200)  # time=毫秒 或 n=帧数；可改任意正整数
# sensor.set_vflip(True)  # True/False；可改
# time.sleep_ms(100)  # 等待配置完毕
# sensor.set_hmirror(True)  # True/False；可改
# time.sleep_ms(100)  #
# sensor.set_brightness(100)
uart = UART(12,baudrate=115200)

try:
    SCRIPT_NAME = __file__.replace("\\", "/").split("/")[-1]
except:
    SCRIPT_NAME = ""

IS_RELEASE_MODE = (SCRIPT_NAME == "main.py")
ENABLE_DEBUG_LOG = not IS_RELEASE_MODE
ENABLE_DEBUG_DRAW = not IS_RELEASE_MODE
ENABLE_DEBUG_DIAG = not IS_RELEASE_MODE
ENABLE_ABS_LOG = False          # 是否在 OpenMV IDE 打印 [ABS] 逐帧定位日志

# ----- FPS UART 发送配置 -----
ENABLE_FPS_UART = False       # 是否通过 UART 向小车发送地图端帧率
FPS_SEND_EVERY  = 15         # 每 N 帧发送一次帧率

# ----- Heartbeat UART 发送配置 -----
# 2026-06-02 增加: 配合 "debug2.log 显示 9958ms 完全无任何 UART 输出" 的故障定位。
# 作用: 无论 STATE_FIND_MAP 还是 STATE_TRACKING, 每 N 帧固定发一条 ALIVE。
# 价值: 日志里 ALIVE 序列断在哪一帧, 就能定位卡死发生在主循环哪一段。
# 与 FPS 的区别: FPS 只在 TRACKING 末尾发, ALIVE 在 try 顶层发, 覆盖两种状态。
HEARTBEAT_EVERY = 0         # 每 N 帧发一次心跳 (30fps 下 ≈ 1Hz, 不会喧宾夺主)

CAR_STATUS_FOUND = 0x01
CAR_STATUS_NO_GREEN = 0x02
CAR_STATUS_NO_BLUE = 0x04
CAR_STATUS_NO_PAIR = 0x08
CAR_STATUS_OUT_OF_ROI = 0x10




# ----- 滑动窗口与卡尔曼滤波配置 -----（尝试移植）
ENABLE_SLIDING_WINDOW = True          # 是否启用滑动窗口
WINDOW_SIZE_GRID = 3                  # 窗口尺寸（网格数），建议 3~5
KALMAN_ENABLE = True                  # 是否启用卡尔曼滤波

# 滑动窗口状态
last_car_px = None                    # (cx, cy) 上一帧小车中心像素坐标
last_car_valid = False                # 是否有有效的上一帧位置

# 卡尔曼滤波状态（初始化在 main 循环中）
kalman_F = np.array([[1,0,1,0],[0,1,0,1],[0,0,1,0],[0,0,0,1]], dtype=np.float)
kalman_H = np.array([[1,0,0,0],[0,1,0,0]], dtype=np.float)
kalman_P = np.eye(4, dtype=np.float) * 1000
kalman_Q = np.eye(4, dtype=np.float) * 0.01
kalman_R = np.eye(2, dtype=np.float) * 0.5
state_x = np.array([0,0,0,0], dtype=np.float)   # [row, col, v_row, v_col]
kalman_initialized = False




# ===================== 地图角点缓存配置（仿 E:/takephotos.py 的独立配置文件机制）=====================
# 首次自动检测成功并通过边框校验后，把四个角点写入该文件；
# 当后续自动检测持续找不到角点时，回退使用该文件保存的角点继续完成第一阶段地图识别。
MAP_CORNERS_CACHE_FILE = "/sd/last_map_corners.txt"
MAP_CORNERS_FALLBACK_THRESHOLD = 3  # 连续多少帧自动检测失败后启用缓存角点（数值越小越激进：5 快切、10 稳健、更大保守）

def log_event(tag, message):
    if not ENABLE_DEBUG_LOG:
        return
    print("[%s] %s" % (tag, message))

def log_block(tag, title, body):
    if not ENABLE_DEBUG_LOG:
        return
    print("[%s] %s" % (tag, title))
    print(body)

def build_log_summary(committed_kind, real_current, real_best, nomap_current, nomap_best):
    kind = committed_kind if committed_kind else "none"
    return "kind=%s | real_current=%d | real_best=%d | nomap_current=%d | nomap_best=%d" % (
        kind, real_current, real_best, nomap_current, nomap_best
    )

def save_map_corners_to_file(corners, path=MAP_CORNERS_CACHE_FILE):
    """把四个角点（左上、右上、右下、左下）逐行写入独立配置文件。"""
    if not corners or len(corners) != 4:
        return False
    try:
        with open(path, "w") as f:
            for pt in corners:
                f.write("%d,%d\n" % (int(pt[0]), int(pt[1])))
        log_event("CORNERS", "Saved auto-detected corners to %s: %s" % (path, str(corners)))
        return True
    except Exception as e:
        log_event("CORNERS", "Failed to save corners to %s: %s" % (path, str(e)))
        return False

def load_map_corners_from_file(path=MAP_CORNERS_CACHE_FILE):
    """从独立配置文件中读取上一次保存的四个角点；不可用时返回 None。"""
    try:
        with open(path, "r") as f:
            content = f.read()
    except Exception as e:
        log_event("CORNERS", "No cached corners file at %s (%s)" % (path, str(e)))
        return None
    pts = []
    for line in content.strip().split("\n"):
        line = line.strip()
        if not line:
            continue
        parts = line.split(",")
        if len(parts) != 2:
            return None
        try:
            pts.append((int(parts[0]), int(parts[1])))
        except Exception:
            return None
    if len(pts) == 4:
        log_event("CORNERS", "Loaded cached corners from %s: %s" % (path, str(pts)))
        return pts
    return None

def create_car_status_diag():
    return {
        "last_status": -1,
        "status_streak": 0,
        "failure_total": 0,
        "failure_by_status": {}
    }

def car_status_is_failure(status_flags):
    return status_flags not in (0, CAR_STATUS_FOUND)

def update_car_status_diag(diag, status_flags):
    if diag is None:
        return None
    if status_flags == diag["last_status"]:
        diag["status_streak"] += 1
        return diag

    diag["last_status"] = status_flags
    diag["status_streak"] = 1
    if car_status_is_failure(status_flags):
        failure_by_status = diag["failure_by_status"]
        diag["failure_total"] += 1
        failure_by_status[status_flags] = failure_by_status.get(status_flags, 0) + 1
    return diag

def get_car_status_reason_count(diag, status_flags):
    if diag is None or not car_status_is_failure(status_flags):
        return 0
    return diag["failure_by_status"].get(status_flags, 0)

def build_car_status_packet(status_flags, diag):
    if diag is None:
        return "CSTAT:%d\n" % status_flags
    return "CSTAT:%d;NF:%d;ST:%d;SE:%d\n" % (
        status_flags,
        diag["failure_total"],
        diag["status_streak"],
        get_car_status_reason_count(diag, status_flags)
    )

ABS_DIAG_NONE = 0
ABS_DIAG_MAP_MISSING = 1
ABS_DIAG_DIM_INVALID = 2
ABS_DIAG_CENTERS_FAIL = 3
ABS_DIAG_UV_FAIL = 4
ABS_DIAG_CONF_LOW = 5

# ABS 断流错误码（$ABSBREAK$:N 的 N）
ABSBREAK_CAR_NOT_FOUND = 0  # 小车未检测到（无色块/无配对）
ABSBREAK_MAP_MISSING  = 1  # 地图角点丢失
ABSBREAK_DIM_INVALID  = 2  # 地图边界尺寸无效
ABSBREAK_CENTERS_FAIL = 3  # 格心计算失败
ABSBREAK_UV_FAIL      = 4  # UV 坐标逆映射失败
ABSBREAK_OUT_OF_ROI   = 5  # 小车超出搜索 ROI

def create_abs_diag():
    return {
        "last_reason": ABS_DIAG_NONE,
        "reason_streak": 0,
        "failure_total": 0,
        "failure_by_reason": {}
    }

def update_abs_diag(diag, reason_code):
    if diag is None:
        return None
    if reason_code == ABS_DIAG_NONE:
        diag["last_reason"] = ABS_DIAG_NONE
        diag["reason_streak"] = 0
        return diag
    if reason_code == diag["last_reason"]:
        diag["reason_streak"] += 1
        return diag

    diag["last_reason"] = reason_code
    diag["reason_streak"] = 1
    failure_by_reason = diag["failure_by_reason"]
    diag["failure_total"] += 1
    failure_by_reason[reason_code] = failure_by_reason.get(reason_code, 0) + 1
    return diag

def get_abs_diag_reason_count(diag, reason_code):
    if diag is None or reason_code == ABS_DIAG_NONE:
        return 0
    return diag["failure_by_reason"].get(reason_code, 0)

def build_abs_diag_packet(diag):
    if diag is None:
        return "ADIAG:0;NF:0;ST:0;SE:0\n"
    return "ADIAG:%d;NF:%d;ST:%d;SE:%d\n" % (
        diag["last_reason"],
        diag["failure_total"],
        diag["reason_streak"],
        get_abs_diag_reason_count(diag, diag["last_reason"])
    )

def push_abs_diag(reason_code, diag):
    update_abs_diag(diag, reason_code)
    uart.write(build_abs_diag_packet(diag))

def maybe_send_car_status(last_status_flags, last_status_tick_ms, status_flags, diag=None, period_ms=500):
    now_tick_ms = time.ticks_ms()
    if (status_flags != last_status_flags or
            time.ticks_diff(now_tick_ms, last_status_tick_ms) >= period_ms):
        uart.write(build_car_status_packet(status_flags, diag))
        return status_flags, now_tick_ms
    return last_status_flags, last_status_tick_ms

UART_RX_BUFFER_MAX = 256

def append_uart_rx_buffer(rx_buf, data):
    """
    串口输入清洗：
    - 协议命令只使用 ASCII；非 ASCII/控制字符直接丢弃，避免 decode 异常丢掉整包。
    - CR 统一转 LF。
    - 缓冲区过长时只保留最后一个未完成行，防止噪声堆积拖慢主循环。
    """
    if not data:
        return rx_buf

    chars = []
    for b in data:
        if not isinstance(b, int):
            b = ord(b)
        if b == 10 or b == 13:
            chars.append("\n")
        elif 32 <= b <= 126:
            chars.append(chr(b))

    if chars:
        rx_buf += "".join(chars)

    if len(rx_buf) > UART_RX_BUFFER_MAX:
        last_newline = rx_buf.rfind("\n")
        if last_newline != -1:
            rx_buf = rx_buf[last_newline + 1:]
        else:
            rx_buf = rx_buf[-UART_RX_BUFFER_MAX // 2:]
    return rx_buf

def pop_uart_line(rx_buf):
    end_idx = rx_buf.find("\n")
    if end_idx == -1:
        return None, rx_buf
    line = rx_buf[:end_idx].strip()
    return line, rx_buf[end_idx + 1:]

def parse_grid_command_payload(payload):
    try:
        parts = payload.split(",")
        if len(parts) != 2:
            return None
        row = int(parts[0])
        col = int(parts[1])
        if row < 0 or row >= RawGrid_rows or col < 0 or col >= RawGrid_cols:
            return None
        return (row, col)
    except Exception:
        return None

# 颜色阈值配置 (Updated from 寻找色块 调试版.py)
# 1=TNT, 2=Box, 4=Dest, 8=Car
RED_THRESHOLD =  (21, 100, 39, 92, -43, 37)     # 红色(TNT)1500曝光(0, 100, 35, 127, -75, 61)
YELLOW_THRESHOLD = (47, 100, -53, 6, 52, 127)   # 黄色(箱子)准确的(47, 100, -53, 6, 52, 127)
LA_PINK_THRESHOLD = (0, 100, 81, 127, -92, -41)   #目的地
CAR_THRESHOLD = (70, 100, -128, -33, -128, 127)    # 小车(淡蓝/淡绿)和黄色箱子
CAR_THRESHOLD_PART1_GREEN = (40, 100, -128, -41, 5, 85)#(0, 100, -128, -51, 5, 85)
CAR_THRESHOLD_PART2_BLUE =(40, 100, -128, -10, -128, -10)#(40, 100, -128, -14, -128, -10))
ground_threshold = (15, 54, 29, 78, -107, -73) # 地面阈值 (原有)

# ----- 小车备用阈值 (2026-06-02 现场实测, 不同地图区域下的 8 组蓝/绿) -----
# 现场问题: 主阈值 (65,100,...) 在小车移到地图边缘/角落时, 因曝光和色温变化,
#          蓝/绿色块偏离主阈值 → 找不到 blob → find_best_virtual_car_blob 配对失败
#          → 报 CAR_STATUS_NO_PAIR → ABS 断流。
# 修法: 把 8 组备用阈值 union 成 1 个 "宽阈值", 跟主阈值一起传给 find_blobs。
#       1 次 find_blobs 调用内部分别按 2 个 threshold 跑, 合并 blob 返回 → 性能 ≈ 2x 主阈值,
#       但配对过滤阶段会把噪声 blob 自然筛掉, 不影响 ABS 输出。
#
# 8 个蓝 (按用户标的位置):
#  1: (64, 89, -48, -19, -34, -5)   左上
#  2: (64, 93, -51, -31, -21, -6)   右下
#  3: (62, 93, -52, -17, -32, -2)   左下
#  4: (81, 92, -57, -28, -31, 6)    中心
#  5: (83, 92, -55, -35, -30, 9)    右上
#  6: (76, 93, -58, -27, -30, 8)    右上角
#  7: (78, 93, -59, -30, -31, 3)    右下角
#  8: (83, 92, -57, -34, -24, 2)    近左上
#  8 个绿 (按用户标的位置):
#  1: (76, 90, -84, -34, 7, 84)     右上
#  2: (77, 90, -84, -34, 7, 84)     右下
#  3: (76, 90, -81, -40, 7, 84)     中心
#  4: (57, 89, -86, -26, -6, 84)    左下
#  5: (57, 91, -86, -23, -6, 84)    左下角
#  6: (68, 91, -86, -23, -6, 84)    左上角
#  7: (68, 90, -79, -22, 7, 83)     近左上
#  8: (77, 90, -80, -33, -4, 87)    右下
CAR_BLUE_ALTS = [
    (64, 89, -48, -19, -34, -5),  # 1 左上
    (64, 93, -51, -31, -21, -6),  # 2 右下
    (62, 93, -52, -17, -32, -2),  # 3 左下
    (81, 92, -57, -28, -31, 6),   # 4 中心
    (83, 92, -55, -35, -30, 9),   # 5 右上
    (76, 93, -58, -27, -30, 8),   # 6 右上角
    (78, 93, -59, -30, -31, 3),   # 7 右下角
    (83, 92, -57, -34, -24, 2),   # 8 近左上
]
CAR_GREEN_ALTS = [
    (76, 90, -84, -34, 7, 84),    # 1 右上
    (77, 90, -84, -34, 7, 84),    # 2 右下
    (76, 90, -81, -40, 7, 84),    # 3 中心
    (57, 89, -86, -26, -6, 84),   # 4 左下
    (57, 91, -86, -23, -6, 84),   # 5 左下角
    (68, 91, -86, -23, -6, 84),   # 6 左上角
    (68, 90, -79, -22, 7, 83),    # 7 近左上
    (77, 90, -80, -33, -4, 87),   # 8 右下
]
# Union 阈值: 8 个 alt 各自通道的 min/max 合并出 1 个宽阈值
# 蓝: L∈[62,93], A∈[-59,-17], B∈[-34,9]    (跟 ground_threshold 的 B∈[-128,-70] 不重叠)
# 绿: L∈[57,91], A∈[-86,-22], B∈[-6,87]    (B 放宽到 -6 是为了覆盖近黑色边缘高光, A/B 范围仍卡在绿色区域)
# 用法 (2026-06-02 用户要求: 主阈值优先, 失败时才切到 union):
#   主路径:  find_blobs([CAR_THRESHOLD_PART1_GREEN], ...)   性能等同原版
#   备用路径: find_blobs([CAR_GREEN_UNION], ...)             仅在主配对失败时跑
CAR_BLUE_UNION = (62, 93, -59, -17, -34, 9)
CAR_GREEN_UNION = (57, 91, -86, -22, -6, 87)

# 针对不同物体设置独立的过滤阈值 {code: (min_pixels, min_area, max_pixels, max_area)}
# 放宽 max_pixels 和 max_area 以允许相邻元素粘连 (参考 寻找色块.py)
THRESHOLDS_CONFIG = {
    1: (55, 60, 10000, 10000), # TNT
    2: (60, 70, 10000, 10000), # Box
    4: (80, 80, 10000, 10000), # Dest
    8: (70, 80, 10000, 10000)  # Car
}

RawGrid_rows = 12
RawGrid_cols = 16
DEBUG_CAR_NEIGHBOR_DIAG = False
CAR_DIAG_EXPAND_RATIO = 0.18
CAR_DIAG_OFFSET_RATIO = 0.30
ENABLE_ABS_MEASUREMENT = True
ABS_MEASUREMENT_MIN_CONFIDENCE = 0.30
CAR_WINDOW_PADDING_GRID = 0.5       # 滑动窗口额外边距（格），降低透视/运动导致的出窗概率
CAR_MAX_JUMP_GRID = 3.0             # 窗口候选相对预测点的最大单帧跳变，超过则全图复核
CAR_GRID_HYSTERESIS = 0.12          # 离散格子切换迟滞（格），降低压线时 CAR 在相邻格之间抖动

def find_grid_centers(corners, rows=RawGrid_rows, cols=RawGrid_cols):
    """
    根据四个角点和行列数，计算每个格子的中心坐标
    corners: [(x1,y1), (x2,y2), (x3,y3), (x4,y4)] -> 左上, 右上, 右下, 左下
    """
    if not corners or not isinstance(corners, (list, tuple)) or len(corners) != 4:
        return []

    grid_points = []
    # 生成理想网格的归一化坐标 (0.0 ~ 1.0)
    for i in range(rows):     # 行索引
        for j in range(cols): # 列索引
            # 计算每个格子中心的归一化坐标
            # 格子中心在 (j+0.5)/cols, (i+0.5)/rows
            u = (j + 0.5) / cols
            v = (i + 0.5) / rows
            grid_points.append((u, v))

    # 目标区域的四个角点 (用户传入的屏幕坐标)
    dst_points = corners

    # 透视变换/双线性插值函数
    def perspective_transform(point):
        u, v = point # u是横向比例，v是纵向比例

        x1, y1 = dst_points[0] # 左上
        x2, y2 = dst_points[1] # 右上
        x3, y3 = dst_points[2] # 右下
        x4, y4 = dst_points[3] # 左下

        # 双线性插值公式
        # 上边的点
        top_x = x1 + (x2 - x1) * u
        top_y = y1 + (y2 - y1) * u
        # 下边的点
        bottom_x = x4 + (x3 - x4) * u
        bottom_y = y4 + (y3 - y4) * u

        # 最终点在上下两点连线上，由 v 决定位置
        mapped_x = top_x + (bottom_x - top_x) * v
        mapped_y = top_y + (bottom_y - top_y) * v

        return (int(mapped_x), int(mapped_y))

    # 计算所有中心点的实际屏幕坐标
    centers = [perspective_transform(p) for p in grid_points]
    return centers

def clamp01(value):
    if value < 0.0:
        return 0.0
    if value > 1.0:
        return 1.0
    return value

def bilinear_map_point(corners, u, v):
    """
    与 find_grid_centers() 同源的双线性映射。
    给定归一化坐标 (u, v)，返回其在图像中的浮点位置。
    """
    x1, y1 = corners[0] # 左上
    x2, y2 = corners[1] # 右上
    x3, y3 = corners[2] # 右下
    x4, y4 = corners[3] # 左下

    top_x = x1 + (x2 - x1) * u
    top_y = y1 + (y2 - y1) * u
    bottom_x = x4 + (x3 - x4) * u
    bottom_y = y4 + (y3 - y4) * u

    mapped_x = top_x + (bottom_x - top_x) * v
    mapped_y = top_y + (bottom_y - top_y) * v
    return (mapped_x, mapped_y)

def invert_bilinear_uv(corners, px, py):
    """
    将图像点反解到 find_grid_centers() 使用的归一化坐标系。
    使用牛顿迭代，失败时返回 None。
    """
    if not corners or len(corners) != 4:
        return None

    bounds = quad_bounds(corners)
    if not bounds:
        return None

    x_min, y_min, w, h = bounds
    if w <= 0 or h <= 0:
        return None

    x1, y1 = corners[0]
    x2, y2 = corners[1]
    x3, y3 = corners[2]
    x4, y4 = corners[3]

    ax = x2 - x1
    ay = y2 - y1
    bx = x4 - x1
    by = y4 - y1
    cx = x1 - x2 + x3 - x4
    cy = y1 - y2 + y3 - y4

    # 用包围盒归一化结果作为初值，足够接近时迭代很快收敛。
    u = clamp01((px - x_min) / float(w))
    v = clamp01((py - y_min) / float(h))

    for _ in range(8):
        mapped_x, mapped_y = bilinear_map_point(corners, u, v)
        err_x = mapped_x - px
        err_y = mapped_y - py

        if err_x * err_x + err_y * err_y < 0.25:
            return (clamp01(u), clamp01(v))

        dx_du = ax + cx * v
        dy_du = ay + cy * v
        dx_dv = bx + cx * u
        dy_dv = by + cy * u

        det = dx_du * dy_dv - dx_dv * dy_du
        if abs(det) < 1e-6:
            return None

        du = (err_x * dy_dv - err_y * dx_dv) / det
        dv = (dx_du * err_y - dy_du * err_x) / det

        u = clamp01(u - du)
        v = clamp01(v - dv)

    mapped_x, mapped_y = bilinear_map_point(corners, u, v)
    err_x = mapped_x - px
    err_y = mapped_y - py
    if err_x * err_x + err_y * err_y > 4.0:
        return None
    return (clamp01(u), clamp01(v))

def point_to_center_grid_coords(px, py, corners, rows=RawGrid_rows, cols=RawGrid_cols):
    """
    将图像中的小车参考点换算到“格中心坐标系”：
    - row 对应图像 y 方向
    - col 对应图像 x 方向
    - 第 0 行/列中心分别记为 1.0，和 MCU 的 (row + 1)/(col + 1) 语义一致
    """
    uv = invert_bilinear_uv(corners, px, py)
    if uv is None:
        bounds = quad_bounds(corners)
        if not bounds:
            return None
        x_min, y_min, w, h = bounds
        if w <= 0 or h <= 0:
            return None
        u = clamp01((px - x_min) / float(w))
        v = clamp01((py - y_min) / float(h))
    else:
        u, v = uv

    center_row = v * rows + 0.5
    center_col = u * cols + 0.5
    return (center_row, center_col)

def measure_car_global_center(best_blob_cx, best_blob_cy, map_corners):
    center = point_to_center_grid_coords(best_blob_cx, best_blob_cy, map_corners)
    if not center:
        return None
    car_center_row, car_center_col = center
    return (car_center_row, car_center_col)

def estimate_global_measurement_confidence(car_blob_rect, map_corners, car_center_row, car_center_col):
    conf = 1.0
    if not car_blob_rect:
        return 0.0
    if not map_corners or len(map_corners) != 4:
        return 0.0
    if car_center_row < 0.5 or car_center_row > RawGrid_rows + 0.5:
        conf *= 0.5
    if car_center_col < 0.5 or car_center_col > RawGrid_cols + 0.5:
        conf *= 0.5
    return conf

def maybe_log_abs_measurement(last_abs_log_msg, last_abs_log_tick_ms,
                              car_center_row, car_center_col,
                              car_final_row, car_final_col, abs_conf):
    if not ENABLE_DEBUG_LOG:
        return last_abs_log_msg, last_abs_log_tick_ms
    abs_log_msg = "row=%.2f col=%.2f conf=%.2f car=(%d,%d)" % (
        car_center_row, car_center_col, abs_conf, car_final_row, car_final_col
    )
    now_tick_ms = time.ticks_ms()
    if (abs_log_msg != last_abs_log_msg or
            time.ticks_diff(now_tick_ms, last_abs_log_tick_ms) >= 500):
        log_event("ABS", abs_log_msg)
        return abs_log_msg, now_tick_ms
    return last_abs_log_msg, last_abs_log_tick_ms

def calc_crc8(data_str):
    crc = 0x00
    for char in data_str:
        crc ^= ord(char)
        for _ in range(8):
            if crc & 0x80:
                crc = (crc << 1) ^ 0x07
            else:
                crc <<= 1
            crc &= 0xFF
    return crc

def build_abs_output(car_center_row, car_center_col, car_final_row, car_final_col, frame_dt_raw_ms, conf):
    body = "ABS:%.2f,%.2f;CAR:%d,%d;DT:%d;CONF:%.2f" % (
        car_center_row, car_center_col,
        car_final_row, car_final_col,
        frame_dt_raw_ms, conf)
    return "%s;CRC:%02X\n" % (body, calc_crc8(body))

def apply_axis_hysteresis(value, proposed_idx, previous_idx, max_idx, hysteresis):
    if previous_idx is None or hysteresis <= 0:
        return proposed_idx
    if previous_idx < 0 or previous_idx > max_idx:
        return proposed_idx
    if proposed_idx == previous_idx:
        return proposed_idx

    if proposed_idx > previous_idx:
        boundary = previous_idx + 1.5
        if value < boundary + hysteresis:
            return previous_idx
    else:
        boundary = previous_idx + 0.5
        if value >= boundary - hysteresis:
            return previous_idx
    return proposed_idx

def center_coords_to_grid_index(center_row, center_col, rows=RawGrid_rows, cols=RawGrid_cols,
                                previous_grid=None, hysteresis=0.0):
    """
    将连续格心坐标转换为 0-based 离散格坐标。
    previous_grid + hysteresis 用于压线时保持上一格，降低 CAR 离散输出抖动。
    """
    row = int(math.floor(center_row - 0.5))
    col = int(math.floor(center_col - 0.5))
    if row < 0:
        row = 0
    elif row >= rows:
        row = rows - 1
    if col < 0:
        col = 0
    elif col >= cols:
        col = cols - 1

    if previous_grid is not None:
        prev_row, prev_col = previous_grid
        row = apply_axis_hysteresis(center_row, row, prev_row, rows - 1, hysteresis)
        col = apply_axis_hysteresis(center_col, col, prev_col, cols - 1, hysteresis)
    return row, col

def check_color_in_threshold(l, a, b, threshold):
    """检查 LAB 值是否在阈值范围内"""
    # OpenMV 阈值格式: (L_min, L_max, A_min, A_max, B_min, B_max)
    if not threshold or len(threshold) != 6:
        return False
    l_min, l_max, a_min, a_max, b_min, b_max = threshold

    # 2026-06-02 加注释: 下面的 swap 不要去掉!
    # 现状: YELLOW_THRESHOLD = (65, 100, 127, -50, 38, 127) 的 A 通道写反了
    # (a_min=127, a_max=-50), swap 自动兜成 [-50, 127] 才工作。
    # 其它 threshold 都是 min<max, 不会触发 swap, 行为等价。
    # 如果以后改 YELLOW 阈值, 要么写成 a_min < a_max 顺序, 要么保留这个 swap。
    if l_min > l_max: l_min, l_max = l_max, l_min
    if a_min > a_max: a_min, a_max = a_max, a_min
    if b_min > b_max: b_min, b_max = b_max, b_min

    return (l_min <= l <= l_max) and (a_min <= a <= a_max) and (b_min <= b <= b_max)

def rect_to_corners(rect):
    """将 (x, y, w, h) 转成四角点。"""
    if not rect:
        return None
    x, y, w, h = rect
    return [
        (int(x), int(y)),
        (int(x + w), int(y)),
        (int(x + w), int(y + h)),
        (int(x), int(y + h))
    ]

def clip_quad(corners, img_w, img_h):
    """将四边形角点限制在图像范围内。"""
    if not corners or len(corners) != 4:
        return None
    clipped = []
    for x, y in corners:
        cx = min(max(int(x), 0), img_w - 1)
        cy = min(max(int(y), 0), img_h - 1)
        clipped.append((cx, cy))
    return clipped

def quad_bounds(corners):
    """计算四边形的包围盒 (x, y, w, h)。"""
    if not corners or len(corners) != 4:
        return None
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    x_min = min(xs)
    y_min = min(ys)
    x_max = max(xs)
    y_max = max(ys)
    return (x_min, y_min, x_max - x_min, y_max - y_min)

def quad_ratio(corners):
    """估算四边形的宽高比，用于仲裁。"""
    if not corners or len(corners) != 4:
        return 0
    top_len = math.sqrt((corners[1][0] - corners[0][0]) ** 2 + (corners[1][1] - corners[0][1]) ** 2)
    bottom_len = math.sqrt((corners[2][0] - corners[3][0]) ** 2 + (corners[2][1] - corners[3][1]) ** 2)
    left_len = math.sqrt((corners[3][0] - corners[0][0]) ** 2 + (corners[3][1] - corners[0][1]) ** 2)
    right_len = math.sqrt((corners[2][0] - corners[1][0]) ** 2 + (corners[2][1] - corners[1][1]) ** 2)
    avg_w = (top_len + bottom_len) * 0.5
    avg_h = (left_len + right_len) * 0.5
    if avg_h < 1:
        return 0
    return avg_w / avg_h

def average_quads(quad_a, quad_b):
    """按角点位置对两个四边形做均值融合。"""
    if not quad_a or not quad_b:
        return None
    return [
        ((quad_a[i][0] + quad_b[i][0]) // 2, (quad_a[i][1] + quad_b[i][1]) // 2)
        for i in range(4)
    ]

def draw_quad_outline(img, quad, color, thickness=1):
    """按顺序连接四边形角点，绘制细线轮廓。"""
    if not quad or len(quad) != 4:
        return
    for i in range(4):
        x1, y1 = quad[i]
        x2, y2 = quad[(i + 1) % 4]
        img.draw_line(int(x1), int(y1), int(x2), int(y2), color=color, thickness=thickness)

def draw_map_debug_overlays(img, gray_quad, inner_quad, blue_outer_quad, final_quad):
    """在本帧所有识别流程结束后，再统一绘制地图调试边框。"""
    if not ENABLE_DEBUG_DRAW:
        return
    # draw_quad_outline(img, gray_quad, color=(255, 255, 0), thickness=1)
    # draw_quad_outline(img, inner_quad, color=(0, 255, 0), thickness=1)
    # draw_quad_outline(img, blue_outer_quad, color=(0, 255, 255), thickness=1)
    draw_quad_outline(img, final_quad, color=(255, 255, 255), thickness=1)

class VirtualCarBlob:
    """唯一小车候选的轻量包装，兼容 blob 接口。"""
    def __init__(self, cx, cy, x, y, w, h):
        self._cx = cx
        self._cy = cy
        self._x = x
        self._y = y
        self._w = w
        self._h = h
        self.code_value = 8

    def cx(self): return self._cx
    def cy(self): return self._cy
    def x(self): return self._x
    def y(self): return self._y
    def w(self): return self._w
    def h(self): return self._h
    def rect(self): return (self._x, self._y, self._w, self._h)
    def code(self): return 8

def build_virtual_car_blob(blue_blob, green_blob):
    """将一对蓝/绿候选合成为一个小车候选。"""
    car_cx = (blue_blob.cx() + green_blob.cx()) // 2
    car_cy = (blue_blob.cy() + green_blob.cy()) // 2
    car_x = min(blue_blob.x(), green_blob.x())
    car_y = min(blue_blob.y(), green_blob.y())
    car_w = max(blue_blob.x() + blue_blob.w(), green_blob.x() + green_blob.w()) - car_x
    car_h = max(blue_blob.y() + blue_blob.h(), green_blob.y() + green_blob.h()) - car_y
    return VirtualCarBlob(car_cx, car_cy, car_x, car_y, car_w, car_h)

def find_best_virtual_car_blob(blue_blobs, green_blobs, pairing_mult=1.5):
    """
    在所有有效蓝/绿配对中只保留一个最佳小车候选。
    先比较归一化中心距，再用合并面积做平局仲裁。
    pairing_mult: 配对距离乘数，TRACKING 阶段可放宽以增强鲁棒性。
    """
    best_blob = None
    best_score = None

    for bb in blue_blobs:
        for gb in green_blobs:
            dist_sq = (bb.cx() - gb.cx())**2 + (bb.cy() - gb.cy())**2
            limit_dist_sq = (max(bb.w(), bb.h()) * pairing_mult) ** 2
            if dist_sq >= limit_dist_sq:
                continue

            candidate = build_virtual_car_blob(bb, gb)
            combined_area = candidate.w() * candidate.h()
            # 更小的归一化距离更可信；距离近似时优先更完整的目标。
            score = (dist_sq * 1000) // max(1, limit_dist_sq)

            if (best_blob is None or
                    score < best_score[0] or
                    (score == best_score[0] and combined_area > best_score[1])):
                best_blob = candidate
                best_score = (score, combined_area)

    return best_blob

def blob_center_in_roi(blob, roi):
    """判断 blob 中心是否位于给定 ROI 内。"""
    if not blob or not roi:
        return False
    rx, ry, rw, rh = roi
    if rw <= 0 or rh <= 0:
        return False
    return (rx <= blob.cx() < rx + rw) and (ry <= blob.cy() < ry + rh)

def count_blobs_outside_roi(blobs, roi):
    """统计中心点落在 ROI 外的 blob 数量。"""
    if not blobs:
        return 0
    count = 0
    for blob in blobs:
        if not blob_center_in_roi(blob, roi):
            count += 1
    return count

def analyze_car_detection_failure(img, roi, roi_green_blobs, roi_blue_blobs):
    """
    将“本帧没形成小车候选”细分成更明确的 4 类：
    - 没找到绿
    - 没找到蓝
    - 找到了但没配对
    - 找到了但超出 ROI
    """
    roi_green_count = len(roi_green_blobs)
    roi_blue_count = len(roi_blue_blobs)

    if roi_green_count > 0 and roi_blue_count > 0:
        return (CAR_STATUS_NO_PAIR,
                "No car blobs detected [找到但没配对]. "
                "roi_green=%d roi_blue=%d" % (roi_green_count, roi_blue_count))

    full_green_blobs = img.find_blobs([CAR_THRESHOLD_PART1_GREEN], pixels_threshold=10, area_threshold=10, merge=False)
    full_blue_blobs = img.find_blobs([CAR_THRESHOLD_PART2_BLUE], pixels_threshold=10, area_threshold=10, merge=False)
    full_green_count = len(full_green_blobs)
    full_blue_count = len(full_blue_blobs)
    outside_green_count = count_blobs_outside_roi(full_green_blobs, roi)
    outside_blue_count = count_blobs_outside_roi(full_blue_blobs, roi)

    if outside_green_count > 0 or outside_blue_count > 0:
        return (CAR_STATUS_OUT_OF_ROI,
                "No car blobs detected [找到了但超出ROI]. "
                "roi=%s roi_green=%d roi_blue=%d full_green=%d full_blue=%d out_green=%d out_blue=%d" % (
                    str(roi), roi_green_count, roi_blue_count,
                    full_green_count, full_blue_count,
                    outside_green_count, outside_blue_count))

    status_flags = 0
    if full_green_count == 0:
        status_flags |= CAR_STATUS_NO_GREEN
    if full_blue_count == 0:
        status_flags |= CAR_STATUS_NO_BLUE
    if roi_green_count == 0 and roi_blue_count == 0:
        return (status_flags,
                "No car blobs detected [没找到绿][没找到蓝]. "
                "roi_green=0 roi_blue=0 full_green=%d full_blue=%d" % (
                    full_green_count, full_blue_count))
    if roi_green_count == 0:
        return (status_flags if status_flags else CAR_STATUS_NO_GREEN,
                "No car blobs detected [没找到绿]. "
                "roi_green=0 roi_blue=%d full_green=%d full_blue=%d" % (
                    roi_blue_count, full_green_count, full_blue_count))
    return (status_flags if status_flags else CAR_STATUS_NO_BLUE,
            "No car blobs detected [没找到蓝]. "
            "roi_green=%d roi_blue=0 full_green=%d full_blue=%d" % (
                roi_green_count, full_green_count, full_blue_count))

def find_car_blob_in_roi(img, roi, pairing_mult, context_tag=""):
    """
    在给定 ROI 内查找小车双色组合。
    返回: (best_car_blob, green_blobs, blue_blobs, used_union_fallback)
    """
    green_blobs = img.find_blobs([CAR_THRESHOLD_PART1_GREEN], roi=roi,
                                 pixels_threshold=10, area_threshold=10, merge=False)
    blue_blobs = img.find_blobs([CAR_THRESHOLD_PART2_BLUE], roi=roi,
                                pixels_threshold=10, area_threshold=10, merge=False)
    best_car_blob = find_best_virtual_car_blob(blue_blobs, green_blobs, pairing_mult)
    if best_car_blob:
        return best_car_blob, green_blobs, blue_blobs, False

    if context_tag:
        log_event("WARN", "main car thresholds pair failed (%s), trying union fallback" % context_tag)
    else:
        log_event("WARN", "main car thresholds pair failed, trying union fallback")

    green_blobs = img.find_blobs([CAR_GREEN_UNION], roi=roi,
                                 pixels_threshold=10, area_threshold=10, merge=False)
    blue_blobs = img.find_blobs([CAR_BLUE_UNION], roi=roi,
                                pixels_threshold=10, area_threshold=10, merge=False)
    best_car_blob = find_best_virtual_car_blob(blue_blobs, green_blobs, pairing_mult)
    if best_car_blob:
        if context_tag:
            log_event("WARN", "union fallback succeeded for car detection (%s)" % context_tag)
        else:
            log_event("WARN", "union fallback succeeded for car detection")
    return best_car_blob, green_blobs, blue_blobs, True

def find_nearest_car_blob_to_grid(img, roi, pairing_mult, map_corners,
                                  target_row, target_col, context_tag=""):
    """
    全图复核时使用：在所有蓝/绿配对候选中选择最接近预测格心坐标的目标，
    而不是只按蓝绿配对距离选择，避免同一帧内全图复核仍选回窗口里的错误候选。
    返回: (best_blob, green_blobs, blue_blobs, measured_center, dist_sq)
    """
    best_blob = None
    best_center = None
    best_dist_sq = None

    green_blobs = img.find_blobs([CAR_THRESHOLD_PART1_GREEN], roi=roi,
                                 pixels_threshold=10, area_threshold=10, merge=False)
    blue_blobs = img.find_blobs([CAR_THRESHOLD_PART2_BLUE], roi=roi,
                                pixels_threshold=10, area_threshold=10, merge=False)

    for bb in blue_blobs:
        for gb in green_blobs:
            candidate = find_best_virtual_car_blob([bb], [gb], pairing_mult)
            if not candidate:
                continue
            center = measure_car_global_center(candidate.cx(), candidate.cy(), map_corners)
            if not center:
                continue
            row, col = center
            dist_sq = (row - target_row) * (row - target_row) + (col - target_col) * (col - target_col)
            if best_blob is None or dist_sq < best_dist_sq:
                best_blob = candidate
                best_center = center
                best_dist_sq = dist_sq

    if best_blob:
        return best_blob, green_blobs, blue_blobs, best_center, best_dist_sq

    if context_tag:
        log_event("WARN", "nearest car main thresholds failed (%s), trying union fallback" % context_tag)

    green_blobs = img.find_blobs([CAR_GREEN_UNION], roi=roi,
                                 pixels_threshold=10, area_threshold=10, merge=False)
    blue_blobs = img.find_blobs([CAR_BLUE_UNION], roi=roi,
                                pixels_threshold=10, area_threshold=10, merge=False)

    for bb in blue_blobs:
        for gb in green_blobs:
            candidate = find_best_virtual_car_blob([bb], [gb], pairing_mult)
            if not candidate:
                continue
            center = measure_car_global_center(candidate.cx(), candidate.cy(), map_corners)
            if not center:
                continue
            row, col = center
            dist_sq = (row - target_row) * (row - target_row) + (col - target_col) * (col - target_col)
            if best_blob is None or dist_sq < best_dist_sq:
                best_blob = candidate
                best_center = center
                best_dist_sq = dist_sq

    return best_blob, green_blobs, blue_blobs, best_center, best_dist_sq

def predict_car_pixel_from_kalman(map_corners):
    if not (KALMAN_ENABLE and kalman_initialized and map_corners):
        return None
    try:
        predicted_row = state_x[0] + state_x[2]
        predicted_col = state_x[1] + state_x[3]
        predicted_row = max(0.5, min(RawGrid_rows + 0.5, predicted_row))
        predicted_col = max(0.5, min(RawGrid_cols + 0.5, predicted_col))
        u = clamp01((predicted_col - 0.5) / RawGrid_cols)
        v = clamp01((predicted_row - 0.5) / RawGrid_rows)
        px, py = bilinear_map_point(map_corners, u, v)
        return (int(px), int(py), predicted_row, predicted_col)
    except Exception as e:
        log_event("WARN", "Kalman ROI prediction failed: %s" % str(e))
        return None

def process_abs_tracking_frame(img, map_corners, tracking_pos_history,
                               active_track_target, pending_check_target,
                               last_abs_log_msg, last_abs_log_tick_ms,
                               last_car_status_flags, last_car_status_tick_ms,
                               car_status_diag, abs_diag, frame_capture_ms,
                               allow_check_reply,
                               abs_sent_out=None,
                               break_reason_out=None):
    global last_car_px, last_car_valid, kalman_initialized, state_x, kalman_P
    """
    复用同一套小车检测 + ABS/VEC 输出逻辑。
    - 正常 TRACKING 模式：allow_check_reply=True
    - FIND_MAP 下的临时发车区定位：allow_check_reply=False
    """
    if abs_sent_out is not None:
        abs_sent_out[0] = False
    if break_reason_out is not None:
        break_reason_out[0] = -1

    if not map_corners:
        log_event("WARN", "Map corners missing.")
        push_abs_diag(ABS_DIAG_MAP_MISSING, abs_diag)
        # 2026-06-02 补: 失败路径也发 CSTAT, 让 MCU 知道"OpenART 在工作但无 ABS"。
        # 用 OUT_OF_ROI 表达"地图都没,自然不在 ROI"。period_ms=100 避免默认 500ms
        # 的沉默窗口, 让断流期 MCU 仍能持续看到状态。
        update_car_status_diag(car_status_diag, CAR_STATUS_OUT_OF_ROI)
        last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
            last_car_status_flags, last_car_status_tick_ms, CAR_STATUS_OUT_OF_ROI,
            car_status_diag, period_ms=100)
        if break_reason_out is not None:
            break_reason_out[0] = ABSBREAK_MAP_MISSING
        if allow_check_reply:
            last_car_px = None
            last_car_valid = False
            kalman_initialized = False
        return (tracking_pos_history, pending_check_target,
                last_abs_log_msg, last_abs_log_tick_ms,
                last_car_status_flags, last_car_status_tick_ms)

    xs = [c[0] for c in map_corners]
    ys = [c[1] for c in map_corners]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    w = int(x_max - x_min)
    h = int(y_max - y_min)

    if w <= 0 or h <= 0:
        log_event("WARN", "Invalid map dimensions.")
        push_abs_diag(ABS_DIAG_DIM_INVALID, abs_diag)
        # 2026-06-02 补: 失败路径也发 CSTAT, period_ms=100 (同 map_corners missing 注释)。
        update_car_status_diag(car_status_diag, CAR_STATUS_OUT_OF_ROI)
        last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
            last_car_status_flags, last_car_status_tick_ms, CAR_STATUS_OUT_OF_ROI,
            car_status_diag, period_ms=100)
        if break_reason_out is not None:
            break_reason_out[0] = ABSBREAK_DIM_INVALID
        if allow_check_reply:
            last_car_px = None
            last_car_valid = False
            kalman_initialized = False
        return (tracking_pos_history, pending_check_target,
                last_abs_log_msg, last_abs_log_tick_ms,
                last_car_status_flags, last_car_status_tick_ms)




    # ---- 滑动窗口 ROI 计算 ----
    roi_x = max(0, int(x_min))
    roi_y = max(0, int(y_min))
    roi_w = min(img.width() - roi_x, w)
    roi_h = min(img.height() - roi_y, h)
    full_map_roi = (roi_x, roi_y, roi_w, roi_h)
    search_roi = full_map_roi   # 默认全图
    search_source = "full"
    predicted_grid_center = None
    if allow_check_reply and ENABLE_SLIDING_WINDOW and last_car_valid and last_car_px is not None:
        est_cell_w = w / RawGrid_cols
        est_cell_h = h / RawGrid_rows
        win_w = int((WINDOW_SIZE_GRID + CAR_WINDOW_PADDING_GRID) * est_cell_w)
        win_h = int((WINDOW_SIZE_GRID + CAR_WINDOW_PADDING_GRID) * est_cell_h)
        predicted = predict_car_pixel_from_kalman(map_corners)
        if predicted:
            cx, cy, predicted_row, predicted_col = predicted
            predicted_grid_center = (predicted_row, predicted_col)
        else:
            cx, cy = last_car_px
        win_x = int(cx - win_w//2)
        win_y = int(cy - win_h//2)
        # 限制窗口不能超出地图边界
        win_x = max(roi_x, min(roi_x + roi_w - win_w, win_x))
        win_y = max(roi_y, min(roi_y + roi_h - win_h, win_y))
        win_w = min(win_w, roi_x + roi_w - win_x)
        win_h = min(win_h, roi_y + roi_h - win_y)
        if win_w > 10 and win_h > 10:
            search_roi = (win_x, win_y, win_w, win_h)
            search_source = "window"




    roi = full_map_roi

    detected_blobs = []
    pairing_mult = 3.0 if allow_check_reply else 1.5
    best_car_blob, green_blobs, blue_blobs, _ = find_car_blob_in_roi(
        img, search_roi, pairing_mult, search_source)

    selected_from_window = (search_source == "window")
    if not best_car_blob and selected_from_window:
        log_event("WARN", "car not found in sliding window, retrying full map ROI")
        if predicted_grid_center is not None:
            predicted_row, predicted_col = predicted_grid_center
            retry_blob, retry_green_blobs, retry_blue_blobs, retry_center, retry_jump_sq = \
                find_nearest_car_blob_to_grid(
                    img, full_map_roi, pairing_mult, map_corners,
                    predicted_row, predicted_col, "full-retry")
            green_blobs = retry_green_blobs
            blue_blobs = retry_blue_blobs
            if retry_blob and retry_center and retry_jump_sq <= CAR_MAX_JUMP_GRID * CAR_MAX_JUMP_GRID:
                best_car_blob = retry_blob
            elif retry_blob and retry_center:
                log_event("WARN",
                          "Full map retry rejected far car candidate jump %.2f grids"
                          % math.sqrt(retry_jump_sq))
        else:
            best_car_blob, green_blobs, blue_blobs, _ = find_car_blob_in_roi(
                img, full_map_roi, pairing_mult, "full-retry")
        selected_from_window = False

    if not best_car_blob:
        # 没找到小车时，清空上一帧位置，下次将使用全图搜索
        if allow_check_reply:
            last_car_px = None
            last_car_valid = False
            kalman_initialized = False


    if best_car_blob:
        detected_blobs.append(best_car_blob)

    if not detected_blobs:
        car_status_flags, car_status_msg = analyze_car_detection_failure(img, roi, green_blobs, blue_blobs)
        update_car_status_diag(car_status_diag, car_status_flags)
        last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
            last_car_status_flags, last_car_status_tick_ms, car_status_flags, car_status_diag)
        if ENABLE_DEBUG_DIAG:
            log_event("WARN", car_status_msg)
        if break_reason_out is not None:
            break_reason_out[0] = ABSBREAK_CAR_NOT_FOUND
        if allow_check_reply:
            last_car_px = None
            last_car_valid = False
            kalman_initialized = False
        tracking_pos_history = []
        return (tracking_pos_history, pending_check_target,
                last_abs_log_msg, last_abs_log_tick_ms,
                last_car_status_flags, last_car_status_tick_ms)

    best_blob = detected_blobs[0]
    best_blob_cx = best_blob.cx()
    best_blob_cy = best_blob.cy()
    best_blob_rect = best_blob.rect()

    measured_center = measure_car_global_center(best_blob_cx, best_blob_cy, map_corners)
    if not measured_center:
        push_abs_diag(ABS_DIAG_UV_FAIL, abs_diag)
        # 2026-06-02 补: 失败路径也发 CSTAT, period_ms=100。
        update_car_status_diag(car_status_diag, CAR_STATUS_OUT_OF_ROI)
        last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
            last_car_status_flags, last_car_status_tick_ms, CAR_STATUS_OUT_OF_ROI,
            car_status_diag, period_ms=100)
        if break_reason_out is not None:
            break_reason_out[0] = ABSBREAK_UV_FAIL
        if allow_check_reply:
            last_car_px = None
            last_car_valid = False
            kalman_initialized = False
        tracking_pos_history = []
        return (tracking_pos_history, pending_check_target,
                last_abs_log_msg, last_abs_log_tick_ms,
                last_car_status_flags, last_car_status_tick_ms)

    if (allow_check_reply and selected_from_window and
            predicted_grid_center is not None):
        predicted_row, predicted_col = predicted_grid_center
        measured_row, measured_col = measured_center
        jump_row = measured_row - predicted_row
        jump_col = measured_col - predicted_col
        jump_sq = jump_row * jump_row + jump_col * jump_col
        max_jump_sq = CAR_MAX_JUMP_GRID * CAR_MAX_JUMP_GRID
        if jump_sq > max_jump_sq:
            log_event("WARN",
                      "Window car candidate jump %.2f grids; retrying full map ROI"
                      % math.sqrt(jump_sq))
            retry_blob, retry_green_blobs, retry_blue_blobs, retry_center, retry_jump_sq = \
                find_nearest_car_blob_to_grid(
                    img, full_map_roi, pairing_mult, map_corners,
                    predicted_row, predicted_col, "jump-retry")

            if retry_blob and retry_center and retry_jump_sq < jump_sq:
                best_blob = retry_blob
                best_blob_cx = best_blob.cx()
                best_blob_cy = best_blob.cy()
                best_blob_rect = best_blob.rect()
                measured_center = retry_center
                green_blobs = retry_green_blobs
                blue_blobs = retry_blue_blobs
                log_event("WARN",
                          "Full map retry selected better car candidate jump %.2f grids"
                          % math.sqrt(retry_jump_sq))
            else:
                push_abs_diag(ABS_DIAG_CONF_LOW, abs_diag)
                update_car_status_diag(car_status_diag, CAR_STATUS_OUT_OF_ROI)
                last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
                    last_car_status_flags, last_car_status_tick_ms,
                    CAR_STATUS_OUT_OF_ROI, car_status_diag, period_ms=100)
                if break_reason_out is not None:
                    break_reason_out[0] = ABSBREAK_OUT_OF_ROI
                last_car_px = None
                last_car_valid = False
                kalman_initialized = False
                tracking_pos_history = []
                return (tracking_pos_history, pending_check_target,
                        last_abs_log_msg, last_abs_log_tick_ms,
                        last_car_status_flags, last_car_status_tick_ms)

    car_center_row, car_center_col = measured_center

    if allow_check_reply:
        last_car_px = (best_blob_cx, best_blob_cy)
        last_car_valid = True

    # ---- 卡尔曼滤波 ----
    if allow_check_reply and KALMAN_ENABLE:
        z = np.array([car_center_row, car_center_col], dtype=np.float)
        if not kalman_initialized:
            state_x = np.array([z[0], z[1], 0.0, 0.0], dtype=np.float)
            kalman_P = np.eye(4, dtype=np.float) * 1000
            kalman_initialized = True
        else:
            # 预测
            state_x = np.dot(kalman_F, state_x)
            kalman_P = np.dot(np.dot(kalman_F, kalman_P), kalman_F.T) + kalman_Q
            # 更新
            y_kf = z - np.dot(kalman_H, state_x)
            S = np.dot(np.dot(kalman_H, kalman_P), kalman_H.T) + kalman_R
            K = np.dot(np.dot(kalman_P, kalman_H.T), np.linalg.inv(S))
            state_x += np.dot(K, y_kf)
            kalman_P = np.dot(np.eye(4) - np.dot(K, kalman_H), kalman_P)
        # 使用滤波后的位置（限幅）
        filtered_row = max(0.5, min(RawGrid_rows + 0.5, state_x[0]))
        filtered_col = max(0.5, min(RawGrid_cols + 0.5, state_x[1]))
        car_center_row = filtered_row
        car_center_col = filtered_col


    if allow_check_reply:
        previous_grid = tracking_pos_history[-1] if len(tracking_pos_history) > 0 else None
        car_final_row, car_final_col = center_coords_to_grid_index(
            car_center_row, car_center_col,
            previous_grid=previous_grid,
            hysteresis=CAR_GRID_HYSTERESIS)
    else:
        centers = find_grid_centers(map_corners)
        if not centers:
            log_event("WARN", "Grid centers calculation failed.")
            push_abs_diag(ABS_DIAG_CENTERS_FAIL, abs_diag)
            # 2026-06-02 补: 失败路径也发 CSTAT, period_ms=100。
            update_car_status_diag(car_status_diag, CAR_STATUS_OUT_OF_ROI)
            last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
                last_car_status_flags, last_car_status_tick_ms, CAR_STATUS_OUT_OF_ROI,
                car_status_diag, period_ms=100)
            if break_reason_out is not None:
                break_reason_out[0] = ABSBREAK_CENTERS_FAIL
            return (tracking_pos_history, pending_check_target,
                    last_abs_log_msg, last_abs_log_tick_ms,
                    last_car_status_flags, last_car_status_tick_ms)

        est_cell_w = w / RawGrid_cols
        est_cell_h = h / RawGrid_rows
        previous_grid = tracking_pos_history[-1] if len(tracking_pos_history) > 0 else None
        car_final_row, car_final_col = center_coords_to_grid_index(
            car_center_row, car_center_col,
            previous_grid=previous_grid,
            hysteresis=CAR_GRID_HYSTERESIS)

        car_idx = car_final_row * RawGrid_cols + car_final_col
        cx, cy = centers[car_idx]
        dist_sq = (best_blob_cx - cx)**2 + (best_blob_cy - cy)**2
        limit_dist_sq = (est_cell_w * 0.6)**2 + (est_cell_h * 0.6)**2

        if dist_sq >= limit_dist_sq:
            update_car_status_diag(car_status_diag, CAR_STATUS_OUT_OF_ROI)
            last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
                last_car_status_flags, last_car_status_tick_ms, CAR_STATUS_OUT_OF_ROI, car_status_diag)
            if break_reason_out is not None:
                break_reason_out[0] = ABSBREAK_OUT_OF_ROI
            tracking_pos_history = []
            return (tracking_pos_history, pending_check_target,
                    last_abs_log_msg, last_abs_log_tick_ms,
                    last_car_status_flags, last_car_status_tick_ms)

    update_car_status_diag(car_status_diag, CAR_STATUS_FOUND)
    last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
        last_car_status_flags, last_car_status_tick_ms, CAR_STATUS_FOUND, car_status_diag)

    abs_conf = estimate_global_measurement_confidence(
        best_blob_rect, map_corners, car_center_row, car_center_col)
    if ENABLE_ABS_LOG and abs_conf > 0.0:
        last_abs_log_msg, last_abs_log_tick_ms = maybe_log_abs_measurement(
            last_abs_log_msg, last_abs_log_tick_ms,
            car_center_row, car_center_col,
            car_final_row, car_final_col, abs_conf)

    target_tag_row = -1
    target_tag_col = -1
    if active_track_target is not None:
        target_row, target_col = active_track_target
        target_tag_row = target_row
        target_tag_col = target_col
    elif pending_check_target is not None:
        target_row, target_col = pending_check_target
        target_tag_row = target_row
        target_tag_col = target_col
    else:
        target_row, target_col = car_final_row, car_final_col

    target_center_row = target_row + 1.0
    target_center_col = target_col + 1.0
    err_row = target_center_row - car_center_row
    err_col = target_center_col - car_center_col

    frame_dt_raw_ms = time.ticks_diff(time.ticks_ms(), frame_capture_ms)
    if frame_dt_raw_ms < 0:
        frame_dt_raw_ms = 0

    track_output_str = "CAR:%d,%d;VEC:%.2f,%.2f;TGT:%d,%d;DT:%d\n" % (
        car_final_row, car_final_col, err_row, err_col,
        target_tag_row, target_tag_col, frame_dt_raw_ms)
    uart_output_str = track_output_str
    if ENABLE_ABS_MEASUREMENT:
        abs_output_str = build_abs_output(
            car_center_row, car_center_col,
            car_final_row, car_final_col,
            frame_dt_raw_ms, abs_conf)
        # 2026-06-02 加: 在 CRC 之后追加 ;SQ:%d 帧号信标。
        # CRC 范围不变, 原有 CRC 校验逻辑不受影响。
        # 字段顺序: ABS → CAR → DT → CONF → CRC → SQ
        # MCU 端识别方式: 按 split(";") + 按字段名 ("CRC:" / "SQ:") 匹配, 完全兼容。
        # ⚠️ 如果 MCU 端用 split(";") + parts[N] 按索引取 CRC, 会误读到 SQ 字段,
        # 这种情况需要同步改 MCU 解析。
        abs_output_str = abs_output_str[:-1] + (";SQ:%d\n" % frame_count)
        uart_output_str = abs_output_str + track_output_str
        if abs_conf >= ABS_MEASUREMENT_MIN_CONFIDENCE:
            push_abs_diag(ABS_DIAG_NONE, abs_diag)
        else:
            push_abs_diag(ABS_DIAG_CONF_LOW, abs_diag)
    else:
        push_abs_diag(ABS_DIAG_NONE, abs_diag)
    uart.write(uart_output_str)
    if abs_sent_out is not None:
        abs_sent_out[0] = True

    current_pos = (car_final_row, car_final_col)
    if len(tracking_pos_history) > 0 and tracking_pos_history[-1] == current_pos:
        tracking_pos_history.append(current_pos)
        if len(tracking_pos_history) > 10:
            tracking_pos_history = tracking_pos_history[-10:]
    else:
        tracking_pos_history = [current_pos]

    if allow_check_reply and len(tracking_pos_history) >= 3 and pending_check_target is not None:
        expected_r, expected_c = pending_check_target
        if car_final_row == expected_r and car_final_col == expected_c:
            uart.write("$MATCH$\n")
            log_event("CHECK", "Position MATCH: (%d,%d)" % (expected_r, expected_c))
        else:
            uart.write("$MISMATCH$%d,%d\n" % (car_final_row, car_final_col))
            log_event("CHECK", "Position MISMATCH: expected(%d,%d) stable(%d,%d)" %
                      (expected_r, expected_c, car_final_row, car_final_col))
        pending_check_target = None

    return (tracking_pos_history, pending_check_target,
            last_abs_log_msg, last_abs_log_tick_ms,
            last_car_status_flags, last_car_status_tick_ms)


def read_binary_pixel(bin_img, x, y):
    """兼容二值图/灰度图的像素读取。"""
    try:
        value = bin_img.get_pixel(x, y)
        if isinstance(value, tuple):
            return value[0]
        return value
    except:
        return 0

def scan_binary_corner(bin_img, rect, corner_name):
    """
    从候选区域的某个角向内部按对角线扫描，找到该方向上最先命中的前景边界。
    这样得到的是实际轮廓角，而不是外接矩形角。
    """
    if not rect:
        return None

    x, y, w, h = rect
    if w <= 1 or h <= 1:
        return None

    max_d = (w - 1) + (h - 1)
    for d in range(max_d + 1):
        hits_x = 0
        hits_y = 0
        hit_count = 0

        start_ix = max(0, d - (h - 1))
        end_ix = min(w - 1, d)

        for ix in range(start_ix, end_ix + 1):
            iy = d - ix

            if corner_name == "tl":
                px = x + ix
                py = y + iy
            elif corner_name == "tr":
                px = x + (w - 1 - ix)
                py = y + iy
            elif corner_name == "br":
                px = x + (w - 1 - ix)
                py = y + (h - 1 - iy)
            else:  # "bl"
                px = x + ix
                py = y + (h - 1 - iy)

            if read_binary_pixel(bin_img, px, py):
                hits_x += px
                hits_y += py
                hit_count += 1

        if hit_count > 0:
            return (hits_x // hit_count, hits_y // hit_count)

    return None

def extract_quad_from_binary(bin_img, rect):
    """从二值图候选区域提取真实四边形角点，失败时回退为矩形角点。"""
    if not rect:
        return None

    fallback = rect_to_corners(rect)
    tl = scan_binary_corner(bin_img, rect, "tl")
    tr = scan_binary_corner(bin_img, rect, "tr")
    br = scan_binary_corner(bin_img, rect, "br")
    bl = scan_binary_corner(bin_img, rect, "bl")

    if tl and tr and br and bl:
        return [tl, tr, br, bl]
    return fallback

def expand_inner_quad_to_outer(inner_quad, cols_inner, rows_inner, img_w, img_h):
    """
    将内部蓝色地面的四边形外推一圈墙体，恢复成完整地图外框。
    内部区域对应 14x10，外框对应 16x12。
    """
    if not inner_quad or len(inner_quad) != 4 or cols_inner <= 0 or rows_inner <= 0:
        return None

    tl, tr, br, bl = inner_quad

    top_step = ((tr[0] - tl[0]) / cols_inner, (tr[1] - tl[1]) / cols_inner)
    bottom_step = ((br[0] - bl[0]) / cols_inner, (br[1] - bl[1]) / cols_inner)
    left_step = ((bl[0] - tl[0]) / rows_inner, (bl[1] - tl[1]) / rows_inner)
    right_step = ((br[0] - tr[0]) / rows_inner, (br[1] - tr[1]) / rows_inner)

    outer_quad = [
        (tl[0] - top_step[0] - left_step[0], tl[1] - top_step[1] - left_step[1]),
        (tr[0] + top_step[0] - right_step[0], tr[1] + top_step[1] - right_step[1]),
        (br[0] + bottom_step[0] + right_step[0], br[1] + bottom_step[1] + right_step[1]),
        (bl[0] - bottom_step[0] + left_step[0], bl[1] - bottom_step[1] + left_step[1])
    ]
    return clip_quad(outer_quad, img_w, img_h)

def classify_border_wall_vote(img, center, cell_w, cell_h):
    """
    对边框格做多点表决。
    只有当大多数采样点明显不是蓝地面时，才把该格视为墙体。
    """
    cx, cy = center
    step_x = max(2, int(cell_w * 0.22))
    step_y = max(2, int(cell_h * 0.22))
    roi_w = max(2, int(cell_w * 0.18))
    roi_h = max(2, int(cell_h * 0.18))

    ground_votes = 0
    wall_votes = 0
    sample_count = 0

    for oy in (-1, 0, 1):
        for ox in (-1, 0, 1):
            sx = int(cx + ox * step_x)
            sy = int(cy + oy * step_y)
            roi_x = max(0, min(img.width() - roi_w, sx - roi_w // 2))
            roi_y = max(0, min(img.height() - roi_h, sy - roi_h // 2))

            stats = img.get_statistics(roi=(roi_x, roi_y, roi_w, roi_h))
            l_val = stats.l_mode()
            a_val = stats.a_mode()
            b_val = stats.b_mode()

            if check_color_in_threshold(l_val, a_val, b_val, ground_threshold):
                ground_votes += 1
            else:
                wall_votes += 1
            sample_count += 1

    return wall_votes, ground_votes, sample_count

def get_center_sample_roi(img, center, cell_w, cell_h, scale=0.5):
    """复用普通格子的中心采样 ROI 规则。"""
    cx, cy = center
    roi_w = max(2, int(cell_w * scale))
    roi_h = max(2, int(cell_h * scale))
    roi_x = max(0, int(cx - roi_w // 2))
    roi_y = max(0, int(cy - roi_h // 2))
    roi_w = min(img.width() - roi_x, roi_w)
    roi_h = min(img.height() - roi_y, roi_h)
    return (roi_x, roi_y, roi_w, roi_h)

def expand_rect(rect, pad_x, pad_y, img_w, img_h):
    if not rect:
        return None
    x, y, w, h = rect
    ex = max(0, int(x - pad_x))
    ey = max(0, int(y - pad_y))
    ex2 = min(img_w, int(x + w + pad_x))
    ey2 = min(img_h, int(y + h + pad_y))
    return (ex, ey, max(0, ex2 - ex), max(0, ey2 - ey))

def rect_intersection_area(rect_a, rect_b):
    if not rect_a or not rect_b:
        return 0
    ax1, ay1, aw, ah = rect_a
    bx1, by1, bw, bh = rect_b
    ax2, ay2 = ax1 + aw, ay1 + ah
    bx2, by2 = bx1 + bw, by1 + bh
    ix1 = max(ax1, bx1)
    iy1 = max(ay1, by1)
    ix2 = min(ax2, bx2)
    iy2 = min(ay2, by2)
    if ix2 <= ix1 or iy2 <= iy1:
        return 0
    return (ix2 - ix1) * (iy2 - iy1)

def diagnose_car_neighbor_cell(img, center, cell_w, cell_h, cell_char, direction_name,
                               car_cell_center, car_blob_rect, car_blob_center):
    """
    复用普通格子的中心采样规则，给 @ 周围 3x3 受车影响区提供解释性诊断。
    """
    roi = get_center_sample_roi(img, center, cell_w, cell_h, scale=0.5)
    roi_x, roi_y, roi_w, roi_h = roi

    stats = img.get_statistics(roi=roi)
    l_val = stats.l_mode()
    a_val = stats.a_mode()
    b_val = stats.b_mode()
    is_ground = check_color_in_threshold(l_val, a_val, b_val, ground_threshold)

    overlap_area = rect_intersection_area(roi, car_blob_rect)
    expand_pad_x = max(2, int(cell_w * CAR_DIAG_EXPAND_RATIO))
    expand_pad_y = max(2, int(cell_h * CAR_DIAG_EXPAND_RATIO))
    expanded_car_rect = expand_rect(car_blob_rect, expand_pad_x, expand_pad_y, img.width(), img.height())
    near_overlap_area = rect_intersection_area(roi, expanded_car_rect)

    offset_x = 0.0
    offset_y = 0.0
    direction_bias = False
    if car_blob_center and car_cell_center:
        offset_x = (car_blob_center[0] - car_cell_center[0]) / max(1.0, cell_w)
        offset_y = (car_blob_center[1] - car_cell_center[1]) / max(1.0, cell_h)
        if direction_name == "RIGHT" and offset_x > CAR_DIAG_OFFSET_RATIO:
            direction_bias = True
        elif direction_name == "LEFT" and offset_x < -CAR_DIAG_OFFSET_RATIO:
            direction_bias = True
        elif direction_name == "DOWN" and offset_y > CAR_DIAG_OFFSET_RATIO:
            direction_bias = True
        elif direction_name == "UP" and offset_y < -CAR_DIAG_OFFSET_RATIO:
            direction_bias = True

    if cell_char == '#':
        if overlap_area > 0:
            reason = "更像车体遮挡"
        elif near_overlap_area > 0 and direction_bias:
            reason = "更像车体边缘+网格中心偏移"
        elif near_overlap_area > 0:
            reason = "更像车体边缘或阴影"
        elif direction_bias:
            reason = "更像网格中心偏移"
        else:
            reason = "更像阴影/非蓝背景"
    elif cell_char == '-':
        if overlap_area > 0 or near_overlap_area > 0:
            reason = "虽靠近车体但中心采样仍判蓝地面"
        else:
            reason = "中心采样命中蓝地面"
    else:
        reason = "该格已被高优先级目标占据"

    return {
        "roi": roi,
        "lab": (l_val, a_val, b_val),
        "is_ground": is_ground,
        "overlap_area": overlap_area,
        "near_overlap_area": near_overlap_area,
        "offset_x": offset_x,
        "offset_y": offset_y,
        "direction_bias": direction_bias,
        "reason": reason
    }

def should_rescue_car_influence_cell(info, is_border, zone_type):
    """
    统一版：保护 @ 周围 3x3 受车影响区。
    十字方向较强保护，对角方向更严格，边框格保持保守。
    """
    if is_border:
        return False
    if not info:
        return False

    if zone_type == "cross":
        if info["overlap_area"] > 0:
            return True
        if info["near_overlap_area"] > 0 and info["direction_bias"]:
            return True
        if info["is_ground"]:
            return True
        return False

    if zone_type == "diag":
        # 对角格不直接沿用方向偏置，要求更强的“靠近车体”证据。
        if info["overlap_area"] > 0 and info["near_overlap_area"] > 0:
            return True
        if info["is_ground"] and info["near_overlap_area"] > 0:
            return True
        return False

    return False

def find_map_corners(img):
    """
    寻找地图的最大边框，并返回四个角点坐标
    综合使用“灰度边框检测”和“蓝色地面内推”，互相校验并取可信结果。
    返回: (corners, debug_info)
    corners: [(x1,y1), (x2,y2), (x3,y3), (x4,y4)] (左上, 右上, 右下, 左下)
    """
    gray_rect = None
    gray_quad = None
    blue_rect = None
    blue_quad = None
    blue_inner_quad = None
    decision_source = "none"

    # ==========================================================
    # 方案 1：灰度边框检测 (作为基准和干扰过滤器)
    # ==========================================================
    img_gray = img.copy()
    img_gray = img_gray.to_grayscale(True)
    THRESHOLD = [(65, 255)]
    img_gray.binary(THRESHOLD)
    img_gray.close(2)
    #img_gray.erode(1)
    gray_blobs = img_gray.find_blobs([(255, 255)], pixels_threshold=2000, area_threshold=2000, merge=True)
    if gray_blobs:
        max_gray_blob = max(gray_blobs, key=lambda b: b.rect()[2] * b.rect()[3])
        gray_rect = max_gray_blob.rect()
        gray_quad = clip_quad(extract_quad_from_binary(img_gray, gray_rect), img.width(), img.height())

    # ==========================================================
    # 方案 2：蓝色地面内推法 (鲁棒性高，并基于“灰墙包裹”进行严苛过滤)
    # ==========================================================
    blue_blobs = img.find_blobs([ground_threshold], pixels_threshold=500, area_threshold=500, merge=True)
    if blue_blobs:
        valid_blue_blobs = []

        # 预先生成灰墙二值化图的统计信息，用于后续的“包裹校验”
        # 获取整图的灰墙统计特征（作为墙体颜色的基准）
        wall_threshold = (100, 255) # 原有灰墙二值化亮度阈值

        for b in blue_blobs:
            bx, by, bw, bh = b.rect()

            # 条件 A：长宽比必须接近内部地图理论比例 (14:10 = 1.4)
            # 允许一定误差，避免把漏斗（倒三角）或者长条干扰算进来
            ratio = bw / bh if bh > 0 else 0
            if ratio < 0.8 or ratio > 2.0:
                continue

            # 条件 B：“灰墙包裹校验”
            # 既然它是地图的蓝色地面，它的外围（上下左右边缘之外）必定存在灰墙
            # 我们向外探测一圈 (扩展 10~15 像素)，检查外围的亮度分布是否符合灰墙特征
            pad = 10

            # 构造四个方向的外围探测 ROI
            top_roi = (max(0, bx), max(0, by - pad), min(img.width()-bx, bw), pad)
            bottom_roi = (max(0, bx), min(img.height()-pad, by + bh), min(img.width()-bx, bw), pad)
            left_roi = (max(0, bx - pad), max(0, by), pad, min(img.height()-by, bh))
            right_roi = (min(img.width()-pad, bx + bw), max(0, by), pad, min(img.height()-by, bh))

            valid_edges = 0

            # 辅助函数：检查 ROI 内是否有足够的灰墙（亮度 > 70 的像素占比）
            def check_wall_in_roi(roi):
                # 获取该区域的亮度统计信息
                stats = img.get_statistics(roi=roi)
                # l_mean() 表示该边缘区域的平均亮度
                # 如果是灰墙，平均亮度应该明显大于背景或暗色漏斗
                return stats.l_mean() > 50  # 放宽一点阈值以适应光照变化

            if check_wall_in_roi(top_roi): valid_edges += 1
            if check_wall_in_roi(bottom_roi): valid_edges += 1
            if check_wall_in_roi(left_roi): valid_edges += 1
            if check_wall_in_roi(right_roi): valid_edges += 1

            # 只要有至少 3 个方向被灰墙包裹，就认为是真正的地图中心地面
            if valid_edges >= 3:
                valid_blue_blobs.append(b)

        # 如果没有找到完美包裹的，且存在灰度大框，使用大框进行后备过滤
        if not valid_blue_blobs and gray_rect:
            gx, gy, gw, gh = gray_rect
            for b in blue_blobs:
                if gx <= b.cx() <= gx + gw and gy <= b.cy() <= gy + gh:
                    valid_blue_blobs.append(b)

        # 兜底：如果还是没有，只能取最大的（风险最高，但必须有个结果）
        if not valid_blue_blobs and blue_blobs:
             valid_blue_blobs.append(max(blue_blobs, key=lambda b: b.pixels()))

        if valid_blue_blobs:
            # 获取所有有效蓝色区域的最大外接矩形
            x_min = min([b.x() for b in valid_blue_blobs])
            y_min = min([b.y() for b in valid_blue_blobs])
            x_max = max([b.x() + b.w() for b in valid_blue_blobs])
            y_max = max([b.y() + b.h() for b in valid_blue_blobs])

            inner_w = x_max - x_min
            inner_h = y_max - y_min

            cols_inner = RawGrid_cols - 2
            rows_inner = RawGrid_rows - 2

            if inner_w > 50 and inner_h > 50:
                cell_w = inner_w / cols_inner
                cell_h = inner_h / rows_inner

                out_x = int(x_min - cell_w)
                out_y = int(y_min - cell_h)
                out_w = int(inner_w + 2 * cell_w)
                out_h = int(inner_h + 2 * cell_h)

                blue_rect = (out_x, out_y, out_w, out_h)

                img_blue = img.copy()
                img_blue.binary([ground_threshold])
                img_blue.close(1)
                inner_rect = (x_min, y_min, inner_w, inner_h)
                inner_quad = extract_quad_from_binary(img_blue, inner_rect)
                blue_inner_quad = clip_quad(inner_quad, img.width(), img.height())
                blue_quad = expand_inner_quad_to_outer(
                    blue_inner_quad,
                    cols_inner,
                    rows_inner,
                    img.width(),
                    img.height()
                )

    # ==========================================================
    # 方案仲裁与融合
    # ==========================================================
    final_quad = None
    final_rect = None
    TARGET_RATIO = RawGrid_cols / RawGrid_rows  # 16/12 = 1.333

    # 真实四边形优先，缺失时退回原矩形四角。
    if not gray_quad and gray_rect:
        gray_quad = rect_to_corners(gray_rect)
    if not blue_quad and blue_rect:
        blue_quad = rect_to_corners(blue_rect)

    if gray_quad and blue_quad:
        gray_box = quad_bounds(gray_quad)
        blue_box = quad_bounds(blue_quad)
        gx, gy, gw, gh = gray_box
        bx, by, bw, bh = blue_box

        g_ratio = quad_ratio(gray_quad)
        b_ratio = quad_ratio(blue_quad)
        g_diff = abs(g_ratio - TARGET_RATIO)
        b_diff = abs(b_ratio - TARGET_RATIO)

        # 检查两者差异是否在合理范围内 (位置和尺寸相差不超过 15%)
        dx = abs(gx - bx)
        dy = abs(gy - by)
        dw = abs(gw - bw)
        dh = abs(gh - bh)

        is_similar = (dx < img.width()*0.15) and (dy < img.height()*0.15) and (dw < img.width()*0.15) and (dh < img.height()*0.15)

        if is_similar:
            # 两者相近时做角点级融合，保留透视形变信息。
            final_quad = average_quads(gray_quad, blue_quad)
            decision_source = "fused_quad"
        else:
            # 差异较大时，谁更接近理论比例就选谁。
            if g_diff < b_diff:
                final_quad = gray_quad
                decision_source = "gray_quad"
            else:
                final_quad = blue_quad
                decision_source = "blue_quad"

    elif gray_quad:
        final_quad = gray_quad
        decision_source = "gray_quad"
    elif blue_quad:
        final_quad = blue_quad
        decision_source = "blue_quad"

    if final_quad:
        final_quad = clip_quad(final_quad, img.width(), img.height())
        final_rect = quad_bounds(final_quad)

    debug_info = {
        "gray_rect": gray_rect,
        "gray_quad": gray_quad,
        "blue_rect": blue_rect,
        "blue_inner_quad": blue_inner_quad,
        "blue_quad": blue_quad,
        "final_rect": final_rect,
        "final_quad": final_quad,
        "source": decision_source
    }

    # ==========================================================
    # 转换为角点输出
    # ==========================================================
    if final_quad:
        return (final_quad, debug_info)

    return ([], debug_info)

def draw_grid(img, corners, rows=RawGrid_rows, cols=RawGrid_cols):
    """
    在图像上绘制网格线 (仅用于显示，不影响识别)
    """
    if not corners or len(corners) != 4:
        return

    # 提取四个角点
    x1, y1 = corners[0] # TL
    x2, y2 = corners[1] # TR
    x3, y3 = corners[2] # BR
    x4, y4 = corners[3] # BL

    def transform(u, v):
        # 双线性插值
        top_x = x1 + (x2 - x1) * u
        top_y = y1 + (y2 - y1) * u
        bottom_x = x4 + (x3 - x4) * u
        bottom_y = y4 + (y3 - y4) * u

        mapped_x = top_x + (bottom_x - top_x) * v
        mapped_y = top_y + (bottom_y - top_y) * v
        return int(mapped_x), int(mapped_y)

    dx = x2 - x1
    dy = y2 - y1
    len_h = math.sqrt(dx * dx + dy * dy)
    vdx = x4 - x1
    vdy = y4 - y1
    len_v = math.sqrt(vdx * vdx + vdy * vdy)
    if len_h < 1 or len_v < 1:
        return
    hx = dx / len_h
    hy = dy / len_h
    vx = vdx / len_v
    vy = vdy / len_v
    cell_w = len_h / cols
    cell_h = len_v / rows
    offset = int(min(cell_w, cell_h) * 0.4)
    if offset < 6:
        offset = 6

    # 画横线
    for i in range(rows + 1):
        v = i / rows
        p1 = transform(0, v)
        p2 = transform(1, v)
        img.draw_line(p1[0], p1[1], p2[0], p2[1], color=(255, 255, 255), thickness=1)

    # 画竖线
    for j in range(cols + 1):
        u = j / cols
        p1 = transform(u, 0)
        p2 = transform(u, 1)
        img.draw_line(p1[0], p1[1], p2[0], p2[1], color=(255, 255, 255), thickness=1)

    for r in range(rows):
        v = (r + 0.5) / rows
        p = transform(0, v)
        lx = int(p[0] - hx * offset)
        ly = int(p[1] - hy * offset)
        img.draw_string(lx, ly, str((r+1) % 10), color=(255, 255, 255))

    for c in range(cols):
        u = (c + 0.5) / cols
        p = transform(u, 1)
        lx = int(p[0] + vx * offset)
        ly = int(p[1] + vy * offset)
        img.draw_string(lx, ly, str((c+1) % 10), color=(255, 255, 255))

# ==========================================================
# 主程序
# ==========================================================
if __name__ == "__main__":
    clock = time.clock()

    # 状态机变量
    STATE_FIND_MAP = 0
    STATE_TRACKING = 1
    FIND_MAP_MODE_NORMAL = 0
    FIND_MAP_MODE_STARTZONE = 1

    current_state = STATE_FIND_MAP
    find_map_mode = FIND_MAP_MODE_NORMAL

    # 状态数据
    map_history = []
    stable_map = ""
    map_corners = None
    map_inner_corners = None
    map_gray_corners = None
    map_blue_outer_corners = None
    rx_buf = ""
    pending_check_target = None
    active_track_target = None
    tracking_pos_history = []
    last_car_neighbor_diag = ""
    last_abs_log_msg = ""
    last_abs_log_tick_ms = 0
    last_car_status_flags = -1
    last_car_status_tick_ms = 0
    car_status_diag = create_car_status_diag()
    abs_diag = create_abs_diag()
    abs_was_flowing = False
    abs_break_frame = 0
    abs_break_reason = 0

    # 真实地图专用稳定缓存
    best_map = ""
    best_map_score = 0
    current_map_score = 0

    # NOMAP 专用稳定计分，避免与真实地图共用一套分数/缓存
    nomap_current_score = 0
    nomap_best_score = 0
    nomap_ready = False
    committed_result_kind = ""  # "", "map", "nomap"
    committed_map_payload = ""

    # 角点缓存（仿 E:/takephotos.py 的独立配置文件机制）：
    # 首次自动检测成功且通过边框校验后，把角点写入 MAP_CORNERS_CACHE_FILE；
    # 当自动检测持续失败达到阈值时，回退使用缓存角点继续完成第一阶段地图识别。
    cached_corners_fallback = load_map_corners_from_file()
    first_auto_corners_saved = False
    auto_detect_fail_streak = 0
    using_fallback_corners = False
    # 粘性锁定：一旦缓存角点被证实可用（border_valid 或 NOMAP），即锁定到缓存角点，
    # 后续帧直接复用缓存值并跳过 find_map_corners（符合“环境物理固定”的先验，避免重复无效尝试）；
    # 只有收到 $REMAP$ 时才解锁。
    corners_locked = False

    frame_count = 0
    while True:
        try:
            clock.tick()
            img = sensor.snapshot()#.lens_corr(strength = 1.3) # 获取当前图像
            frame_capture_ms = time.ticks_ms()
            frame_count += 1

            # ==========================================================
            # 统一处理 UART 接收缓冲区
            # ==========================================================
            if uart.any():
                data = uart.read()
                rx_buf = append_uart_rx_buffer(rx_buf, data)

            uart_lines = []
            while True:
                uart_line, rx_buf = pop_uart_line(rx_buf)
                if uart_line is None:
                    break
                if uart_line:
                    uart_lines.append(uart_line)

            for cmd in uart_lines:
                if cmd == "MODE:STARTZONE":
                    find_map_mode = FIND_MAP_MODE_STARTZONE
                    log_event("MODE", "Find-map mode -> STARTZONE")
                    uart.write("MODE_ACK:STARTZONE\n")
                elif cmd == "MODE:NORMAL_FINDMAP":
                    find_map_mode = FIND_MAP_MODE_NORMAL
                    corners_locked = False
                    auto_detect_fail_streak = 0
                    log_event("MODE", "Find-map mode -> NORMAL_FINDMAP")
                    uart.write("MODE_ACK:NORMAL_FINDMAP\n")
                elif cmd.startswith("MODE:"):
                    log_event("WARN", "Unknown MODE command: %s" % cmd)

            if current_state == STATE_FIND_MAP:
                # 接收并处理强制重置寻图指令
                if "$REMAP$" in uart_lines:
                    map_corners = None
                    map_inner_corners = None
                    map_gray_corners = None
                    map_blue_outer_corners = None
                    map_history = []
                    best_map = ""
                    best_map_score = 0
                    current_map_score = 0
                    nomap_current_score = 0
                    nomap_best_score = 0
                    nomap_ready = False
                    committed_result_kind = ""
                    committed_map_payload = ""
                    last_car_neighbor_diag = ""
                    pending_check_target = None
                    active_track_target = None
                    tracking_pos_history = []
                    last_abs_log_msg = ""
                    last_abs_log_tick_ms = 0
                    last_car_status_flags = -1
                    last_car_status_tick_ms = 0
                    last_car_px = None
                    last_car_valid = False
                    kalman_initialized = False
                    car_status_diag = create_car_status_diag()
                    abs_diag = create_abs_diag()
                    abs_was_flowing = False
                    abs_break_frame = 0
                    abs_break_reason = 0
                    uart.write("CSTAT:0;NF:0;ST:0;SE:0\n")
                    uart.write("ADIAG:0;NF:0;ST:0;SE:0\n")
                    # 解除粘性锁定并重置回退计数（保留缓存文件）
                    corners_locked = False
                    auto_detect_fail_streak = 0
                    using_fallback_corners = False
                    uart.write("$REMAP_ACK$\n")
                    log_event("RESET", "REMAP requested by MCU. Resetting Find Map Mode.")
                    continue

                # 解析 MCU 的地图请求和确认指令
                req_map = ("REQ:MAP" in uart_lines)

                if "ACK:NOMAP" in uart_lines:
                    log_event("STATE", "MCU acknowledged NOMAP. Staying in Find Map Mode.")

                if "OK:MAP" in uart_lines:
                    if committed_result_kind == "map" and committed_map_payload != "":
                        current_state = STATE_TRACKING
                        req_map = False
                        last_car_px = None
                        last_car_valid = False
                        kalman_initialized = False
                        tracking_pos_history = []
                        abs_was_flowing = False
                        abs_break_frame = 0
                        abs_break_reason = 0
                        sensor.set_auto_exposure(False, exposure_us=900)
                        # 2026-06-02 补: exposure 切换后立即取下一帧,色块全丢 → ABS 缺失。
                        # skip 100ms 让 sensor 用新 exposure 重新出 1~2 帧再继续。
                        sensor.skip_frames(time=100)
                        log_event("STATE", "Map confirmed by MCU via OK:MAP. Switching to Tracking Mode.")
                    else:
                        log_event("WARN", "Received OK:MAP without committed map. Ignored.")

                # 防止缓冲区堆积导致溢出或处理变慢
                if len(rx_buf) > 512:
                    last_newline = rx_buf.rfind("\n")
                    if last_newline != -1:
                        rx_buf = rx_buf[last_newline+1:]
                    else:
                        rx_buf = rx_buf[-128:]

                # 1. 寻找地图边框
                using_fallback_corners = False
                force_cached_corners_in_find_map = (
                    find_map_mode == FIND_MAP_MODE_STARTZONE and
                    cached_corners_fallback is not None
                )

                if force_cached_corners_in_find_map:
                    # 发车区模式严禁参与自动角点。
                    # 原因：发车区内根本没有可靠角点，若自动检测误命中，ABS 起点会被严重带偏。
                    corners = list(cached_corners_fallback)
                    corners_debug = {
                        "gray_rect": None,
                        "gray_quad": None,
                        "blue_rect": None,
                        "blue_inner_quad": None,
                        "blue_quad": None,
                        "final_rect": quad_bounds(corners),
                        "final_quad": corners,
                        "source": "cached_forced_findmap"
                    }
                    using_fallback_corners = True
                elif corners_locked and cached_corners_fallback is not None:
                    # 粘性锁定态：完全跳过自动检测，直接复用缓存角点
                    # （先验：环境物理固定 → 反复跑 find_map_corners 无意义且耗 CPU）
                    corners = list(cached_corners_fallback)
                    corners_debug = {
                        "gray_rect": None,
                        "gray_quad": None,
                        "blue_rect": None,
                        "blue_inner_quad": None,
                        "blue_quad": None,
                        "final_rect": quad_bounds(corners),
                        "final_quad": corners,
                        "source": "cached_locked"
                    }
                    using_fallback_corners = True
                else:
                    # 正常流程：自动检测
                    corners, corners_debug = find_map_corners(img)

                    # 方案A：此处仅处理“角点完全缺失”的情况并累加失败计数；
                    # “自动检测返回了角点但后续 border 校验失败”的情况，由 border 失败分支单独累加。
                    if not (corners and len(corners) == 4):
                        auto_detect_fail_streak += 1
                        corners = None

                    # 达到阈值且存在缓存时，强制使用缓存角点替换本帧的识别输入。
                    if (cached_corners_fallback is not None and
                            auto_detect_fail_streak >= MAP_CORNERS_FALLBACK_THRESHOLD):
                        corners = list(cached_corners_fallback)
                        corners_debug = {
                            "gray_rect": None,
                            "gray_quad": None,
                            "blue_rect": None,
                            "blue_inner_quad": None,
                            "blue_quad": None,
                            "final_rect": quad_bounds(corners),
                            "final_quad": corners,
                            "source": "cached_fallback"
                        }
                        using_fallback_corners = True
                        if auto_detect_fail_streak == MAP_CORNERS_FALLBACK_THRESHOLD:
                            log_event("CORNERS",
                                      "Auto detection failed %d frames; fall back to cached corners %s"
                                      % (auto_detect_fail_streak, str(corners)))

                if corners:
                    map_corners = corners # 保存边框供后续使用
                    map_gray_corners = corners_debug.get("gray_quad")
                    map_inner_corners = corners_debug.get("blue_inner_quad")
                    map_blue_outer_corners = corners_debug.get("blue_quad")

                    # --- 全局检测色块 (TNT, Box, Dest) ---
                    detected_blobs = []

                    # 1. 确定搜索区域
                    xs = [c[0] for c in corners]
                    ys = [c[1] for c in corners]
                    x_min, x_max = min(xs), max(xs)
                    y_min, y_max = min(ys), max(ys)

                    # 边界保护
                    x_min = max(0, int(x_min))
                    y_min = max(0, int(y_min))
                    w = int(x_max - x_min)
                    h = int(y_max - y_min)

                    search_roi = (x_min, y_min, w, h)

                    # 2. 查找普通色块 (不再包含 CAR_THRESHOLD)
                    blobs = img.find_blobs([RED_THRESHOLD, YELLOW_THRESHOLD, LA_PINK_THRESHOLD],
                                        roi=search_roi, pixels_threshold=20, area_threshold=20, merge=False)

                    # 3. 过滤普通色块
                    for blob in blobs:
                        min_p, min_a, max_p, max_a = THRESHOLDS_CONFIG.get(blob.code(), (30, 30, 200, 200))
                        if blob.pixels() < min_p or blob.area() < min_a or blob.pixels() > max_p or blob.area() > max_a:
                            continue
                        detected_blobs.append(blob)

                    # --- 单独查找小车色块 (双色距离组合) ---
                    best_car_blob, green_blobs, blue_blobs, _ = find_car_blob_in_roi(
                        img, search_roi, 1.5, "find_map")
                    if best_car_blob:
                        detected_blobs.append(best_car_blob)

                    # 4. 计算网格中心并识别
                    centers = find_grid_centers(map_corners)
                    if centers:
                        cols_count = RawGrid_cols
                        rows_count = RawGrid_rows
                        car_raw_r = -1
                        car_raw_c = -1

                        # 预估网格大小
                        est_cell_w = w / cols_count
                        est_cell_h = h / rows_count

                        # 初始化网格
                        grid_map = [None] * (cols_count * rows_count)
                        # 记录映射到该格子的 blob 到中心点的距离平方，用于冲突处理
                        grid_dist = [float('inf')] * (cols_count * rows_count)
                        car_blob_rect = None
                        car_blob_center = None

                        # 第一步：高对比度色块优先（色块找格子 + 大色块多格映射）
                        for blob in detected_blobs:
                            blob_cx, blob_cy = blob.cx(), blob.cy()
                            blob_w, blob_h = blob.w(), blob.h()
                            code = getattr(blob, 'code_value', blob.code())

                            # 业务约束：小车永远是唯一单体目标，绝不允许按大色块多格写入。
                            if code == 8:
                                min_dist_sq = float('inf')
                                best_idx = -1

                                car_center = point_to_center_grid_coords(blob_cx, blob_cy, map_corners)
                                if car_center:
                                    car_center_row, car_center_col = car_center
                                    car_r, car_c = center_coords_to_grid_index(car_center_row, car_center_col)
                                    best_idx = car_r * cols_count + car_c
                                    cx, cy = centers[best_idx]
                                    min_dist_sq = (blob_cx - cx)**2 + (blob_cy - cy)**2
                                else:
                                    for idx, (cx, cy) in enumerate(centers):
                                        dist_sq = (blob_cx - cx)**2 + (blob_cy - cy)**2
                                        if dist_sq < min_dist_sq:
                                            min_dist_sq = dist_sq
                                            best_idx = idx

                                if best_idx != -1 and min_dist_sq < grid_dist[best_idx]:
                                    grid_map[best_idx] = '@'
                                    grid_dist[best_idx] = min_dist_sq
                                    car_raw_r = best_idx // cols_count
                                    car_raw_c = best_idx % cols_count
                                    car_blob_rect = blob.rect()
                                    car_blob_center = (blob_cx, blob_cy)
                                continue

                            # 估算该色块应该占据几个格子 (至少1个)
                            # 如果色块宽度/高度超过了预估格子的1.5倍，说明它是连续色块
                            span_cols = max(1, round(blob_w / est_cell_w))
                            span_rows = max(1, round(blob_h / est_cell_h))

                            # 如果是单体色块 (span_cols==1 且 span_rows==1)
                            if span_cols == 1 and span_rows == 1:
                                # 寻找距离该 blob 最近的网格中心点
                                min_dist_sq = float('inf')
                                best_idx = -1

                                for idx, (cx, cy) in enumerate(centers):
                                    dist_sq = (blob_cx - cx)**2 + (blob_cy - cy)**2
                                    if dist_sq < min_dist_sq:
                                        min_dist_sq = dist_sq
                                        best_idx = idx

                                if best_idx != -1:
                                    # 冲突处理：如果该格子已经被其他更近的 blob 占据，则不覆盖
                                    if min_dist_sq < grid_dist[best_idx]:
                                        char = '#'
                                        if code == 1: char = '*'
                                        elif code == 2: char = '$'
                                        elif code == 4: char = '.'
                                        elif code == 8: char = '@'

                                        grid_map[best_idx] = char
                                        grid_dist[best_idx] = min_dist_sq

                                        if char == '@':
                                            car_raw_r = best_idx // cols_count
                                            car_raw_c = best_idx % cols_count
                                            car_blob_rect = blob.rect()
                                            car_blob_center = (blob_cx, blob_cy)
                            else:
                                # 对于连续大色块，遍历所有网格中心点
                                # 如果中心点落在这个大色块的包围盒内（或者距离足够近），就将其标记
                                for idx, (cx, cy) in enumerate(centers):
                                    # 判断中心点是否在 blob 的矩形范围内 (适当放宽容差)
                                    bx, by, bw, bh = blob.rect()
                                    if (bx - est_cell_w*0.3 <= cx <= bx + bw + est_cell_w*0.3) and \
                                       (by - est_cell_h*0.3 <= cy <= by + bh + est_cell_h*0.3):

                                        # 检查该格子中心点的实际颜色是否符合该色块的阈值，防止把包围盒内的虚空也算进去
                                        safe_w, safe_h = max(2, int(est_cell_w * 0.4)), max(2, int(est_cell_h * 0.4))
                                        safe_x = max(0, min(img.width() - safe_w, int(cx - safe_w // 2)))
                                        safe_y = max(0, min(img.height() - safe_h, int(cy - safe_h // 2)))

                                        veto_roi = (safe_x, safe_y, safe_w, safe_h)
                                        center_stats = img.get_statistics(roi=veto_roi)
                                        l, a, b = center_stats.l_mode(), center_stats.a_mode(), center_stats.b_mode()

                                        # 根据 blob code 获取对应阈值进行二次确认
                                        target_threshold = None
                                        if blob.code() == 1: target_threshold = RED_THRESHOLD
                                        elif blob.code() == 2: target_threshold = YELLOW_THRESHOLD
                                        elif blob.code() == 4: target_threshold = LA_PINK_THRESHOLD
                                        elif blob.code() == 8: target_threshold = CAR_THRESHOLD

                                        if target_threshold and check_color_in_threshold(l, a, b, target_threshold):
                                            # 计算距离用于冲突处理
                                            dist_sq = (blob_cx - cx)**2 + (blob_cy - cy)**2
                                            if dist_sq < grid_dist[idx]:
                                                char = '#'
                                                if code == 1: char = '*'
                                                elif code == 2: char = '$'
                                                elif code == 4: char = '.'
                                                elif code == 8: char = '@'

                                                grid_map[idx] = char
                                                grid_dist[idx] = dist_sq

                                                if char == '@':
                                                    car_raw_r = idx // cols_count
                                                    car_raw_c = idx % cols_count
                                                    car_blob_rect = blob.rect()
                                                    car_blob_center = (blob_cx, blob_cy)

                        # 第二步：排除法识别背景和墙体
                        for idx, (cx, cy) in enumerate(centers):
                            if grid_map[idx] is None:
                                # 对未锚定的格子进行中心区域颜色采样
                                safe_w = int(est_cell_w * 0.5)
                                safe_h = int(est_cell_h * 0.5)
                                # 保证最小采样区域
                                safe_w = max(safe_w, 2)
                                safe_h = max(safe_h, 2)

                                safe_x = max(0, int(cx - safe_w // 2))
                                safe_y = max(0, int(cy - safe_h // 2))
                                safe_w = min(img.width() - safe_x, safe_w)
                                safe_h = min(img.height() - safe_y, safe_h)

                                if safe_w > 0 and safe_h > 0:
                                    veto_roi = (safe_x, safe_y, safe_w, safe_h)
                                    center_stats = img.get_statistics(roi=veto_roi)
                                    cl, ca, cb = center_stats.l_mode(), center_stats.a_mode(), center_stats.b_mode()

                                    # 判断是否是纯蓝色背景
                                    if check_color_in_threshold(cl, ca, cb, ground_threshold):
                                        grid_map[idx] = '-'
                                    else:
                                        # 不是高对比度色块，不是纯蓝色背景，则是墙体
                                        grid_map[idx] = '#'
                                else:
                                    # 异常情况，兜底为墙体
                                    grid_map[idx] = '#'

                        rescued_car_neighbors = []
                        if car_raw_r >= 0 and car_raw_c >= 0 and car_blob_rect:
                            car_idx = car_raw_r * cols_count + car_raw_c
                            car_center = centers[car_idx]
                            car_neighbor_specs = [
                                (-1, -1, "UP_LEFT", "diag"),
                                (-1, 0, "UP", "cross"),
                                (-1, 1, "UP_RIGHT", "diag"),
                                (0, -1, "LEFT", "cross"),
                                (0, 1, "RIGHT", "cross"),
                                (1, -1, "DOWN_LEFT", "diag"),
                                (1, 0, "DOWN", "cross"),
                                (1, 1, "DOWN_RIGHT", "diag"),
                            ]

                            for dr, dc, direction_name, zone_type in car_neighbor_specs:
                                nr = car_raw_r + dr
                                nc = car_raw_c + dc
                                if not (0 <= nr < rows_count and 0 <= nc < cols_count):
                                    continue

                                nidx = nr * cols_count + nc
                                if grid_map[nidx] != '#':
                                    continue

                                is_border = (nr == 0 or nr == rows_count - 1 or nc == 0 or nc == cols_count - 1)
                                info = diagnose_car_neighbor_cell(
                                    img, centers[nidx], est_cell_w, est_cell_h, grid_map[nidx], direction_name,
                                    car_center, car_blob_rect, car_blob_center
                                )
                                if should_rescue_car_influence_cell(info, is_border, zone_type):
                                    grid_map[nidx] = '-'
                                    rescued_car_neighbors.append((direction_name, nr, nc, zone_type, info["reason"]))

                        if ENABLE_DEBUG_DIAG and DEBUG_CAR_NEIGHBOR_DIAG and car_raw_r >= 0 and car_raw_c >= 0:
                            car_idx = car_raw_r * cols_count + car_raw_c
                            car_center = centers[car_idx]
                            car_roi = get_center_sample_roi(img, car_center, est_cell_w, est_cell_h, scale=0.5)
                            img.draw_rectangle(car_roi[0], car_roi[1], car_roi[2], car_roi[3],
                                               color=(255, 0, 0), thickness=2)
                            img.draw_cross(car_center[0], car_center[1], color=(255, 0, 0), size=6, thickness=1)
                            if car_blob_rect:
                                img.draw_rectangle(car_blob_rect[0], car_blob_rect[1], car_blob_rect[2], car_blob_rect[3],
                                                   color=(255, 255, 0), thickness=2)

                            neighbor_specs = [
                                (-1, -1, "UP_LEFT", "UL", "diag", (180, 255, 255)),
                                (-1, 0, "UP", "U", "cross", (255, 255, 255)),
                                (-1, 1, "UP_RIGHT", "UR", "diag", (180, 255, 255)),
                                (0, -1, "LEFT", "L", "cross", (255, 255, 255)),
                                (0, 1, "RIGHT", "R", "cross", (255, 255, 255)),
                                (1, -1, "DOWN_LEFT", "DL", "diag", (180, 255, 255)),
                                (1, 0, "DOWN", "D", "cross", (255, 255, 255)),
                                (1, 1, "DOWN_RIGHT", "DR", "diag", (180, 255, 255)),
                            ]
                            diag_lines = []
                            diag_lines.append("Car 3x3 diag: @=(%d,%d) center=(%d,%d) blob_center=%s blob_rect=%s" %
                                              (car_raw_r, car_raw_c, car_center[0], car_center[1],
                                               str(car_blob_center), str(car_blob_rect)))
                            if rescued_car_neighbors:
                                diag_lines.append("  rescued=%s" % str(rescued_car_neighbors))
                            for dr, dc, direction_name, tag, zone_type, draw_color in neighbor_specs:
                                nr = car_raw_r + dr
                                nc = car_raw_c + dc
                                if 0 <= nr < rows_count and 0 <= nc < cols_count:
                                    nidx = nr * cols_count + nc
                                    rescue_flag = False
                                    for item in rescued_car_neighbors:
                                        if item[1] == nr and item[2] == nc:
                                            rescue_flag = True
                                            break
                                    info = diagnose_car_neighbor_cell(
                                        img, centers[nidx], est_cell_w, est_cell_h, grid_map[nidx], direction_name,
                                        car_center, car_blob_rect, car_blob_center
                                    )
                                    roi = info["roi"]
                                    img.draw_rectangle(roi[0], roi[1], roi[2], roi[3],
                                                       color=draw_color, thickness=2)
                                    label_y = roi[1] - 10 if roi[1] >= 10 else roi[1] + roi[3] + 2
                                    img.draw_string(roi[0], label_y, "%s:%s" % (tag, grid_map[nidx]),
                                                    color=draw_color)
                                    lab = info["lab"]
                                    diag_lines.append(
                                        "  %s[%s] (%d,%d) -> %s | reason=%s | ROI=%s | LAB=(%d,%d,%d) | ground=%s | overlap=%d | near=%d | offset=(%.2f,%.2f) | bias=%s | rescue=%s" %
                                        (direction_name, zone_type, nr, nc, grid_map[nidx], info["reason"], str(roi),
                                         lab[0], lab[1], lab[2], str(info["is_ground"]),
                                         info["overlap_area"], info["near_overlap_area"],
                                         info["offset_x"], info["offset_y"], str(info["direction_bias"]),
                                         str(rescue_flag))
                                    )
                                else:
                                    diag_lines.append("  %s -> OOB" % direction_name)

                            diag_text = "\n".join(diag_lines)
                            if diag_text != last_car_neighbor_diag:
                                log_block("CAR-DIAG", "Car Neighbor Diagnosis", diag_text)
                                last_car_neighbor_diag = diag_text

                        # 缓存角点路径：外圈保底填充
                        # 缓存角点已是被信任的地图边界，若仍让外圈像素分类 (反光/压边/阴影等) 否决整帧，
                        # 将陷入“角点明明对、border 却年年失败”的死循环。此处对外圈非 '#' 非 '@'
                        # 的格子直接强填 '#'（保留小车标识，避免破坏 NOMAP 的 car_count 判定）。
                        forced_border_fills = []
                        if using_fallback_corners and find_map_mode != FIND_MAP_MODE_STARTZONE:
                            for r in range(rows_count):
                                for c in range(cols_count):
                                    if r == 0 or r == rows_count - 1 or c == 0 or c == cols_count - 1:
                                        idx = r * cols_count + c
                                        if grid_map[idx] not in ['#', '@']:
                                            forced_border_fills.append((r, c, grid_map[idx]))
                                            grid_map[idx] = '#'
                            if forced_border_fills:
                                log_event("BORDER",
                                          "Forced %d border cells to '#' (using_fallback_corners): %s"
                                          % (len(forced_border_fills), str(forced_border_fills)))

                        # 第三步：地图外围边框校验逻辑
                        # 外围一圈（第0行，最后一行，第0列，最后一列）应该都是墙体 '#'
                        # 如果不是，说明透视变换找错边框了，丢弃此帧
                        border_valid = True
                        border_total = 0
                        border_hash_count = 0
                        border_wall_like_count = 0
                        failed_border_cells = []
                        rescued_border_cells = []
                        for r in range(rows_count):
                            for c in range(cols_count):
                                if r == 0 or r == rows_count - 1 or c == 0 or c == cols_count - 1:
                                    border_total += 1
                                    idx = r * cols_count + c
                                    cell_char = grid_map[idx]

                                    # 边框格若初判为蓝地面，再做一次多点表决复核。
                                    if cell_char == '-':
                                        wall_votes, ground_votes, sample_count = classify_border_wall_vote(
                                            img,
                                            centers[idx],
                                            est_cell_w,
                                            est_cell_h
                                        )
                                        if wall_votes >= ground_votes + 1 and wall_votes >= (sample_count * 2) // 3:
                                            cell_char = '#'
                                            grid_map[idx] = '#'
                                            rescued_border_cells.append((r, c, wall_votes, ground_votes))

                                    if cell_char == '#':
                                        border_hash_count += 1
                                    if cell_char in ['#', '@']:
                                        border_wall_like_count += 1
                                    # 允许小车('@')在视觉上遮挡外墙
                                    if cell_char not in ['#', '@']:
                                        border_valid = False
                                        failed_border_cells.append((r, c, cell_char))

                        if border_total > 0:
                            border_hash_ratio = border_hash_count * 100 / border_total
                            border_wall_like_ratio = border_wall_like_count * 100 / border_total
                        else:
                            border_hash_ratio = 0
                            border_wall_like_ratio = 0

                        if not border_valid:
                            log_event("BORDER", "corner source=%s | gray_rect=%s | blue_rect=%s | final_rect=%s | final_quad=%s" %
                                      (corners_debug["source"], str(corners_debug["gray_rect"]),
                                       str(corners_debug["blue_rect"]), str(corners_debug["final_rect"]),
                                       str(corners_debug["final_quad"])))
                            log_event("BORDER", "stats: #=%d/%d (%.1f%%), wall_like(#/@)=%d/%d (%.1f%%)" %
                                      (border_hash_count, border_total, border_hash_ratio,
                                       border_wall_like_count, border_total, border_wall_like_ratio))
                            if rescued_border_cells:
                                log_event("BORDER", "rescued cells=%s" % str(rescued_border_cells))
                            if failed_border_cells:
                                log_event("BORDER", "failed cells=%s" % str(failed_border_cells))
                            log_event("SCORE", "before reset: real_current=%d, real_best=%d, nomap_current=%d, nomap_best=%d, committed_kind=%s" %
                                      (current_map_score, best_map_score, nomap_current_score, nomap_best_score,
                                       committed_result_kind if committed_result_kind else "none"))

                            # 检查是否为发车区（无地图状态）
                            other_count = grid_map.count('*') + grid_map.count('$') + grid_map.count('.')
                            car_count = grid_map.count('@')

                            if car_count > 0 and other_count == 0:
                                log_event("STATE", "No map candidate detected (start zone).")
                                # NOMAP 与真实地图的稳定度独立计分，避免互相污染。
                                nomap_current_score += 1
                                map_history = []
                                current_map_score = 0
                                # 方案A：NOMAP 意味着角点位置合理（车在发车区），视为第一阶段有效输出，清零失败计数。
                                auto_detect_fail_streak = 0
                                # 粘性锁定：使用缓存角点成功得出 NOMAP → 锁定到缓存角点，后续帧跳过自动检测
                                if using_fallback_corners and not corners_locked:
                                    corners_locked = True
                                    log_event("CORNERS",
                                              "Locked to cached corners after NOMAP success: %s"
                                              % str(map_corners))

                                if nomap_current_score >= 2:
                                    if nomap_current_score > nomap_best_score:
                                        nomap_best_score = nomap_current_score
                                        log_event("BEST", "Best No Map Score Updated: %d" % nomap_best_score)
                                    nomap_ready = True
                                    if committed_result_kind != "nomap" or committed_map_payload != "":
                                        committed_result_kind = "nomap"
                                        committed_map_payload = ""
                                        log_event("COMMIT", "Committed No Map Updated. %s" %
                                                  build_log_summary(committed_result_kind, current_map_score,
                                                                    best_map_score, nomap_current_score, nomap_best_score))
                                        log_event("COMMIT", "Stable No Map State: NOMAP")

                                if nomap_ready and map_corners is not None:
                                    abs_sent = [False]
                                    break_reason_nomap = [-1]
                                    tracking_pos_history, pending_check_target, \
                                    last_abs_log_msg, last_abs_log_tick_ms, \
                                    last_car_status_flags, last_car_status_tick_ms = process_abs_tracking_frame(
                                        img, map_corners, tracking_pos_history,
                                        None, None,
                                        last_abs_log_msg, last_abs_log_tick_ms,
                                        last_car_status_flags, last_car_status_tick_ms,
                                        car_status_diag, abs_diag, frame_capture_ms,
                                        False, abs_sent, break_reason_nomap)

                                    if abs_sent[0]:
                                        abs_was_flowing = True
                                        abs_break_frame = 0
                                    elif abs_was_flowing:
                                        abs_break_reason = break_reason_nomap[0] if break_reason_nomap[0] >= 0 else ABSBREAK_CAR_NOT_FOUND
                                        uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                                        log_event("ABSBREAK", "ABS flow break detected (NOMAP) code=%d" % abs_break_reason)
                                        abs_was_flowing = False
                                        abs_break_frame = 1
                                    elif abs_break_frame > 0:
                                        abs_break_frame += 1
                                        if abs_break_frame % 10 == 0:
                                            uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                                elif abs_was_flowing:
                                    abs_break_reason = ABSBREAK_MAP_MISSING
                                    uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                                    log_event("ABSBREAK", "ABS flow break detected (map lost) code=%d" % abs_break_reason)
                                    abs_was_flowing = False
                                    abs_break_frame = 1
                                elif abs_break_frame > 0:
                                    abs_break_frame += 1
                                    if abs_break_frame % 10 == 0:
                                        uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                            else:
                                log_event("WARN", "Border validation failed (not all '#'). Resetting corners.")
                                # 丢弃当前角点和历史记录，促使程序下一帧重新寻找地图边框
                                map_corners = None
                                map_history = []
                                current_map_score = 0
                                nomap_current_score = 0
                                nomap_ready = False
                                # 方案A：自动检测返回了角点但 border 校验失败——视同“未能完成第一阶段识别”，
                                # 累加失败计数以便后续启用缓存回退；使用缓存角点的那一帧若仍失败则不重复累加，避免计数无限增长。
                                if not using_fallback_corners:
                                    auto_detect_fail_streak += 1
                        else:
                            # 生成地图字符串
                            map_string = ""
                            for r in range(rows_count):
                                row_start = r * cols_count
                                row_end = row_start + cols_count
                                map_string += "".join(grid_map[row_start:row_end]) + "\n"

                            # 一旦确认出现有效地图，就退出 NOMAP 连续计分状态。
                            nomap_current_score = 0
                            nomap_ready = False

                            # 方案A：只有 border 校验通过才算真正完成第一阶段识别，此时才清零失败计数。
                            auto_detect_fail_streak = 0

                            # 粘性锁定：使用缓存角点且 border 校验通过 → 锁定到缓存角点，后续帧跳过自动检测
                            if using_fallback_corners and not corners_locked:
                                corners_locked = True
                                log_event("CORNERS",
                                          "Locked to cached corners after border validation success: %s"
                                          % str(map_corners))

                            # 首次自动检测并通过边框校验后，把角点写入独立配置文件（只保存来自自动检测的结果）
                            if (not first_auto_corners_saved
                                    and not using_fallback_corners
                                    and map_corners is not None):
                                if save_map_corners_to_file(map_corners):
                                    first_auto_corners_saved = True
                                    cached_corners_fallback = list(map_corners)

                            # 5. 稳定性检测与缓存最佳地图
                            if len(map_history) > 0 and map_history[-1] == map_string:
                                current_map_score += 1
                            else:
                                current_map_score = 1

                            map_history.append(map_string)
                            if len(map_history) > 10:
                                map_history.pop(0)

                            # 记录"最安全的"地图（连续帧数最多的地图）
                            if current_map_score >= 3:
                                if current_map_score > best_map_score:
                                        best_map = map_string
                                        best_map_score = current_map_score
                                        log_event("BEST", "Best Map Score Updated: %d" % best_map_score)
                                        log_block("BEST", "Best Map Snapshot", map_string)
                                if committed_result_kind != "map" or committed_map_payload != map_string:
                                    committed_result_kind = "map"
                                    committed_map_payload = map_string
                                    log_event("COMMIT", "Committed Map Updated. %s" %
                                              build_log_summary(committed_result_kind, current_map_score,
                                                                best_map_score, nomap_current_score, nomap_best_score))
                                    log_block("COMMIT", "Stable 12x16 Map", map_string)

                # 在没有有效 corners 或者处理完 corners 之后，如果有请求，则发送地图
                if req_map:
                    if committed_result_kind == "nomap":
                        uart.write("MAP:NOMAP\n")
                        log_event("SEND", "Sent committed no-map state to MCU. %s" %
                                  build_log_summary(committed_result_kind, current_map_score,
                                                    best_map_score, nomap_current_score, nomap_best_score))
                    elif committed_result_kind == "map" and committed_map_payload != "":
                        # 发送当前已提交的稳定地图，而不是历史最高分地图。
                        lines = committed_map_payload.replace("\r", "").split("\n")
                        payload_chars = []
                        for r in range(RawGrid_rows):
                            for c in range(RawGrid_cols):
                                ch = '-' if r >= len(lines) or c >= len(lines[r]) else lines[r][c]
                                payload_chars.append(ch)
                        map_payload = "".join(payload_chars)
                        packet = "MAP:" + map_payload + "\n"
                        uart.write(packet)
                        log_event("SEND", "Sent committed map to MCU. %s" %
                                  build_log_summary(committed_result_kind, current_map_score,
                                                    best_map_score, nomap_current_score, nomap_best_score))
                    else:
                        uart.write("MAP:NONE\n")
                        log_event("SEND", "Map requested but no committed result is ready yet. %s" %
                                  build_log_summary(committed_result_kind, current_map_score,
                                                    best_map_score, nomap_current_score, nomap_best_score))

                if ENABLE_DEBUG_DRAW:
                    draw_map_debug_overlays(
                        img,
                        map_gray_corners,
                        map_inner_corners,
                        map_blue_outer_corners,
                        map_corners
                    )

                #draw_grid(img, map_corners, RawGrid_rows, RawGrid_cols)

            elif current_state == STATE_TRACKING:
                # 检查是否有重置指令
                if "$REMAP$" in uart_lines:
                    current_state = STATE_FIND_MAP
                    sensor.set_auto_exposure(False, exposure_us=900)
                    # 2026-06-02 补: exposure 切回 500 后,色块识别阈值跟之前不同,
                    # 不 skip 会拿到过渡帧导致 border 校验失败。
                    sensor.skip_frames(time=100)

                    last_car_px = None
                    last_car_valid = False
                    kalman_initialized = False

                    map_corners = None
                    map_inner_corners = None
                    map_gray_corners = None
                    map_blue_outer_corners = None
                    map_history = []
                    best_map = ""
                    best_map_score = 0
                    current_map_score = 0
                    nomap_current_score = 0
                    nomap_best_score = 0
                    nomap_ready = False
                    committed_result_kind = ""
                    committed_map_payload = ""
                    last_car_neighbor_diag = ""
                    pending_check_target = None
                    active_track_target = None
                    tracking_pos_history = []
                    last_abs_log_msg = ""
                    last_abs_log_tick_ms = 0
                    last_car_status_flags = -1
                    last_car_status_tick_ms = 0
                    car_status_diag = create_car_status_diag()
                    abs_diag = create_abs_diag()
                    abs_was_flowing = False
                    abs_break_frame = 0
                    abs_break_reason = 0
                    uart.write("CSTAT:0;NF:0;ST:0;SE:0\n")
                    uart.write("ADIAG:0;NF:0;ST:0;SE:0\n")
                    # 解除粘性锁定并重置回退计数（保留缓存文件）
                    corners_locked = False
                    auto_detect_fail_streak = 0
                    using_fallback_corners = False
                    uart.write("$REMAP_ACK$\n")
                    log_event("RESET", "REMAP requested by MCU. Switching to Find Map Mode.")
                    continue

                for cmd in uart_lines:
                    if cmd.startswith("TRACK:"):
                        target = parse_grid_command_payload(cmd[6:])
                        if target is None:
                            log_event("ERROR", "Invalid TRACK command: %s" % cmd)
                        else:
                            active_track_target = target
                            tracking_pos_history = []
                            log_event("TRACK", "Start: (%d,%d)" % target)
                    elif cmd.startswith("CHECK:"):
                        target = parse_grid_command_payload(cmd[6:])
                        if target is None:
                            log_event("ERROR", "Invalid CHECK command: %s" % cmd)
                        else:
                            pending_check_target = target
                            tracking_pos_history = []
                            log_event("CHECK", "Request: (%d,%d)" % target)
                    elif cmd.startswith("$CHECK$"):
                        target = parse_grid_command_payload(cmd[7:])
                        if target is None:
                            log_event("ERROR", "Invalid legacy CHECK command: %s" % cmd)
                        else:
                            pending_check_target = target
                            tracking_pos_history = []
                            log_event("CHECK", "Legacy Request: (%d,%d)" % target)
                    elif cmd == "CLEAR_TARGET":
                        last_car_px = None      # 清空目标后，下一帧强制全图搜索
                        last_car_valid = False
                        kalman_initialized = False   # 卡尔曼重新初始化
                        active_track_target = None
                        tracking_pos_history = []
                        log_event("TRACK", "Clear active target.")
                    elif cmd == "$DONE$":
                        pending_check_target = None
                        active_track_target = None
                        tracking_pos_history = []
                        log_event("CHECK", "Legacy Done. Waiting next request.")

                if len(rx_buf) > 256:
                    last_newline = rx_buf.rfind("\n")
                    if last_newline != -1:
                        rx_buf = rx_buf[last_newline+1:]
                    else:
                        rx_buf = rx_buf[-128:]

                # --- 移除 pending_check_target is None 时的 continue 拦截 ---
                # 让视觉端持续寻找小车，时刻维护 tracking_pos_history

                abs_sent = [False]
                break_reason = [-1]
                tracking_pos_history, pending_check_target, \
                last_abs_log_msg, last_abs_log_tick_ms, \
                last_car_status_flags, last_car_status_tick_ms = process_abs_tracking_frame(
                    img, map_corners, tracking_pos_history,
                    active_track_target, pending_check_target,
                    last_abs_log_msg, last_abs_log_tick_ms,
                    last_car_status_flags, last_car_status_tick_ms,
                    car_status_diag, abs_diag, frame_capture_ms,
                    True, abs_sent, break_reason)

                if abs_sent[0]:
                    abs_was_flowing = True
                    abs_break_frame = 0
                    abs_break_reason = 0
                elif abs_was_flowing:
                    abs_break_reason = break_reason[0] if break_reason[0] >= 0 else ABSBREAK_CAR_NOT_FOUND
                    uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                    log_event("ABSBREAK", "ABS flow break detected code=%d" % abs_break_reason)
                    abs_was_flowing = False
                    abs_break_frame = 1
                elif abs_break_frame > 0:
                    abs_break_frame += 1
                    if abs_break_frame % 10 == 0:
                        uart.write("$ABSBREAK$:%d\n" % abs_break_reason)

                if ENABLE_DEBUG_DRAW:
                    draw_map_debug_overlays(
                        img,
                        map_gray_corners,
                        map_inner_corners,
                        map_blue_outer_corners,
                        map_corners
                    )

                if ENABLE_FPS_UART and FPS_SEND_EVERY > 0 and frame_count % FPS_SEND_EVERY == 0:
                    uart.write("FPS:%.1f\n" % clock.fps())

            # Heartbeat: 跨 STATE_FIND_MAP / STATE_TRACKING 两种状态,
            # 每 HEARTBEAT_EVERY 帧固定发一次 ALIVE。配合 FPS, 给串口日志
            # 一个"OpenART 端还活着"的最底线证据。一旦 ALIVE 序列断掉,
            # 就能立刻把卡死范围缩到 "上一条 ALIVE 之后 → 当前" 的区间。
            if HEARTBEAT_EVERY > 0 and frame_count % HEARTBEAT_EVERY == 0:
                uart.write("ALIVE:%d;FPS:%.1f\n" % (frame_count, clock.fps()))

        except Exception as e:
            uart.write("ERR:%.40s\n" % str(e))
            time.sleep_ms(100)
