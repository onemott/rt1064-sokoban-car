import sensor, image, time, math
from machine import UART

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_framerate(60)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False, exposure_us=1000)
sensor.set_auto_gain(False)
sensor.skip_frames(time=200)

uart = UART(12, baudrate=115200)

try:
    SCRIPT_NAME = __file__.replace("\\", "/").split("/")[-1]
except:
    SCRIPT_NAME = ""

IS_RELEASE_MODE = (SCRIPT_NAME == "main.py")
ENABLE_DEBUG_LOG = not IS_RELEASE_MODE
# 是否启用调试可视化绘制 (关闭后可看到原始画面, 方便调阅值; 手动切换 True/False)
# 包括建图叠加、校准网格、追踪十字标等所有 OSD 信息
ENABLE_DEBUG_DRAW = False
# 是否启用诊断日志 (无帧输出, 仅针对 CSTAT/ADIAG 等串口诊断包做 print 辅助)
ENABLE_DEBUG_DIAG = not IS_RELEASE_MODE

# ============ 手动标定参数 ============
# 地图区域四个角点坐标 (像素), 顺序: 左上, 右上, 右下, 左下
# 注意: 四个角点构成任意四边形, 不要求严格矩形
MAP_TL = (63, 42)
MAP_TR = (247, 35)
MAP_BR = (250, 168)
MAP_BL = (69, 174)

# 兼容旧代码的包围盒 (仅用于校准模式信息显示等)
MAP_ORIGIN_X = min(MAP_TL[0], MAP_BL[0])
MAP_ORIGIN_Y = min(MAP_TL[1], MAP_TR[1])
MAP_WIDTH = max(MAP_TR[0], MAP_BR[0]) - MAP_ORIGIN_X
MAP_HEIGHT = max(MAP_BL[1], MAP_BR[1]) - MAP_ORIGIN_Y

# ==========================================================
# 网格配置
# ==========================================================
GRID_ROWS = 12
GRID_COLS = 16
# 参考《我的方案》中的命名, 用于 TRACKING 滞回与测量函数 (值同上)
RawGrid_rows = GRID_ROWS
RawGrid_cols = GRID_COLS

# ==========================================================
# 小车定位用 LAB 色块阈值 (与《我的方案》同步)
# ==========================================================
CAR_THRESHOLD_PART1_GREEN           = (65, 100, -128, -57, -128, 127)
# 仅作为追踪模式下小车绿体的补充阈值 (低亮度段)
CAR_THRESHOLD_PART1_GREEN_TRACK_EXT = (35, 69,  -128, -32, -128, 127)
CAR_THRESHOLD_PART2_BLUE            = (65, 100, -128, -25,  -59,   0)

# ABS 绝对测量开关
ENABLE_ABS_MEASUREMENT = True
ABS_MEASUREMENT_MIN_CONFIDENCE = 0.30

# ==========================================================
# 小车状态标志 (CSTAT 用)
# ==========================================================
CAR_STATUS_FOUND      = 0x01
CAR_STATUS_NO_GREEN   = 0x02
CAR_STATUS_NO_BLUE    = 0x04
CAR_STATUS_NO_PAIR    = 0x08
CAR_STATUS_OUT_OF_ROI = 0x10

# ==========================================================
# ABS 测量诊断码 (ADIAG 用)
# ==========================================================
ABS_DIAG_NONE         = 0
ABS_DIAG_MAP_MISSING  = 1
ABS_DIAG_DIM_INVALID  = 2
ABS_DIAG_CENTERS_FAIL = 3
ABS_DIAG_UV_FAIL      = 4
ABS_DIAG_CONF_LOW     = 5

# ==========================================================
# 颜色参考 RGB 与分类阈值
# ==========================================================
REF_WALL   = (57,  65,  82)
REF_SPACE  = (33,  12,  255)
REF_GOAL   = (231, 0,   255)
REF_BOX    = (148, 178, 0)
REF_BOMB   = (255, 24,  74)
REF_PLAYER = (16,  154, 0)

# ==========================================================
# 调试日志
# ==========================================================
def log_event(tag, message):
    if not ENABLE_DEBUG_LOG:
        return
    print("[%s] %s" % (tag, message))

def log_block(tag, title, body):
    if not ENABLE_DEBUG_LOG:
        return
    print("[%s] %s" % (tag, title))
    print(body)

# ==========================================================
# 小车状态诊断包 (CSTAT) 辅助 -- 与《我的方案》等价
# ==========================================================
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

def maybe_send_car_status(last_status_flags, last_status_tick_ms, status_flags, diag=None, period_ms=500):
    now_tick_ms = time.ticks_ms()
    if (status_flags != last_status_flags or
            time.ticks_diff(now_tick_ms, last_status_tick_ms) >= period_ms):
        uart.write(build_car_status_packet(status_flags, diag))
        return status_flags, now_tick_ms
    return last_status_flags, last_status_tick_ms

# ==========================================================
# ABS 测量诊断包 (ADIAG) 辅助 -- 与《我的方案》等价
# ==========================================================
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

# ==========================================================
# LAB 颜色空间分类 (唯一主路径, 与《openart地图识别端-逐飞方案+自动边框.py》同步)
# ==========================================================
# 阅值参考已在实机验证:
#   GROUND    -  (0,  100, -128, 127, -128,  -70)   蓝色地面
#   PINK      .  (0,  100,   90, 127, -128,  -56)   紫红目的地
#   RED/TNT   !  (0,  100,   45, 127,  -33,  127)   红色炸弹
#   YELLOW    $  (65, 100,  -50, 127,   38,  127)   黄色箱子
#   CAR GREEN @  (65, 100, -128, -57, -128,  127)   小车绿色
#   CAR BLUE  @  (65, 100, -128, -25,  -59,    0)   小车蓝色 (与地面蓝不重叠)
# 小车同时有蓝/绿两种样子, 任一命中均归为 '@'。
LAB_GROUND_TH    = (0,   100, -128,  127, -128,  -70)
LAB_PINK_TH      = (0,   100,   90,  127, -128,  -56)
LAB_RED_TH       = (0,   100,   45,  127,  -33,  127)
LAB_YELLOW_TH    = (65,  100,  -50,  127,   38,  127)
LAB_CAR_GREEN_TH = (65,  100, -128,  -57, -128,  127)
LAB_CAR_BLUE_TH  = (65,  100, -128,  -25,  -59,    0)


def _lab_in(l, a, b, th):
    """判断 LAB 是否落在 6 元组阅值内。"""
    return (th[0] <= l <= th[1] and
            th[2] <= a <= th[3] and
            th[4] <= b <= th[5])


def classify_pixel_lab(l, a, b):
    """基于 LAB 颜色空间的像素分类。
    顺序按特征独特性从强到弱:
      PINK -> GROUND -> CAR(绿/蓝) -> YELLOW -> RED -> 其他按墙体。
    先判 PINK 避免紫红边缘像素因 b 偏负被误归地面。
    """
    if _lab_in(l, a, b, LAB_PINK_TH):
        return '.'
    if _lab_in(l, a, b, LAB_GROUND_TH):
        return '-'
    if _lab_in(l, a, b, LAB_CAR_GREEN_TH) or _lab_in(l, a, b, LAB_CAR_BLUE_TH):
        return '@'
    if _lab_in(l, a, b, LAB_YELLOW_TH):
        return '$'
    if _lab_in(l, a, b, LAB_RED_TH):
        return '!'
    return '#'


def classify_pixel(r, g, b):
    """主分类入口: RGB 转 LAB 后由 classify_pixel_lab 判定。"""
    lab = image.rgb_to_lab((r, g, b))
    return classify_pixel_lab(lab[0], lab[1], lab[2])

# ==========================================================
# 双线性映射工具 (基于四角点的任意四边形)
# ==========================================================
def bilinear_uv_to_xy(u, v):
    """将归一化坐标 (u, v) ∈ [0,1]x[0,1] 映射到四边形内的像素坐标。
    u 对应列方向 (TL->TR), v 对应行方向 (TL->BL)。
    """
    w_tl = (1.0 - u) * (1.0 - v)
    w_tr = u * (1.0 - v)
    w_br = u * v
    w_bl = (1.0 - u) * v
    x = w_tl * MAP_TL[0] + w_tr * MAP_TR[0] + w_br * MAP_BR[0] + w_bl * MAP_BL[0]
    y = w_tl * MAP_TL[1] + w_tr * MAP_TR[1] + w_br * MAP_BR[1] + w_bl * MAP_BL[1]
    return x, y


def bilinear_xy_to_uv(px, py, max_iter=12):
    """将像素坐标 (px, py) 反解为归一化坐标 (u, v)。
    采用 Newton 迭代, 对任意凸四边形收敛良好。
    """
    u, v = 0.5, 0.5
    for _ in range(max_iter):
        cx, cy = bilinear_uv_to_xy(u, v)
        # 雅可比矩阵
        dcx_du = -(1.0 - v) * MAP_TL[0] + (1.0 - v) * MAP_TR[0] + v * MAP_BR[0] - v * MAP_BL[0]
        dcx_dv = -(1.0 - u) * MAP_TL[0] - u * MAP_TR[0] + u * MAP_BR[0] + (1.0 - u) * MAP_BL[0]
        dcy_du = -(1.0 - v) * MAP_TL[1] + (1.0 - v) * MAP_TR[1] + v * MAP_BR[1] - v * MAP_BL[1]
        dcy_dv = -(1.0 - u) * MAP_TL[1] - u * MAP_TR[1] + u * MAP_BR[1] + (1.0 - u) * MAP_BL[1]
        det = dcx_du * dcy_dv - dcx_dv * dcy_du
        if abs(det) < 1e-6:
            break
        dx = px - cx
        dy = py - cy
        du = (dcy_dv * dx - dcx_dv * dy) / det
        dv = (-dcy_du * dx + dcx_du * dy) / det
        u += du
        v += dv
        if abs(du) < 1e-4 and abs(dv) < 1e-4:
            break
    return u, v


# ==========================================================
# 网格采样点计算 (基于四角点的任意四边形, 双线性映射)
# ==========================================================
def compute_grid_sample_points():
    """
    基于四个角点标定参数, 用双线性映射计算 GRID_ROWS x GRID_COLS 个采样点坐标。
    每个格子中心为采样点, 返回列表 [(x, y), ...], 按行优先排列。
    """
    points = []
    for r in range(GRID_ROWS):
        v = (r + 0.5) / GRID_ROWS
        for c in range(GRID_COLS):
            u = (c + 0.5) / GRID_COLS
            x, y = bilinear_uv_to_xy(u, v)
            points.append((int(x + 0.5), int(y + 0.5)))
    return points

# ==========================================================
# 网格采样与分类
# ==========================================================
def sample_and_classify_grid(img, sample_points):
    """在预计算的采样点上读取 RGB 值并分类。"""
    img_w = img.width()
    img_h = img.height()
    grid = []
    for px, py in sample_points:
        px = max(0, min(img_w - 1, px))
        py = max(0, min(img_h - 1, py))
        pixel = img.get_pixel(px, py)
        if isinstance(pixel, tuple):
            r, g, b = pixel[0], pixel[1], pixel[2]
        else:
            r = g = b = pixel
        grid.append(classify_pixel(r, g, b))
    return grid


def sample_and_classify_grid_multi(img, sample_points):
    """增强版: 对每个采样点取邻域加权采样，提高抗噪性。"""
    img_w = img.width()
    img_h = img.height()
    grid = []
    for px, py in sample_points:
        px = max(1, min(img_w - 2, px))
        py = max(1, min(img_h - 2, py))
        r_sum, g_sum, b_sum = 0, 0, 0
        weight_sum = 0
        offsets = [(0, 0, 4), (-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1)]
        for dx, dy, w in offsets:
            sx = max(0, min(img_w - 1, px + dx))
            sy = max(0, min(img_h - 1, py + dy))
            pixel = img.get_pixel(sx, sy)
            if isinstance(pixel, tuple):
                r_sum += pixel[0] * w
                g_sum += pixel[1] * w
                b_sum += pixel[2] * w
            else:
                r_sum += pixel * w
                g_sum += pixel * w
                b_sum += pixel * w
            weight_sum += w
        r = r_sum // weight_sum
        g = g_sum // weight_sum
        b = b_sum // weight_sum
        grid.append(classify_pixel(r, g, b))
    return grid

# ==========================================================
# 地图字符串生成
# ==========================================================
def grid_to_map_string(grid, rows=GRID_ROWS, cols=GRID_COLS):
    """将一维格子列表转为多行字符串。"""
    lines = []
    for r in range(rows):
        start = r * cols
        lines.append("".join(grid[start:start + cols]))
    return "\n".join(lines) + "\n"

def grid_to_flat_string(grid, rows=GRID_ROWS, cols=GRID_COLS):
    """将一维格子列表转为无换行的扁平字符串。"""
    return "".join(grid)

# ==========================================================
# 边框校验
# ==========================================================
def validate_border(grid, rows=GRID_ROWS, cols=GRID_COLS):
    """校验地图外围一圈是否全部为墙体('#')或角色('@')。"""
    fail_count = 0
    total_count = 0
    for r in range(rows):
        for c in range(cols):
            if r == 0 or r == rows - 1 or c == 0 or c == cols - 1:
                total_count += 1
                ch = grid[r * cols + c]
                if ch not in ('#', '@'):
                    fail_count += 1
    return (fail_count == 0, fail_count, total_count)

# ==========================================================
# 可视化调试
# ==========================================================
def draw_quad(img, color=(255, 255, 255), thickness=2):
    """绘制由四个角点构成的四边形边框。"""
    img.draw_line(MAP_TL[0], MAP_TL[1], MAP_TR[0], MAP_TR[1], color=color, thickness=thickness)
    img.draw_line(MAP_TR[0], MAP_TR[1], MAP_BR[0], MAP_BR[1], color=color, thickness=thickness)
    img.draw_line(MAP_BR[0], MAP_BR[1], MAP_BL[0], MAP_BL[1], color=color, thickness=thickness)
    img.draw_line(MAP_BL[0], MAP_BL[1], MAP_TL[0], MAP_TL[1], color=color, thickness=thickness)


def draw_debug_overlay(img, sample_points, grid):
    """在图像上绘制采样网格和识别结果。"""
    if not ENABLE_DEBUG_DRAW:
        return
    # 绘制地图区域四边形
    draw_quad(img, color=(255, 255, 255), thickness=2)
    # 绘制采样点及其分类结果
    color_map = {
        '#': (128, 128, 128),
        '-': (0, 0, 255),
        '.': (255, 0, 255),
        '$': (255, 255, 0),
        '!': (255, 0, 0),
        '@': (0, 255, 0),
    }
    for i, (px, py) in enumerate(sample_points):
        if i < len(grid):
            ch = grid[i]
            color = color_map.get(ch, (255, 255, 255))
            img.draw_cross(px, py, color=color, size=2, thickness=1)

def draw_calib_overlay(img, sample_points):
    """校准模式下绘制四边形网格和采样点, 辅助调整标定参数。"""
    if not ENABLE_DEBUG_DRAW:
        return
    # 绘制外框四边形
    draw_quad(img, color=(0, 255, 255), thickness=2)
    # 绘制纵向网格线 (双线性插值)
    for c in range(1, GRID_COLS):
        u = c / GRID_COLS
        x0, y0 = bilinear_uv_to_xy(u, 0.0)
        x1, y1 = bilinear_uv_to_xy(u, 1.0)
        img.draw_line(int(x0), int(y0), int(x1), int(y1),
                      color=(0, 255, 255), thickness=1)
    # 绘制横向网格线 (双线性插值)
    for r in range(1, GRID_ROWS):
        v = r / GRID_ROWS
        x0, y0 = bilinear_uv_to_xy(0.0, v)
        x1, y1 = bilinear_uv_to_xy(1.0, v)
        img.draw_line(int(x0), int(y0), int(x1), int(y1),
                      color=(0, 255, 255), thickness=1)
    # 绘制采样点
    for px, py in sample_points:
        img.draw_cross(px, py, color=(255, 255, 0), size=2, thickness=1)
    # 显示参数
    img.draw_string(2, 2, "CALIB MODE", color=(0, 255, 255), scale=2)
    img.draw_string(2, 20, "TL:%d,%d TR:%d,%d" % (
        MAP_TL[0], MAP_TL[1], MAP_TR[0], MAP_TR[1]),
        color=(255, 255, 255), scale=1)
    img.draw_string(2, 32, "BL:%d,%d BR:%d,%d" % (
        MAP_BL[0], MAP_BL[1], MAP_BR[0], MAP_BR[1]),
        color=(255, 255, 255), scale=1)

# ==========================================================
# TRACKING 所需几何/测量工具 (与《我的方案》等价)
# ==========================================================
def quad_bounds(corners):
    """计算四边形包围盒 (x, y, w, h)。"""
    if not corners or len(corners) != 4:
        return None
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    x_min = min(xs)
    y_min = min(ys)
    x_max = max(xs)
    y_max = max(ys)
    return (x_min, y_min, x_max - x_min, y_max - y_min)

def clamp01(value):
    if value < 0.0:
        return 0.0
    if value > 1.0:
        return 1.0
    return value

def bilinear_map_point(corners, u, v):
    """与 find_grid_centers() 同源的双线性映射。
    给定归一化坐标 (u, v), 返回其在图像中的浮点位置。
    """
    x1, y1 = corners[0]  # 左上
    x2, y2 = corners[1]  # 右上
    x3, y3 = corners[2]  # 右下
    x4, y4 = corners[3]  # 左下
    top_x = x1 + (x2 - x1) * u
    top_y = y1 + (y2 - y1) * u
    bottom_x = x4 + (x3 - x4) * u
    bottom_y = y4 + (y3 - y4) * u
    mapped_x = top_x + (bottom_x - top_x) * v
    mapped_y = top_y + (bottom_y - top_y) * v
    return (mapped_x, mapped_y)

def find_grid_centers(corners, rows=RawGrid_rows, cols=RawGrid_cols):
    """根据四个角点和行列数, 计算每个格子的中心坐标。
    corners: [左上, 右上, 右下, 左下]
    """
    if not corners or not isinstance(corners, (list, tuple)) or len(corners) != 4:
        return []
    centers = []
    for i in range(rows):
        for j in range(cols):
            u = (j + 0.5) / cols
            v = (i + 0.5) / rows
            mx, my = bilinear_map_point(corners, u, v)
            centers.append((int(mx), int(my)))
    return centers

def invert_bilinear_uv(corners, px, py):
    """将图像点反解到 find_grid_centers() 使用的归一化坐标系。
    使用牛顿迭代, 失败时返回 None。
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
    """将图像中的小车参考点换算到 '格中心坐标系':
    - row 对应图像 y 方向, col 对应图像 x 方向
    - 第 0 行/列中心记为 1.0, 与 MCU 的 (row+1)/(col+1) 语义一致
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

def build_abs_output(car_center_row, car_center_col, car_final_row, car_final_col, frame_dt_raw_ms, conf):
    return "ABS:%.2f,%.2f;CAR:%d,%d;DT:%d;CONF:%.2f\n" % (
        car_center_row, car_center_col,
        car_final_row, car_final_col,
        frame_dt_raw_ms, conf)

# ==========================================================
# Blob 工具 + 虚拟小车合成 + 检测失败分析
# ==========================================================
class VirtualCarBlob:
    """唯一小车候选的轻量包装, 兼容 blob 接口。"""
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

def find_best_virtual_car_blob(blue_blobs, green_blobs):
    """在所有有效蓝/绿配对中只保留一个最佳小车候选。
    先比较归一化中心距, 再用合并面积做平局仲裁。
    """
    best_blob = None
    best_score = None
    for bb in blue_blobs:
        for gb in green_blobs:
            dist_sq = (bb.cx() - gb.cx())**2 + (bb.cy() - gb.cy())**2
            limit_dist_sq = (max(bb.w(), bb.h()) * 1.5) ** 2
            if dist_sq >= limit_dist_sq:
                continue
            candidate = build_virtual_car_blob(bb, gb)
            combined_area = candidate.w() * candidate.h()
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
    """将 '本帧没形成小车候选' 细分成更明确的 4 类。"""
    roi_green_count = len(roi_green_blobs)
    roi_blue_count = len(roi_blue_blobs)
    if roi_green_count > 0 and roi_blue_count > 0:
        return (CAR_STATUS_NO_PAIR,
                "No car blobs detected [找到但没配对]. "
                "roi_green=%d roi_blue=%d" % (roi_green_count, roi_blue_count))
    full_green_blobs = img.find_blobs([CAR_THRESHOLD_PART1_GREEN], pixels_threshold=10, area_threshold=10, merge=False)
    full_blue_blobs  = img.find_blobs([CAR_THRESHOLD_PART2_BLUE],  pixels_threshold=10, area_threshold=10, merge=False)
    full_green_count = len(full_green_blobs)
    full_blue_count  = len(full_blue_blobs)
    outside_green_count = count_blobs_outside_roi(full_green_blobs, roi)
    outside_blue_count  = count_blobs_outside_roi(full_blue_blobs, roi)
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

# ==========================================================
# 四边形辅助绘制 (等价参考)
# ==========================================================
def draw_quad_outline(img, quad, color, thickness=1):
    """按顺序连接四边形角点, 绘制细线轮廓。"""
    if not quad or len(quad) != 4:
        return
    for i in range(4):
        x1, y1 = quad[i]
        x2, y2 = quad[(i + 1) % 4]
        img.draw_line(int(x1), int(y1), int(x2), int(y2), color=color, thickness=thickness)

def draw_map_debug_overlays(img, gray_quad, inner_quad, blue_outer_quad, final_quad):
    """在本帧所有识别流程结束后, 再统一绘制地图调试边框。"""
    if not ENABLE_DEBUG_DRAW:
        return
    draw_quad_outline(img, final_quad, color=(255, 255, 255), thickness=1)

# ==========================================================
# 主程序
# ==========================================================
if __name__ == "__main__":
    clock = time.clock()

    # 状态机
    STATE_BUILD_MAP = 0
    STATE_TRACKING = 1
    STATE_CALIB = 2
    current_state = STATE_BUILD_MAP

    # 启动时立即计算采样点 (固定网格，无需寻找边框)
    sample_points = compute_grid_sample_points()
    log_event("INIT", "Grid ready: %d points" % len(sample_points))

    # 手动标定的四角点直接充当 TRACKING 所需的 map_corners
    # 顺序: [左上, 右上, 右下, 左下] 与 find_grid_centers 预期一致
    map_corners = [MAP_TL, MAP_TR, MAP_BR, MAP_BL]
    # 为了兼容 draw_map_debug_overlays 等函数签名, 保留 FIND_MAP 副产物占位变量 (均置 None)
    map_inner_corners = None
    map_gray_corners = None
    map_blue_outer_corners = None

    # 状态数据
    rx_buf = ""
    map_history = []
    best_map = ""
    best_map_score = 0
    current_map_score = 0
    nomap_current_score = 0
    nomap_best_score = 0
    committed_result_kind = ""
    committed_map_payload = ""

    # 追踪模式相关
    pending_check_target = None
    active_track_target = None
    tracking_pos_history = []

    # TRACKING 诊断状态 (与《我的方案》等价)
    car_status_diag = create_car_status_diag()
    abs_diag = create_abs_diag()
    last_car_status_flags = -1
    last_car_status_tick_ms = 0
    last_abs_log_msg = ""
    last_abs_log_tick_ms = 0

    def reset_all_state():
        """重置所有建图和追踪状态 (采样点不变)。"""
        global map_history, best_map, best_map_score, current_map_score
        global nomap_current_score, nomap_best_score
        global committed_result_kind, committed_map_payload
        global pending_check_target, active_track_target, tracking_pos_history
        global car_status_diag, abs_diag
        global last_car_status_flags, last_car_status_tick_ms
        global last_abs_log_msg, last_abs_log_tick_ms
        map_history = []
        best_map = ""
        best_map_score = 0
        current_map_score = 0
        nomap_current_score = 0
        nomap_best_score = 0
        committed_result_kind = ""
        committed_map_payload = ""
        pending_check_target = None
        active_track_target = None
        tracking_pos_history = []
        car_status_diag = create_car_status_diag()
        abs_diag = create_abs_diag()
        last_car_status_flags = -1
        last_car_status_tick_ms = 0
        last_abs_log_msg = ""
        last_abs_log_tick_ms = 0

    while True:
        clock.tick()
        img = sensor.snapshot()
        frame_capture_ms = time.ticks_ms()

        # ==========================================================
        # UART 接收处理
        # ==========================================================
        if uart.any():
            data = uart.read()
            try:
                rx_buf += data.decode()
            except:
                pass

        # 全局指令: $REMAP$ (任何状态下都响应)
        if "$REMAP$" in rx_buf:
            idx = rx_buf.find("$REMAP$")
            end_idx = rx_buf.find("\n", idx)
            if end_idx != -1:
                reset_all_state()
                current_state = STATE_BUILD_MAP
                rx_buf = rx_buf[end_idx + 1:]
                # 与《我的方案》保持一致: 下发一次诊断包初始化
                uart.write("CSTAT:0;NF:0;ST:0;SE:0\n")
                uart.write("ADIAG:0;NF:0;ST:0;SE:0\n")
                log_event("RESET", "REMAP requested. Reset to BUILD_MAP.")
                continue

        # 全局指令: $CALIB$ (进入校准模式)
        if "$CALIB$" in rx_buf:
            idx = rx_buf.find("$CALIB$")
            end_idx = rx_buf.find("\n", idx)
            if end_idx != -1:
                current_state = STATE_CALIB
                rx_buf = rx_buf[end_idx + 1:]
                log_event("STATE", "Entering CALIB mode.")
                continue

        # 全局指令: $EXIT_CALIB$ (退出校准模式)
        if "$EXIT_CALIB$" in rx_buf:
            idx = rx_buf.find("$EXIT_CALIB$")
            end_idx = rx_buf.find("\n", idx)
            if end_idx != -1:
                current_state = STATE_BUILD_MAP
                rx_buf = rx_buf[end_idx + 1:]
                log_event("STATE", "Exiting CALIB mode.")
                continue

        # ==========================================================
        # 状态: 校准模式 (CALIB)
        # ==========================================================
        if current_state == STATE_CALIB:
            draw_calib_overlay(img, sample_points)
            if len(rx_buf) > 256:
                rx_buf = rx_buf[-128:]
            continue

        # ==========================================================
        # 状态: 建图模式 (BUILD_MAP)
        # ==========================================================
        if current_state == STATE_BUILD_MAP:
            # 解析 MCU 指令
            req_map = False
            while True:
                idx = rx_buf.find("REQ:MAP")
                if idx != -1:
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx != -1:
                        req_map = True
                        rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]
                        continue
                break

            while True:
                idx = rx_buf.find("OK:MAP")
                if idx != -1:
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx != -1:
                        if committed_result_kind == "map" and committed_map_payload != "":
                            current_state = STATE_TRACKING
                            req_map = False
                            log_event("STATE", "Map confirmed. -> TRACKING")
                        rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]
                        continue
                break

            while True:
                idx = rx_buf.find("ACK:NOMAP")
                if idx != -1:
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx != -1:
                        rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]
                        continue
                break

            # 防止缓冲区溢出
            if len(rx_buf) > 512:
                last_newline = rx_buf.rfind("\n")
                if last_newline != -1:
                    rx_buf = rx_buf[last_newline + 1:]
                else:
                    rx_buf = rx_buf[-128:]

            # --- 核心: 固定网格采样 ---
            grid = sample_and_classify_grid_multi(img, sample_points)

            # 边框校验
            border_valid, fail_count, total_count = validate_border(grid)

            if not border_valid:
                # 检查是否为发车区 (无地图状态)
                player_count = grid.count('@')
                element_count = grid.count('!') + grid.count('$') + grid.count('.')
                if player_count > 0 and element_count == 0:
                    nomap_current_score += 1
                    map_history = []
                    current_map_score = 0
                    if nomap_current_score >= 3:
                        if nomap_current_score > nomap_best_score:
                            nomap_best_score = nomap_current_score
                        if committed_result_kind != "nomap":
                            committed_result_kind = "nomap"
                            committed_map_payload = ""
                            log_event("COMMIT", "No Map State committed.")
                else:
                    log_event("BORDER", "Failed: %d/%d non-wall" % (fail_count, total_count))
                    map_history = []
                    current_map_score = 0
                    nomap_current_score = 0
            else:
                # 有效地图
                nomap_current_score = 0
                map_string = grid_to_map_string(grid)

                # 稳定性检测
                if len(map_history) > 0 and map_history[-1] == map_string:
                    current_map_score += 1
                else:
                    current_map_score = 1

                map_history.append(map_string)
                if len(map_history) > 10:
                    map_history.pop(0)

                if current_map_score >= 3:
                    if current_map_score > best_map_score:
                        best_map = map_string
                        best_map_score = current_map_score
                        log_event("BEST", "Score: %d" % best_map_score)
                    if committed_result_kind != "map" or committed_map_payload != map_string:
                        committed_result_kind = "map"
                        committed_map_payload = map_string
                        log_block("COMMIT", "Map Committed", map_string)

            # 调试绘制
            draw_debug_overlay(img, sample_points, grid)

            # 响应 MCU 地图请求
            if req_map:
                if committed_result_kind == "nomap":
                    uart.write("MAP:NOMAP\n")
                    log_event("SEND", "Sent NOMAP")
                elif committed_result_kind == "map" and committed_map_payload != "":
                    lines = committed_map_payload.replace("\r", "").split("\n")
                    payload_chars = []
                    for r in range(GRID_ROWS):
                        for c in range(GRID_COLS):
                            ch = '-' if r >= len(lines) or c >= len(lines[r]) else lines[r][c]
                            payload_chars.append(ch)
                    packet = "MAP:" + "".join(payload_chars) + "\n"
                    uart.write(packet)
                    log_event("SEND", "Sent map to MCU")
                else:
                    uart.write("MAP:NONE\n")
                    log_event("SEND", "No map ready yet")

        # ==========================================================
        # 状态: 追踪模式 (TRACKING) -- 与《我的方案》等价
        # ==========================================================
        elif current_state == STATE_TRACKING:
            # 解析追踪指令
            while "TRACK:" in rx_buf:
                idx = rx_buf.find("TRACK:")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                payload = rx_buf[idx + 6:end_idx]
                try:
                    parts = payload.split(",")
                    track_r = int(parts[0])
                    track_c = int(parts[1])
                    active_track_target = (track_r, track_c)
                    tracking_pos_history = []
                    log_event("TRACK", "Start: (%d,%d)" % (track_r, track_c))
                except Exception as e:
                    log_event("ERROR", "Parsing TRACK failed: %s" % str(e))
                rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]

            while "CHECK:" in rx_buf:
                idx = rx_buf.find("CHECK:")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                payload = rx_buf[idx + 6:end_idx]
                try:
                    parts = payload.split(",")
                    check_r = int(parts[0])
                    check_c = int(parts[1])
                    pending_check_target = (check_r, check_c)
                    tracking_pos_history = []
                    log_event("CHECK", "Request: (%d,%d)" % (check_r, check_c))
                except Exception as e:
                    log_event("ERROR", "Parsing CHECK failed: %s" % str(e))
                rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]

            while "$CHECK$" in rx_buf:
                idx = rx_buf.find("$CHECK$")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                payload = rx_buf[idx + 7:end_idx]
                try:
                    parts = payload.split(",")
                    check_r = int(parts[0])
                    check_c = int(parts[1])
                    pending_check_target = (check_r, check_c)
                    tracking_pos_history = []
                    log_event("CHECK", "Legacy Request: (%d,%d)" % (check_r, check_c))
                except Exception as e:
                    log_event("ERROR", "Parsing legacy CHECK failed: %s" % str(e))
                rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]

            while "CLEAR_TARGET" in rx_buf:
                idx = rx_buf.find("CLEAR_TARGET")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                active_track_target = None
                tracking_pos_history = []
                log_event("TRACK", "Clear active target.")
                rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]

            while "$DONE$" in rx_buf:
                idx = rx_buf.find("$DONE$")
                end_idx = rx_buf.find("\n", idx)
                if end_idx != -1:
                    pending_check_target = None
                    active_track_target = None
                    tracking_pos_history = []
                    log_event("CHECK", "Legacy Done. Waiting next request.")
                    rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]
                else:
                    break

            if len(rx_buf) > 256:
                last_newline = rx_buf.rfind("\n")
                if last_newline != -1:
                    rx_buf = rx_buf[last_newline + 1:]
                else:
                    rx_buf = rx_buf[-128:]

            # --- 移除 pending_check_target is None 时的 continue 拦截 ---
            # 让视觉端持续寻找小车, 时刻维护 tracking_pos_history

            # 追踪模式下锁定角点 (本方案直接用手动标定的 map_corners)
            if not map_corners:
                log_event("WARN", "Map corners missing.")
                push_abs_diag(ABS_DIAG_MAP_MISSING, abs_diag)
                continue

            xs = [c[0] for c in map_corners]
            ys = [c[1] for c in map_corners]
            x_min, x_max = min(xs), max(xs)
            y_min, y_max = min(ys), max(ys)
            w = int(x_max - x_min)
            h = int(y_max - y_min)

            if w <= 0 or h <= 0:
                log_event("WARN", "Invalid map dimensions.")
                push_abs_diag(ABS_DIAG_DIM_INVALID, abs_diag)
                continue

            roi = (max(0, int(x_min)), max(0, int(y_min)), w, h)

            # 追踪模式: 直接使用双色距离组合查找小车
            detected_blobs = []

            # 仅在 "追踪模式下的小车检测" 这一处, 叠加一个补充绿色阈值(低亮度段),
            # 用于覆盖光照偏暗时偏离主阈值的绿色样本。
            green_blobs = img.find_blobs(
                [CAR_THRESHOLD_PART1_GREEN, CAR_THRESHOLD_PART1_GREEN_TRACK_EXT],
                roi=roi, pixels_threshold=10, area_threshold=10, merge=False)
            blue_blobs = img.find_blobs(
                [CAR_THRESHOLD_PART2_BLUE],
                roi=roi, pixels_threshold=10, area_threshold=10, merge=False)

            best_car_blob = find_best_virtual_car_blob(blue_blobs, green_blobs)
            if best_car_blob:
                detected_blobs.append(best_car_blob)

            centers = find_grid_centers(map_corners)
            if not centers:
                log_event("WARN", "Grid centers calculation failed.")
                push_abs_diag(ABS_DIAG_CENTERS_FAIL, abs_diag)
                continue
            est_cell_w = w / RawGrid_cols
            est_cell_h = h / RawGrid_rows

            # --- 优化: 直接在检测到的 Blob 中寻找最匹配的小车 ---
            car_raw_r = -1
            car_raw_c = -1
            car_idx = -1
            min_dist_sq = float('inf')
            best_blob_cx = -1
            best_blob_cy = -1
            best_blob_rect = None

            # 获取上一帧稳定的小车位置索引, 用于滞回计算
            last_stable_idx = -1
            if len(tracking_pos_history) > 0:
                last_r, last_c = tracking_pos_history[-1]
                last_stable_idx = last_r * RawGrid_cols + last_c

            # 如果没有检测到任何 Car Blob, 直接报告
            if not detected_blobs:
                car_status_flags, car_status_msg = analyze_car_detection_failure(img, roi, green_blobs, blue_blobs)
                update_car_status_diag(car_status_diag, car_status_flags)
                last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
                    last_car_status_flags, last_car_status_tick_ms, car_status_flags, car_status_diag)
                if ENABLE_DEBUG_DIAG:
                    log_event("WARN", car_status_msg)
                tracking_pos_history = []
                continue

            # 遍历所有检测到的 Car Blob (通常只有一个, 但可能有误检)
            for blob in detected_blobs:
                blob_cx, blob_cy = blob.cx(), blob.cy()
                for idx, (cx, cy) in enumerate(centers):
                    dist_sq = (blob_cx - cx)**2 + (blob_cy - cy)**2
                    # 滞回区间 (Hysteresis): 上一帧稳定格子距离打六折, 增加 '吸附力'
                    if idx == last_stable_idx:
                        dist_sq = dist_sq * 0.6
                    limit_dist_sq = (est_cell_w * 0.6)**2 + (est_cell_h * 0.6)**2
                    if dist_sq < limit_dist_sq:
                        if dist_sq < min_dist_sq:
                            min_dist_sq = dist_sq
                            car_idx = idx
                            best_blob_cx = blob_cx
                            best_blob_cy = blob_cy
                            best_blob_rect = blob.rect()
                            car_raw_r = idx // RawGrid_cols
                            car_raw_c = idx % RawGrid_cols

            if car_raw_r < 0 or car_raw_c < 0:
                update_car_status_diag(car_status_diag, CAR_STATUS_OUT_OF_ROI)
                last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
                    last_car_status_flags, last_car_status_tick_ms, CAR_STATUS_OUT_OF_ROI, car_status_diag)
                tracking_pos_history = []
                continue

            car_final_row = car_raw_r
            car_final_col = car_raw_c
            update_car_status_diag(car_status_diag, CAR_STATUS_FOUND)
            last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
                last_car_status_flags, last_car_status_tick_ms, CAR_STATUS_FOUND, car_status_diag)

            if car_idx >= 0:
                cx, cy = centers[car_idx]
                # 连续 VEC 与 find_grid_centers() 共享同一套几何模型,
                # 避免离散 CAR 按四边形中心判格、连续偏差却按包围盒近似计算。
                measured_center = measure_car_global_center(best_blob_cx, best_blob_cy, map_corners)
                if not measured_center:
                    push_abs_diag(ABS_DIAG_UV_FAIL, abs_diag)
                    continue
                car_center_row, car_center_col = measured_center
                abs_conf = estimate_global_measurement_confidence(
                    best_blob_rect, map_corners, car_center_row, car_center_col)
                if ENABLE_DEBUG_LOG and abs_conf > 0.0:
                    last_abs_log_msg, last_abs_log_tick_ms = maybe_log_abs_measurement(
                        last_abs_log_msg, last_abs_log_tick_ms,
                        car_center_row, car_center_col,
                        car_final_row, car_final_col, abs_conf)

                # 确定目标基准点。VEC 严格表示 '目标格中心 - 实测车体中心' 的连续误差:
                # - row = 图像 y 方向
                # - col = 图像 x 方向
                # - 第 0 行/列中心在 1.0 位置, 与 MCU 的 (row+1)/(col+1) 语义一致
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

                # DT 表示本帧测量在串口发出时, 相对于成像完成时刻的年龄(ms)
                frame_dt_raw_ms = time.ticks_diff(time.ticks_ms(), frame_capture_ms)
                if frame_dt_raw_ms < 0:
                    frame_dt_raw_ms = 0

                # 持续发送浮点偏差与原始逐帧时延, 供 MCU 做延迟补偿
                # TGT=-1,-1 表示本帧 VEC 仅相对当前稳定格中心, 不可用于目标驱动的观测器修正
                # 格式: CAR:行,列;VEC:行偏,列偏;TGT:目标行,目标列;DT:原始帧龄ms
                track_output_str = "CAR:%d,%d;VEC:%.2f,%.2f;TGT:%d,%d;DT:%d\n" % (
                    car_final_row, car_final_col, err_row, err_col,
                    target_tag_row, target_tag_col, frame_dt_raw_ms)
                uart_output_str = track_output_str
                if ENABLE_ABS_MEASUREMENT and abs_conf >= ABS_MEASUREMENT_MIN_CONFIDENCE:
                    abs_output_str = build_abs_output(
                        car_center_row, car_center_col,
                        car_final_row, car_final_col,
                        frame_dt_raw_ms, abs_conf)
                    uart_output_str = abs_output_str + track_output_str
                    push_abs_diag(ABS_DIAG_NONE, abs_diag)
                elif ENABLE_ABS_MEASUREMENT:
                    push_abs_diag(ABS_DIAG_CONF_LOW, abs_diag)
                else:
                    push_abs_diag(ABS_DIAG_NONE, abs_diag)
                uart.write(uart_output_str)

            current_pos = (car_final_row, car_final_col)

            if len(tracking_pos_history) > 0 and tracking_pos_history[-1] == current_pos:
                tracking_pos_history.append(current_pos)
                if len(tracking_pos_history) > 10:
                    tracking_pos_history = tracking_pos_history[-10:]
            else:
                tracking_pos_history = [current_pos]

            # 持续维护稳定的坐标历史
            if len(tracking_pos_history) >= 3:
                # 只有在有 pending_check_target 时才触发回复
                if pending_check_target is not None:
                    expected_r, expected_c = pending_check_target
                    if car_final_row == expected_r and car_final_col == expected_c:
                        uart.write("$MATCH$\n")
                        log_event("CHECK", "Position MATCH: (%d,%d)" % (expected_r, expected_c))
                    else:
                        uart.write("$MISMATCH$%d,%d\n" % (car_final_row, car_final_col))
                        log_event("CHECK", "Position MISMATCH: expected(%d,%d) stable(%d,%d)" %
                                  (expected_r, expected_c, car_final_row, car_final_col))
                    pending_check_target = None
                    # 注意: 回复后不清除历史, 下一次 check 可瞬间回复

            if ENABLE_DEBUG_DRAW:
                draw_map_debug_overlays(
                    img,
                    map_gray_corners,
                    map_inner_corners,
                    map_blue_outer_corners,
                    map_corners
                )
