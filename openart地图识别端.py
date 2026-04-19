import sensor, image, time, math
from machine import UART

sensor.reset()  # 重置摄像头，恢复默认配置
sensor.set_pixformat(sensor.RGB565)  # 可改为 sensor.GRAYSCALE / sensor.BAYER / sensor.YUV422
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_whitebal(False)  # True/False；若 False 可追加 rgb_gain_db=(r,g,b) 手动设增益
sensor.set_auto_exposure(False, exposure_us=500)  # True/False；若 False 可改 exposure_us=任意整数微秒
sensor.set_auto_gain(False)  # True/False；若 False 可追加 gain_db=任意浮点增益值
sensor.skip_frames(time=2000)  # time=毫秒 或 n=帧数；可改任意正整数
# sensor.set_vflip(True)  # True/False；可改
# time.sleep_ms(100)  # 等待配置完毕
# sensor.set_hmirror(True)  # True/False；可改
# time.sleep_ms(100)  #

uart = UART(12,baudrate=115200)

def log_event(tag, message):
    print("[%s] %s" % (tag, message))

def log_block(tag, title, body):
    print("[%s] %s" % (tag, title))
    print(body)

def build_log_summary(committed_kind, real_current, real_best, nomap_current, nomap_best):
    kind = committed_kind if committed_kind else "none"
    return "kind=%s | real_current=%d | real_best=%d | nomap_current=%d | nomap_best=%d" % (
        kind, real_current, real_best, nomap_current, nomap_best
    )

# 颜色阈值配置 (Updated from 寻找色块 调试版.py)
# 1=TNT, 2=Box, 4=Dest, 8=Car
RED_THRESHOLD =  (0, 100, 45, 127, -33, 127)      # 红色(TNT)
YELLOW_THRESHOLD = (65, 100, 127, -50, 38, 127)    # 黄色(箱子)准确的
LA_PINK_THRESHOLD = (0, 100, 90, 127, -128, -56)   #目的地
CAR_THRESHOLD = (70, 100, -128, -33, -128, 127)    # 小车(淡蓝/淡绿)和黄色箱子
CAR_THRESHOLD_PART1_GREEN = (65, 100, -128, -57, -128, 127)
CAR_THRESHOLD_PART2_BLUE = (65, 100, -128, -25, -59, 0)# (69, 100, -128, -14, -64, -12)
ground_threshold = (0, 100, -128, 127, -128, -70) # 地面阈值 (原有)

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

def check_color_in_threshold(l, a, b, threshold):
    """检查 LAB 值是否在阈值范围内"""
    # OpenMV 阈值格式: (L_min, L_max, A_min, A_max, B_min, B_max)
    if not threshold or len(threshold) != 6:
        return False
    l_min, l_max, a_min, a_max, b_min, b_max = threshold

    # 处理可能的阈值反转情况 (虽然通常应该是 min < max)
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
    decision_source = "none"

    # ==========================================================
    # 方案 1：灰度边框检测 (作为基准和干扰过滤器)
    # ==========================================================
    img_gray = img.copy()
    img_gray = img_gray.to_grayscale(True)
    THRESHOLD = [(100, 255)]
    img_gray.binary(THRESHOLD)
    img_gray.close(2)
    img_gray.erode(1)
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
                blue_quad = expand_inner_quad_to_outer(
                    inner_quad,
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

    current_state = STATE_FIND_MAP

    # 状态数据
    map_history = []
    stable_map = ""
    map_corners = None
    rx_buf = ""
    pending_check_target = None
    active_track_target = None
    tracking_pos_history = []
    last_car_neighbor_diag = ""
    last_abs_log_msg = ""
    last_abs_log_tick_ms = 0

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

    while True:
        clock.tick()
        img = sensor.snapshot()#.lens_corr(strength = 1.3) # 获取当前图像
        frame_capture_ms = time.ticks_ms()

        # ==========================================================
        # 统一处理 UART 接收缓冲区
        # ==========================================================
        if uart.any():
            data = uart.read()
            try:
                rx_buf += data.decode()
            except:
                pass

        if current_state == STATE_FIND_MAP:
            # 接收并处理强制重置寻图指令
            if "$REMAP$" in rx_buf:
                idx = rx_buf.find("$REMAP$")
                end_idx = rx_buf.find("\n", idx)
                if end_idx != -1:
                    map_corners = None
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
                    rx_buf = rx_buf[end_idx+1:]
                    log_event("RESET", "REMAP requested by MCU. Resetting Find Map Mode.")
                    continue

            # 解析 MCU 的地图请求和确认指令
            req_map = False
            while True:
                idx = rx_buf.find("REQ:MAP")
                if idx != -1:
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx != -1:
                        req_map = True
                        rx_buf = rx_buf[:idx] + rx_buf[end_idx+1:]
                        continue
                break

            while True:
                idx = rx_buf.find("ACK:NOMAP")
                if idx != -1:
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx != -1:
                        log_event("STATE", "MCU acknowledged NOMAP. Staying in Find Map Mode.")
                        rx_buf = rx_buf[:idx] + rx_buf[end_idx+1:]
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
                            log_event("STATE", "Map confirmed by MCU via OK:MAP. Switching to Tracking Mode.")
                        else:
                            log_event("WARN", "Received OK:MAP without committed map. Ignored.")
                        rx_buf = rx_buf[:idx] + rx_buf[end_idx+1:]
                        continue
                break

            # 防止缓冲区堆积导致溢出或处理变慢
            if len(rx_buf) > 512:
                last_newline = rx_buf.rfind("\n")
                if last_newline != -1:
                    rx_buf = rx_buf[last_newline+1:]
                else:
                    rx_buf = rx_buf[-128:]

            # 1. 寻找地图边框
            corners, corners_debug = find_map_corners(img)

            if corners:
                map_corners = corners # 保存边框供后续使用

                # 可视化边框
                for i in range(4):
                    x1, y1 = corners[i]
                    x2, y2 = corners[(i + 1) % 4]
                    img.draw_line(x1, y1, x2, y2, color=(255, 255, 255), thickness=1)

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
                car_blobs = []

                green_blobs = img.find_blobs([CAR_THRESHOLD_PART1_GREEN], roi=search_roi, pixels_threshold=10, area_threshold=10, merge=False)
                for b in green_blobs:
                    img.draw_string(b.x(), b.y() + 10, "G", color=(255, 255, 255))

                blue_blobs = img.find_blobs([CAR_THRESHOLD_PART2_BLUE], roi=search_roi, pixels_threshold=10, area_threshold=10, merge=False)
                for b in blue_blobs:
                    img.draw_string(b.x(), b.y() - 10, "B", color=(255, 255, 255))

                for bb in blue_blobs:
                    for gb in green_blobs:
                        # 计算两者的中心距离平方
                        dist_sq = (bb.cx() - gb.cx())**2 + (bb.cy() - gb.cy())**2

                        # 判断距离是否在合理范围内
                        # 由于两个色块是上下/左右紧挨着的，它们的中心距离大约是它们宽/高的平均值
                        limit_dist_sq = (max(bb.w(), bb.h()) * 1.5) ** 2

                        if dist_sq < limit_dist_sq:
                            # 计算合并后的中心点
                            car_cx = (bb.cx() + gb.cx()) // 2
                            car_cy = (bb.cy() + gb.cy()) // 2

                            # 计算合并后的包围盒
                            car_x = min(bb.x(), gb.x())
                            car_y = min(bb.y(), gb.y())
                            car_w = max(bb.x() + bb.w(), gb.x() + gb.w()) - car_x
                            car_h = max(bb.y() + bb.h(), gb.y() + gb.h()) - car_y

                            # 画出合并后的粗红框和十字
                            img.draw_rectangle(car_x, car_y, car_w, car_h, color=(255, 0, 0), thickness=3)
                            # img.draw_cross(car_cx, car_cy, color=(255, 0, 0))
                            #img.draw_string(car_x, car_y - 20, "CAR (Combined)", color=(255, 0, 0), scale=2)

                            # 构造一个虚拟的 Blob 对象，代表合并后的小车
                            class VirtualCarBlob:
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
                                def code(self): return 8 # 后备兼容

                            car_blobs.append(VirtualCarBlob(car_cx, car_cy, car_x, car_y, car_w, car_h))
                            break # 一个蓝色块只匹配一个绿色块

                # 将确认的小车加入总列表
                detected_blobs.extend(car_blobs)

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
                                    # 兼容独立小车检测逻辑新增的 code_value 属性
                                    code = getattr(blob, 'code_value', blob.code())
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
                                            # 兼容独立小车检测逻辑新增的 code_value 属性
                                            code = getattr(blob, 'code_value', blob.code())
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

                    if DEBUG_CAR_NEIGHBOR_DIAG and car_raw_r >= 0 and car_raw_c >= 0:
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

                            if nomap_current_score >= 3:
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
                        else:
                            log_event("WARN", "Border validation failed (not all '#'). Resetting corners.")
                            # 丢弃当前角点和历史记录，促使程序下一帧重新寻找地图边框
                            map_corners = None
                            map_history = []
                            current_map_score = 0
                            nomap_current_score = 0
                            nomap_ready = False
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

                #draw_grid(img, map_corners, RawGrid_rows, RawGrid_cols)

        elif current_state == STATE_TRACKING:
            # 检查是否有重置指令
            if "$REMAP$" in rx_buf:
                idx = rx_buf.find("$REMAP$")
                end_idx = rx_buf.find("\n", idx)
                if end_idx != -1:
                    current_state = STATE_FIND_MAP
                    map_corners = None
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
                    log_event("RESET", "REMAP requested by MCU. Switching to Find Map Mode.")
                    rx_buf = rx_buf[end_idx+1:]
                    continue

            while "TRACK:" in rx_buf:
                idx = rx_buf.find("TRACK:")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                payload = rx_buf[idx+6:end_idx]
                try:
                    parts = payload.split(",")
                    track_r = int(parts[0])
                    track_c = int(parts[1])
                    active_track_target = (track_r, track_c)
                    tracking_pos_history = []
                    log_event("TRACK", "Start: (%d,%d)" % (track_r, track_c))
                except Exception as e:
                    log_event("ERROR", "Parsing TRACK failed: %s" % str(e))
                rx_buf = rx_buf[:idx] + rx_buf[end_idx+1:]

            while "CHECK:" in rx_buf:
                idx = rx_buf.find("CHECK:")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                payload = rx_buf[idx+6:end_idx]
                try:
                    parts = payload.split(",")
                    check_r = int(parts[0])
                    check_c = int(parts[1])
                    pending_check_target = (check_r, check_c)
                    tracking_pos_history = []
                    log_event("CHECK", "Request: (%d,%d)" % (check_r, check_c))
                except Exception as e:
                    log_event("ERROR", "Parsing CHECK failed: %s" % str(e))
                rx_buf = rx_buf[:idx] + rx_buf[end_idx+1:]

            while "$CHECK$" in rx_buf:
                idx = rx_buf.find("$CHECK$")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                payload = rx_buf[idx+7:end_idx]
                try:
                    parts = payload.split(",")
                    check_r = int(parts[0])
                    check_c = int(parts[1])
                    pending_check_target = (check_r, check_c)
                    tracking_pos_history = []
                    log_event("CHECK", "Legacy Request: (%d,%d)" % (check_r, check_c))
                except Exception as e:
                    log_event("ERROR", "Parsing legacy CHECK failed: %s" % str(e))
                rx_buf = rx_buf[:idx] + rx_buf[end_idx+1:]

            while "CLEAR_TARGET" in rx_buf:
                idx = rx_buf.find("CLEAR_TARGET")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                active_track_target = None
                tracking_pos_history = []
                log_event("TRACK", "Clear active target.")
                rx_buf = rx_buf[:idx] + rx_buf[end_idx+1:]

            while "$DONE$" in rx_buf:
                idx = rx_buf.find("$DONE$")
                end_idx = rx_buf.find("\n", idx)
                if end_idx != -1:
                    pending_check_target = None
                    active_track_target = None
                    tracking_pos_history = []
                    log_event("CHECK", "Legacy Done. Waiting next request.")
                    rx_buf = rx_buf[:idx] + rx_buf[end_idx+1:]
                else:
                    break

            if len(rx_buf) > 256:
                last_newline = rx_buf.rfind("\n")
                if last_newline != -1:
                    rx_buf = rx_buf[last_newline+1:]
                else:
                    rx_buf = rx_buf[-128:]

            # --- 移除 pending_check_target is None 时的 continue 拦截 ---
            # 让视觉端持续寻找小车，时刻维护 tracking_pos_history

            # 追踪模式下锁定角点，不再每帧重新寻找
            if not map_corners:
                log_event("WARN", "Map corners missing.")
                continue

            for i in range(4):
                p1 = map_corners[i]
                p2 = map_corners[(i+1)%4]
                img.draw_line(p1[0], p1[1], p2[0], p2[1], color=(255, 255, 255), thickness=1)
            #draw_grid(img, map_corners, RawGrid_rows, RawGrid_cols)

            xs = [c[0] for c in map_corners]
            ys = [c[1] for c in map_corners]
            x_min, x_max = min(xs), max(xs)
            y_min, y_max = min(ys), max(ys)
            w = int(x_max - x_min)
            h = int(y_max - y_min)

            if w <= 0 or h <= 0:
                log_event("WARN", "Invalid map dimensions.")
                continue

            roi = (max(0, int(x_min)), max(0, int(y_min)), w, h)

            # 追踪模式：直接使用双色距离组合查找小车
            detected_blobs = []

            green_blobs = img.find_blobs([CAR_THRESHOLD_PART1_GREEN], roi=roi, pixels_threshold=10, area_threshold=10, merge=False)
            for b in green_blobs:
                img.draw_string(b.x(), b.y() + 10, "G", color=(255, 255, 255))

            blue_blobs = img.find_blobs([CAR_THRESHOLD_PART2_BLUE], roi=roi, pixels_threshold=10, area_threshold=10, merge=False)
            for b in blue_blobs:
                img.draw_string(b.x(), b.y() - 10, "B", color=(255, 255, 255))

            for bb in blue_blobs:
                for gb in green_blobs:
                    dist_sq = (bb.cx() - gb.cx())**2 + (bb.cy() - gb.cy())**2
                    limit_dist_sq = (max(bb.w(), bb.h()) * 1.5) ** 2

                    if dist_sq < limit_dist_sq:
                        car_cx = (bb.cx() + gb.cx()) // 2
                        car_cy = (bb.cy() + gb.cy()) // 2
                        car_x = min(bb.x(), gb.x())
                        car_y = min(bb.y(), gb.y())
                        car_w = max(bb.x() + bb.w(), gb.x() + gb.w()) - car_x
                        car_h = max(bb.y() + bb.h(), gb.y() + gb.h()) - car_y

                        # img.draw_rectangle(car_x, car_y, car_w, car_h, color=(255, 0, 0), thickness=3)
                        # img.draw_cross(car_cx, car_cy, color=(255, 0, 0))
                        #img.draw_string(car_x, car_y - 20, "CAR (Combined)", color=(255, 0, 0), scale=2)

                        class VirtualCarBlob:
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

                        detected_blobs.append(VirtualCarBlob(car_cx, car_cy, car_x, car_y, car_w, car_h))
                        break

            centers = find_grid_centers(map_corners)
            if not centers:
                log_event("WARN", "Grid centers calculation failed.")
                continue
            est_cell_w = w / RawGrid_cols
            est_cell_h = h / RawGrid_rows

            # --- 优化：直接在检测到的 Blob 中寻找最匹配的小车 ---
            car_raw_r = -1
            car_raw_c = -1
            car_idx = -1
            min_dist_sq = float('inf')
            best_blob_cx = -1
            best_blob_cy = -1
            best_blob_rect = None

            # 获取上一帧稳定的小车位置索引，用于滞回计算
            last_stable_idx = -1
            if len(tracking_pos_history) > 0:
                last_r, last_c = tracking_pos_history[-1]
                last_stable_idx = last_r * RawGrid_cols + last_c

            # 如果没有检测到任何 Car Blob，直接报告
            if not detected_blobs:
                 log_event("WARN", "No car blobs detected. Check thresholds if this persists.")
                 # 如果没有识别到小车，清空历史并重置
                 tracking_pos_history = []
                 continue

            # 遍历所有检测到的 Car Blob (通常只有一个，但可能有误检)
            for blob in detected_blobs:
                blob_cx, blob_cy = blob.cx(), blob.cy()

                # 在所有 Grid Center 中寻找距离最近的那个
                for idx, (cx, cy) in enumerate(centers):
                    # 计算欧氏距离平方 (避免开方，更快)
                    dist_sq = (blob_cx - cx)**2 + (blob_cy - cy)**2

                    # 滞回区间（Hysteresis）处理：
                    # 如果这个网格是上一帧小车所在的网格，给它一个距离折扣，
                    # 使得小车中心点在边界抖动时，更倾向于保持在原网格，避免来回横跳。
                    if idx == last_stable_idx:
                        dist_sq = dist_sq * 0.6  # 距离打六折，增加原格子的“吸附力”

                    # 阈值判定：必须在“合理范围”内 (例如格子宽/高的 60%)
                    # 避免把远处的噪声误认为是小车
                    limit_dist_sq = (est_cell_w * 0.6)**2 + (est_cell_h * 0.6)**2

                    if dist_sq < limit_dist_sq:
                        if dist_sq < min_dist_sq:
                            min_dist_sq = dist_sq
                            car_idx = idx
                            best_blob_cx = blob_cx
                            best_blob_cy = blob_cy
                            best_blob_rect = blob.rect()
                            # 反算行列
                            car_raw_r = idx // RawGrid_cols
                            car_raw_c = idx % RawGrid_cols

            if car_raw_r < 0 or car_raw_c < 0:
                tracking_pos_history = []
                # print("Warning: Car blobs found but not near any grid center!")
                # Debug: 打印 Blob 位置和最近的 Grid Center 距离
                # for b in detected_blobs:
                #     print("  Blob at (%d, %d)" % (b.cx(), b.cy()))
                continue

            car_final_row = car_raw_r
            car_final_col = car_raw_c

            if car_idx >= 0:
                cx, cy = centers[car_idx]
                img.draw_string(cx, cy, "%d,%d" % (car_final_row, car_final_col), color=(0,0,0))

                # 连续 VEC 与 find_grid_centers() 共享同一套几何模型，
                # 避免离散 CAR 按四边形中心判格、连续偏差却按包围盒近似计算。
                measured_center = measure_car_global_center(best_blob_cx, best_blob_cy, map_corners)
                if not measured_center:
                    continue
                car_center_row, car_center_col = measured_center
                abs_conf = estimate_global_measurement_confidence(
                    best_blob_rect, map_corners, car_center_row, car_center_col)
                if abs_conf > 0.0:
                    last_abs_log_msg, last_abs_log_tick_ms = maybe_log_abs_measurement(
                        last_abs_log_msg, last_abs_log_tick_ms,
                        car_center_row, car_center_col,
                        car_final_row, car_final_col, abs_conf)

                # 确定偏差计算的基准点。
                # VEC 严格表示“目标格中心 - 实测车体中心”的连续误差：
                # - row = 图像 y 方向
                # - col = 图像 x 方向
                # - 第 0 行/列中心在 1.0 位置，与 MCU 的 (row + 1)/(col + 1) 语义一致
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

                # DT 表示本帧测量在串口发出时，相对于成像完成时刻的年龄(ms)。
                frame_dt_raw_ms = time.ticks_diff(time.ticks_ms(), frame_capture_ms)
                if frame_dt_raw_ms < 0:
                    frame_dt_raw_ms = 0

                # 持续发送浮点偏差与原始逐帧时延，供 MCU 做延迟补偿。
                # TGT=-1,-1 表示本帧 VEC 仅相对当前稳定格中心，不可用于目标驱动的观测器修正。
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
                uart.write(uart_output_str)

            current_pos = (car_final_row, car_final_col)
            # Debug: Print current detected position to check stability
            # print("Tracking: %s" % str(current_pos))

            if len(tracking_pos_history) > 0 and tracking_pos_history[-1] == current_pos:
                tracking_pos_history.append(current_pos)
                if len(tracking_pos_history) > 10:  # 防止内存泄漏
                    tracking_pos_history = tracking_pos_history[-10:]
            else:
                if len(tracking_pos_history) > 0:
                     # print("Stability Reset: %s -> %s" % (str(tracking_pos_history[-1]), str(current_pos)))
                     pass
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
                    # 注意：回复后不清除历史，这样下一次 check 可以瞬间回复


        #print(f"FPS: {clock.fps()}")
