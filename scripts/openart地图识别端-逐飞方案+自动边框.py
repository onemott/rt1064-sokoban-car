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
# 是否启用调试可视化绘制 (关闭后可看到原始画面，方便调阈值；手动切换 True/False)
ENABLE_DEBUG_DRAW = False
# 是否在边框确认瞬间单独打印四角点坐标 (调参/标定时打开)
ENABLE_CORNER_PRINT = True

# ============ 手动标定参数 ============
# 地图区域左上角坐标 (像素)
MAP_ORIGIN_X = 62
MAP_ORIGIN_Y = 40
# 地图区域宽度和高度 (像素)
MAP_WIDTH = 190
MAP_HEIGHT = 160

# ==========================================================
# 网格配置
# ==========================================================
GRID_ROWS = 12
GRID_COLS = 16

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
# 颜色分类核心函数
# ==========================================================
def classify_pixel_rgb(r, g, b):
    """基于 RGB 值判断元素类型，返回对应字符。"""
    # 暗像素早退：平均亮度很低的像素直接判为墙体
    # (真正的地面/箱子/角色/目标都比较亮)
    avg_brightness = (r + g + b) // 3
    if avg_brightness < 90:
        return '#'
    if b > 200 and b > r + 80 and b > g + 80:
        if r > 150 and g < 80:
            return '.'
        return '-'
    if r > 200 and r > g + 100 and r > b + 80:
        return '!'
    if g > 100 and g > r + 60 and g > b + 60:
        return '@'
    if g > 100 and r > 80 and b < 80 and (r + g) > 200:
        return '$'
    if r > 150 and b > 150 and g < 80:
        return '.'
    avg = (r + g + b) // 3
    deviation = abs(r - avg) + abs(g - avg) + abs(b - avg)
    if deviation < 60:
        return '#'
    return '#'


def classify_pixel_hsv(r, g, b):
    """基于 HSV 颜色模型辅助分类，增强光照鲁棒性。"""
    max_c = max(r, g, b)
    min_c = min(r, g, b)
    delta = max_c - min_c
    v = max_c

    if max_c == 0 or delta == 0:
        return '#'

    s = (delta * 255) // max_c

    if max_c == r:
        h = 60 * ((g - b) * 100 // delta) // 100
    elif max_c == g:
        h = 60 * (200 + (b - r) * 100 // delta) // 100
    else:
        h = 60 * (400 + (r - g) * 100 // delta) // 100
    if h < 0:
        h += 360

    if s < 50:
        return '#'
    if 200 <= h <= 260 and s > 100:
        if v > 150:
            return '-'
    if (h <= 20 or h >= 340) and s > 100:
        if v > 180:
            return '!'
    if 80 <= h <= 160 and s > 100:
        if v > 80:
            return '@'
    if 40 <= h <= 90 and s > 80:
        if r > 80 and g > 100:
            return '$'
    if 270 <= h <= 340 and s > 80:
        if r > 120 and b > 120:
            return '.'
    return '#'


# ==========================================================
# LAB 颜色空间分类 (主路径)
# ==========================================================
# 阈值参考自 'openart地图识别端 copy.py' (已在实机验证):
#   GROUND    -  (0,  100, -128, 127, -128,  -70)   蓝色地面
#   PINK      .  (0,  100,   90, 127, -128,  -56)   紫红目的地
#   RED/TNT   !  (0,  100,   45, 127,  -33,  127)   红色炸弹
#   YELLOW    $  (65, 100,  -50, 127,   38,  127)   黄色箱子 (修正参考文件里的 min/max 笔误)
#   CAR GREEN @  (65, 100, -128, -57, -128,  127)   小车绿色
#   CAR BLUE  @  (65, 100, -128, -25,  -59,    0)   小车蓝色 (与地面蓝不重叠: b 分界线 -70 / -59)
# 小车同时有蓝/绿两种样子, 任一命中均归为 '@'。
LAB_GROUND_TH    = (0,   100, -128,  127, -128,  -70)
LAB_PINK_TH      = (0,   100,   90,  127, -128,  -56)
LAB_RED_TH       = (0,   100,   45,  127,  -33,  127)
LAB_YELLOW_TH    = (65,  100,  -50,  127,   38,  127)
LAB_CAR_GREEN_TH = (65,  100, -128,  -57, -128,  127)
LAB_CAR_BLUE_TH  = (65,  100, -128,  -25,  -59,    0)


def _lab_in(l, a, b, th):
    """判断 LAB 是否落在 6 元组阈值内。"""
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
    """主分类入口: RGB 转 LAB 后由 classify_pixel_lab 判定。
    RGB/HSV 版本保留为历史备份, 便于回退对比, 当前不参与主路径。
    """
    lab = image.rgb_to_lab((r, g, b))
    return classify_pixel_lab(lab[0], lab[1], lab[2])

# ==========================================================
# 网格采样点计算 (基于手动标定矩形 - fallback)
# ==========================================================
def compute_grid_sample_points():
    """
    基于手动标定参数计算 GRID_ROWS x GRID_COLS 个采样点坐标。
    每个格子中心为采样点，返回列表 [(x, y), ...], 按行优先排列。
    作为自动检测失败时的 fallback。
    """
    cell_w = MAP_WIDTH / GRID_COLS
    cell_h = MAP_HEIGHT / GRID_ROWS
    points = []
    for r in range(GRID_ROWS):
        cy = int(MAP_ORIGIN_Y + (r + 0.5) * cell_h)
        for c in range(GRID_COLS):
            cx = int(MAP_ORIGIN_X + (c + 0.5) * cell_w)
            points.append((cx, cy))
    return points

# ==========================================================
# 自动边框检测 (与参考文件一致的实现)
# ==========================================================
# 地面蓝色阈值 (LAB 空间)
ground_threshold = (0, 100, -128, 127, -128, -70)

# 边框检测参数
CORNER_STABLE_FRAMES = 5          # 连续稳定帧数阈值
CORNER_STABLE_TOLERANCE = 8       # 角点偏差容许 (像素)
AUTO_BORDER_FALLBACK_FRAMES = 30  # 超过此帧数未找到边框则回退手动参数

# 是否启用手动标定参数回退 (设为 False 可单独测试自动边框检测效果)
ENABLE_MANUAL_FALLBACK = False


def rect_to_corners(rect):
    """将 (x, y, w, h) 转成四角点 [TL, TR, BR, BL]。"""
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


def average_two_quads(quad_a, quad_b):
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
    内部区域对应 (GRID_COLS-2)x(GRID_ROWS-2)，外框对应 GRID_COLSxGRID_ROWS。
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


def find_map_corners(img):
    """
    寻找地图的最大边框，并返回四个角点坐标。
    综合使用"灰度边框检测"和"蓝色地面内推"，互相校验并取可信结果。
    返回: corners (四角点列表) 或 None。
    corners: [(x1,y1), (x2,y2), (x3,y3), (x4,y4)] (左上, 右上, 右下, 左下)
    """
    gray_rect = None
    gray_quad = None
    blue_rect = None
    blue_quad = None
    decision_source = "none"

    # ==========================================================
    # 方案 1：灰度边框检测
    # ==========================================================
    img_gray = img.copy()
    img_gray = img_gray.to_grayscale(True)
    img_gray.binary([(85, 255)])
    img_gray.close(2)
    gray_blobs = img_gray.find_blobs([(255, 255)], pixels_threshold=2000,
                                     area_threshold=2000, merge=True)
    if gray_blobs:
        max_gray_blob = max(gray_blobs, key=lambda b: b.rect()[2] * b.rect()[3])
        gray_rect = max_gray_blob.rect()
        gray_quad = clip_quad(extract_quad_from_binary(img_gray, gray_rect),
                              img.width(), img.height())

    # ==========================================================
    # 方案 2：蓝色地面内推法 (并基于"灰墙包裹"进行严苛过滤)
    # ==========================================================
    blue_blobs = img.find_blobs([ground_threshold], pixels_threshold=500,
                                area_threshold=500, merge=True)
    if blue_blobs:
        valid_blue_blobs = []

        for b in blue_blobs:
            bx, by, bw, bh = b.rect()
            # 条件 A：长宽比必须接近内部地图理论比例
            ratio = bw / bh if bh > 0 else 0
            if ratio < 0.8 or ratio > 2.0:
                continue

            # 条件 B："灰墙包裹校验" - 外围必须存在灰墙
            pad = 10
            top_roi = (max(0, bx), max(0, by - pad), min(img.width()-bx, bw), pad)
            bottom_roi = (max(0, bx), min(img.height()-pad, by + bh), min(img.width()-bx, bw), pad)
            left_roi = (max(0, bx - pad), max(0, by), pad, min(img.height()-by, bh))
            right_roi = (min(img.width()-pad, bx + bw), max(0, by), pad, min(img.height()-by, bh))

            valid_edges = 0
            for roi in [top_roi, bottom_roi, left_roi, right_roi]:
                stats = img.get_statistics(roi=roi)
                if stats.l_mean() > 50:
                    valid_edges += 1

            # 至少 3 个方向被灰墙包裹
            if valid_edges >= 3:
                valid_blue_blobs.append(b)

        # 后备: 用灰度大框过滤
        if not valid_blue_blobs and gray_rect:
            gx, gy, gw, gh = gray_rect
            for b in blue_blobs:
                if gx <= b.cx() <= gx + gw and gy <= b.cy() <= gy + gh:
                    valid_blue_blobs.append(b)

        # 兆底: 取最大的
        if not valid_blue_blobs and blue_blobs:
            valid_blue_blobs.append(max(blue_blobs, key=lambda b: b.pixels()))

        if valid_blue_blobs:
            x_min = min([b.x() for b in valid_blue_blobs])
            y_min = min([b.y() for b in valid_blue_blobs])
            x_max = max([b.x() + b.w() for b in valid_blue_blobs])
            y_max = max([b.y() + b.h() for b in valid_blue_blobs])

            inner_w = x_max - x_min
            inner_h = y_max - y_min

            cols_inner = GRID_COLS - 2
            rows_inner = GRID_ROWS - 2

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
                    blue_inner_quad, cols_inner, rows_inner,
                    img.width(), img.height()
                )

    # ==========================================================
    # 方案仲裁与融合
    # ==========================================================
    final_quad = None
    TARGET_RATIO = GRID_COLS / GRID_ROWS  # 16/12 = 1.333

    # 四边形优先，缺失时退回矩形四角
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

        # 检查两者差异是否在合理范围内 (15%)
        dx = abs(gx - bx)
        dy = abs(gy - by)
        dw = abs(gw - bw)
        dh = abs(gh - bh)
        is_similar = (dx < img.width()*0.15 and dy < img.height()*0.15 and
                      dw < img.width()*0.15 and dh < img.height()*0.15)

        if is_similar:
            # 两者相近时做角点级融合
            final_quad = average_two_quads(gray_quad, blue_quad)
            decision_source = "fused_quad"
        else:
            # 差异较大时，谁更接近理论比例就选谁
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
        log_event("BORDER", "src=%s quad=(%d,%d)-(%d,%d)-(%d,%d)-(%d,%d)" % (
            decision_source,
            final_quad[0][0], final_quad[0][1], final_quad[1][0], final_quad[1][1],
            final_quad[2][0], final_quad[2][1], final_quad[3][0], final_quad[3][1]))
        return final_quad

    return None


# ==========================================================
# 基于四角点的双线性插值采样点计算
# ==========================================================
def compute_grid_sample_points_from_corners(corners):
    """
    基于四角点通过双线性插值计算 GRID_ROWS x GRID_COLS 个采样点。
    corners: [TL, TR, BR, BL] 各为 (x, y) 元组。
    支持非规则矩形（透视变形）。
    返回 [(x, y), ...] 按行优先排列。
    """
    tl, tr, br, bl = corners
    points = []
    for r in range(GRID_ROWS):
        v = (r + 0.5) / GRID_ROWS
        for c in range(GRID_COLS):
            u = (c + 0.5) / GRID_COLS
            # 双线性插值
            top_x = tl[0] + (tr[0] - tl[0]) * u
            top_y = tl[1] + (tr[1] - tl[1]) * u
            bottom_x = bl[0] + (br[0] - bl[0]) * u
            bottom_y = bl[1] + (br[1] - bl[1]) * u
            px = top_x + (bottom_x - top_x) * v
            py = top_y + (bottom_y - top_y) * v
            points.append((int(px), int(py)))
    return points


# ==========================================================
# 边框稳定性验证
# ==========================================================
def average_quad_history(history):
    """
    对历史 quad 记录求平均，平滑角点抖动。
    history: [quad, quad, ...] 其中每个 quad 是 [(x,y), (x,y), (x,y), (x,y)]。
    返回平均后的 quad。
    """
    n = len(history)
    if n == 0:
        return None
    avg = [(0, 0), (0, 0), (0, 0), (0, 0)]
    for quad in history:
        for i in range(4):
            avg[i] = (avg[i][0] + quad[i][0], avg[i][1] + quad[i][1])
    return [(avg[i][0] // n, avg[i][1] // n) for i in range(4)]


def check_quad_stability(history, new_quad, tolerance=CORNER_STABLE_TOLERANCE):
    """
    检查新检测到的 quad 是否与历史记录一致（角点偏差在容许范围内）。
    返回 True 表示稳定。
    """
    if len(history) == 0:
        return True  # 第一帧直接接受
    avg = average_quad_history(history)
    if avg is None:
        return True
    for i in range(4):
        if (abs(new_quad[i][0] - avg[i][0]) > tolerance or
            abs(new_quad[i][1] - avg[i][1]) > tolerance):
            return False
    return True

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
def draw_debug_overlay(img, sample_points, grid):
    """在图像上绘制采样网格和识别结果。"""
    if not ENABLE_DEBUG_DRAW:
        return
    # 绘制地图区域边框 (优先用自动检测的 quad)
    if map_corners and len(map_corners) == 4:
        for i in range(4):
            x1, y1 = map_corners[i]
            x2, y2 = map_corners[(i + 1) % 4]
            img.draw_line(int(x1), int(y1), int(x2), int(y2),
                          color=(255, 255, 255), thickness=2)
    else:
        img.draw_rectangle(MAP_ORIGIN_X, MAP_ORIGIN_Y, MAP_WIDTH, MAP_HEIGHT,
                           color=(255, 255, 255), thickness=2)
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
    """校准模式下绘制网格和采样点，辅助调整标定参数。"""
    if not ENABLE_DEBUG_DRAW:
        return
    # 绘制外框
    img.draw_rectangle(MAP_ORIGIN_X, MAP_ORIGIN_Y, MAP_WIDTH, MAP_HEIGHT,
                       color=(0, 255, 255), thickness=2)
    # 绘制网格线
    cell_w = MAP_WIDTH / GRID_COLS
    cell_h = MAP_HEIGHT / GRID_ROWS
    for c in range(1, GRID_COLS):
        x = int(MAP_ORIGIN_X + c * cell_w)
        img.draw_line(x, MAP_ORIGIN_Y, x, MAP_ORIGIN_Y + MAP_HEIGHT,
                      color=(0, 255, 255), thickness=1)
    for r in range(1, GRID_ROWS):
        y = int(MAP_ORIGIN_Y + r * cell_h)
        img.draw_line(MAP_ORIGIN_X, y, MAP_ORIGIN_X + MAP_WIDTH, y,
                      color=(0, 255, 255), thickness=1)
    # 绘制采样点
    for px, py in sample_points:
        img.draw_cross(px, py, color=(255, 255, 0), size=2, thickness=1)
    # 显示参数
    img.draw_string(2, 2, "CALIB MODE", color=(0, 255, 255), scale=2)
    img.draw_string(2, 20, "X:%d Y:%d W:%d H:%d" % (
        MAP_ORIGIN_X, MAP_ORIGIN_Y, MAP_WIDTH, MAP_HEIGHT),
        color=(255, 255, 255), scale=1)

# ==========================================================
# 主程序
# ==========================================================
if __name__ == "__main__":
    clock = time.clock()

    # 状态机
    STATE_FIND_MAP = 0
    STATE_BUILD_MAP = 1
    STATE_TRACKING = 2
    STATE_CALIB = 3
    current_state = STATE_FIND_MAP

    # 采样点 (启动时用手动标定参数作为初始值，自动检测成功后替换)
    sample_points = compute_grid_sample_points()
    log_event("INIT", "Fallback grid ready: %d points" % len(sample_points))

    # 自动边框检测状态
    corner_history = []       # 历史检测 quad [[(x,y)x4], ...]
    corner_stable_count = 0   # 连续稳定帧计数
    find_map_fail_count = 0   # 连续检测失败帧数
    map_corners = None        # 当前确认的地图四角点
    used_fallback = False     # 是否使用了 fallback 参数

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

    def reset_all_state():
        """重置所有建图和追踪状态，并重置边框检测状态。"""
        global map_history, best_map, best_map_score, current_map_score
        global nomap_current_score, nomap_best_score
        global committed_result_kind, committed_map_payload
        global pending_check_target, active_track_target, tracking_pos_history
        global corner_history, corner_stable_count, find_map_fail_count
        global map_corners, used_fallback, sample_points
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
        corner_history = []
        corner_stable_count = 0
        find_map_fail_count = 0
        map_corners = None
        used_fallback = False
        sample_points = compute_grid_sample_points()  # 恢复 fallback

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
                current_state = STATE_FIND_MAP
                rx_buf = rx_buf[end_idx + 1:]
                log_event("RESET", "REMAP requested. Reset to FIND_MAP.")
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
                current_state = STATE_FIND_MAP
                rx_buf = rx_buf[end_idx + 1:]
                log_event("STATE", "Exiting CALIB mode -> FIND_MAP.")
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
        # 状态: 自动寻找地图边框 (FIND_MAP)
        # ==========================================================
        if current_state == STATE_FIND_MAP:
            detected = find_map_corners(img)

            if detected is not None:
                # 检查与历史记录的一致性 (quad-based)
                stable = check_quad_stability(corner_history, detected)
                if stable:
                    corner_history.append(detected)
                    if len(corner_history) > CORNER_STABLE_FRAMES + 2:
                        corner_history = corner_history[-(CORNER_STABLE_FRAMES + 2):]
                    corner_stable_count += 1
                    find_map_fail_count = 0
                else:
                    # 不稳定，重置历史
                    corner_history = [detected]
                    corner_stable_count = 1
                    find_map_fail_count = 0

                log_event("FIND", "Detected quad stable=%d" % corner_stable_count)

                # 达到稳定阈值，确认边框
                if corner_stable_count >= CORNER_STABLE_FRAMES:
                    avg_quad = average_quad_history(corner_history)
                    if avg_quad is not None:
                        map_corners = avg_quad
                        sample_points = compute_grid_sample_points_from_corners(avg_quad)
                        used_fallback = False
                        current_state = STATE_BUILD_MAP
                        log_event("FIND", "Border CONFIRMED -> BUILD_MAP")
                        # 可选: 单独打印四角点坐标, 方便人工记录/手动标定对齐
                        if ENABLE_CORNER_PRINT:
                            print("===== MAP CORNERS =====")
                            print("TL = (%d, %d)" % (avg_quad[0][0], avg_quad[0][1]))
                            print("TR = (%d, %d)" % (avg_quad[1][0], avg_quad[1][1]))
                            print("BR = (%d, %d)" % (avg_quad[2][0], avg_quad[2][1]))
                            print("BL = (%d, %d)" % (avg_quad[3][0], avg_quad[3][1]))
                            print("=======================")
                    else:
                        # 异常情况 fallback
                        sample_points = compute_grid_sample_points()
                        map_corners = None
                        used_fallback = True
                        current_state = STATE_BUILD_MAP
                        log_event("FIND", "avg_quad None, fallback -> BUILD_MAP")
            else:
                # 未检测到
                find_map_fail_count += 1
                corner_stable_count = 0
                log_event("FIND", "No border detected, fail=%d" % find_map_fail_count)

                # 超过阈值，回退到手动标定参数
                if find_map_fail_count >= AUTO_BORDER_FALLBACK_FRAMES:
                    if ENABLE_MANUAL_FALLBACK:
                        sample_points = compute_grid_sample_points()
                        map_corners = rect_to_corners(
                            (MAP_ORIGIN_X, MAP_ORIGIN_Y, MAP_WIDTH, MAP_HEIGHT))
                        used_fallback = True
                        current_state = STATE_BUILD_MAP
                        log_event("FIND", "Fallback to manual params -> BUILD_MAP")
                    else:
                        # 不回退，重置计数继续尝试自动检测
                        find_map_fail_count = 0
                        log_event("FIND", "Fallback disabled, keep trying auto-detect")

            # 调试绘制: 显示当前检测结果
            if ENABLE_DEBUG_DRAW:
                if detected:
                    for i in range(4):
                        x1, y1 = detected[i]
                        x2, y2 = detected[(i + 1) % 4]
                        img.draw_line(int(x1), int(y1), int(x2), int(y2),
                                      color=(0, 255, 0), thickness=2)
                img.draw_string(2, 2, "FIND_MAP %d/%d" % (
                    corner_stable_count, CORNER_STABLE_FRAMES),
                    color=(255, 255, 0), scale=2)
                if find_map_fail_count > 0:
                    img.draw_string(2, 20, "fail:%d/%d" % (
                        find_map_fail_count, AUTO_BORDER_FALLBACK_FRAMES),
                        color=(255, 100, 0), scale=1)

            # 防止缓冲区溢出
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
                        # 仅在地图内容变化时打印, 避免稳定后每帧刷屏覆盖地图输出
                        best_changed = (best_map != map_string)
                        best_map = map_string
                        best_map_score = current_map_score
                        if best_changed:
                            log_event("BEST", "New best map (score=%d)" % best_map_score)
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
        # 状态: 追踪模式 (TRACKING)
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
                    active_track_target = (int(parts[0]), int(parts[1]))
                    tracking_pos_history = []
                    log_event("TRACK", "Target: %s" % str(active_track_target))
                except:
                    pass
                rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]

            while "CHECK:" in rx_buf:
                idx = rx_buf.find("CHECK:")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                payload = rx_buf[idx + 6:end_idx]
                try:
                    parts = payload.split(",")
                    pending_check_target = (int(parts[0]), int(parts[1]))
                    tracking_pos_history = []
                except:
                    pass
                rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]

            while "$CHECK$" in rx_buf:
                idx = rx_buf.find("$CHECK$")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                payload = rx_buf[idx + 7:end_idx]
                try:
                    parts = payload.split(",")
                    pending_check_target = (int(parts[0]), int(parts[1]))
                    tracking_pos_history = []
                except:
                    pass
                rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]

            while "CLEAR_TARGET" in rx_buf:
                idx = rx_buf.find("CLEAR_TARGET")
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                active_track_target = None
                tracking_pos_history = []
                rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]

            while "$DONE$" in rx_buf:
                idx = rx_buf.find("$DONE$")
                end_idx = rx_buf.find("\n", idx)
                if end_idx != -1:
                    pending_check_target = None
                    active_track_target = None
                    tracking_pos_history = []
                    rx_buf = rx_buf[:idx] + rx_buf[end_idx + 1:]
                else:
                    break

            if len(rx_buf) > 256:
                last_newline = rx_buf.rfind("\n")
                if last_newline != -1:
                    rx_buf = rx_buf[last_newline + 1:]
                else:
                    rx_buf = rx_buf[-128:]

            # --- 追踪: 快速单帧采样定位角色 ---
            grid = sample_and_classify_grid(img, sample_points)

            # 找到角色位置
            car_raw_r = -1
            car_raw_c = -1
            for i, ch in enumerate(grid):
                if ch == '@':
                    car_raw_r = i // GRID_COLS
                    car_raw_c = i % GRID_COLS
                    break

            if car_raw_r < 0 or car_raw_c < 0:
                tracking_pos_history = []
                continue

            car_final_row = car_raw_r
            car_final_col = car_raw_c

            # 亚格精度: 在格子附近搜索绿色最强点
            car_point_idx = car_final_row * GRID_COLS + car_final_col
            car_px, car_py = sample_points[car_point_idx]

            best_green_val = 0
            best_gx, best_gy = car_px, car_py
            search_r = 8
            img_w, img_h = img.width(), img.height()
            for dy in range(-search_r, search_r + 1, 2):
                for dx in range(-search_r, search_r + 1, 2):
                    sx = max(0, min(img_w - 1, car_px + dx))
                    sy = max(0, min(img_h - 1, car_py + dy))
                    pixel = img.get_pixel(sx, sy)
                    if isinstance(pixel, tuple):
                        g_val = pixel[1]
                    else:
                        g_val = pixel
                    if g_val > best_green_val:
                        best_green_val = g_val
                        best_gx, best_gy = sx, sy

            # 计算浮点精度坐标 (基于四角点双线性反解或 fallback 线性映射)
            if map_corners and len(map_corners) == 4:
                # 使用包围盒做简化线性映射 (迷你版 invert_bilinear)
                bounds = quad_bounds(map_corners)
                if bounds and bounds[2] > 0 and bounds[3] > 0:
                    bx, by, bw, bh = bounds
                    u = (best_gx - bx) / float(bw)
                    v = (best_gy - by) / float(bh)
                    car_center_col = u * GRID_COLS + 0.5
                    car_center_row = v * GRID_ROWS + 0.5
                else:
                    car_center_row = car_final_row + 1.0
                    car_center_col = car_final_col + 1.0
            elif MAP_WIDTH > 0 and MAP_HEIGHT > 0:
                u = (best_gx - MAP_ORIGIN_X) / float(MAP_WIDTH)
                v = (best_gy - MAP_ORIGIN_Y) / float(MAP_HEIGHT)
                car_center_col = u * GRID_COLS + 0.5
                car_center_row = v * GRID_ROWS + 0.5
            else:
                car_center_row = car_final_row + 1.0
                car_center_col = car_final_col + 1.0

            # 确定目标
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

            # 发送追踪数据
            track_output = "CAR:%d,%d;VEC:%.2f,%.2f;TGT:%d,%d;DT:%d\n" % (
                car_final_row, car_final_col, err_row, err_col,
                target_tag_row, target_tag_col, frame_dt_raw_ms)
            uart.write(track_output)

            # 位置稳定性检测
            current_pos = (car_final_row, car_final_col)
            if len(tracking_pos_history) > 0 and tracking_pos_history[-1] == current_pos:
                tracking_pos_history.append(current_pos)
                if len(tracking_pos_history) > 10:
                    tracking_pos_history = tracking_pos_history[-10:]
            else:
                tracking_pos_history = [current_pos]

            # CHECK 回复
            if len(tracking_pos_history) >= 3 and pending_check_target is not None:
                expected_r, expected_c = pending_check_target
                if car_final_row == expected_r and car_final_col == expected_c:
                    uart.write("$MATCH$\n")
                else:
                    uart.write("$MISMATCH$%d,%d\n" % (car_final_row, car_final_col))
                pending_check_target = None

            # 调试绘制
            if ENABLE_DEBUG_DRAW:
                if map_corners and len(map_corners) == 4:
                    for i in range(4):
                        x1, y1 = map_corners[i]
                        x2, y2 = map_corners[(i + 1) % 4]
                        img.draw_line(int(x1), int(y1), int(x2), int(y2),
                                      color=(255, 255, 255), thickness=1)
                else:
                    img.draw_rectangle(MAP_ORIGIN_X, MAP_ORIGIN_Y,
                                       MAP_WIDTH, MAP_HEIGHT,
                                       color=(255, 255, 255), thickness=1)
                img.draw_cross(best_gx, best_gy, color=(0, 255, 0), size=5, thickness=2)
