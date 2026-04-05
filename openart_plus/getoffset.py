import sensor, image, time, math
from machine import UART

sensor.reset()  # 重置摄像头，恢复默认配置
sensor.set_pixformat(sensor.RGB565)  # 可改为 sensor.GRAYSCALE / sensor.BAYER / sensor.YUV422
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_whitebal(False)  # True/False；若 False 可追加 rgb_gain_db=(r,g,b) 手动设增益
sensor.set_auto_exposure(False, exposure_us=2000)  # True/False；若 False 可改 exposure_us=任意整数微秒
sensor.set_auto_gain(False)  # True/False；若 False 可追加 gain_db=任意浮点增益值
sensor.skip_frames(time=2000)  # time=毫秒 或 n=帧数；可改任意正整数
sensor.set_vflip(True)  # True/False；可改
time.sleep_ms(100)  # 等待配置完毕
sensor.set_hmirror(True)  # True/False；可改
time.sleep_ms(100)  #

uart = UART(12,baudrate=115200)

# 颜色阈值配置 (Updated from 寻找色块 调试版.py)
# 1=TNT, 2=Box, 4=Dest, 8=Car
RED_THRESHOLD =  (0, 100, 48, 127, -23, 127)       # 红色(TNT)
YELLOW_THRESHOLD = (77, 100, -22, -1, 54, 127)     # 黄色(箱子)准确的
LA_PINK_THRESHOLD = (41, 100, 72, 127, -128, 127)
# 紫粉色(目的地)准确的(0, 100, 127, 83, -128, 127) (54, 66, 90, 105, -64, -52)
CAR_THRESHOLD = (66, 100, -128, -41, -128, 127)    # 小车(淡蓝/淡绿)
RED_LA_PINK_UNION_THRESHOLD = ((0, 100, 55, 127, -64, 127))
ground_threshold = (0, 100, -128, 127, -128, -70) # 地面阈值 (原有)
BORDER_THRESHOLD = [(50, 100, -20, 20, -20, 20)] # 地图边框

# 针对不同物体设置独立的过滤阈值 {code: (min_pixels, min_area, max_pixels, max_area)}
# 放宽 max_pixels 和 max_area 以允许相邻元素粘连 (参考 寻找色块.py)
THRESHOLDS_CONFIG = {
    1: (55, 60, 10000, 10000), # TNT
    2: (60, 70, 10000, 10000), # Box
    4: (80, 80, 10000, 10000), # Dest
    8: (70, 80, 10000, 10000)  # Car
}

init_attempts = 3
RawGrid_rows = 16
RawGrid_cols = 12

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

def identify_cell_element(img, center_x, center_y, detected_blobs, grid_w, grid_h, roi_size=6):
    """
    通过计算 Blob 与 格子区域的重叠面积来识别元素
    detected_blobs: 由 find_blobs 返回的色块列表
    grid_w, grid_h: 格子宽高
    """
    # 优先级定义
    PRIORITY_MAP = {1: 10, 2: 20, 8: 30, 4: 40}

    # 1. 定义当前格子的矩形区域
    # 使用 int 转换确保坐标为整数
    cx, cy = int(center_x), int(center_y)
    gw, gh = int(grid_w), int(grid_h)

    # 格子左上角坐标 (cx, cy 是中心)
    cell_x = cx - gw // 2
    cell_y = cy - gh // 2
    cell_area = gw * gh

    # --- 预先准备背景校验参数 ---
    # 定义一个安全的内部 ROI (例如格子的 60% 区域)，用于检查是否被地面/墙壁填满
    # 缩小范围是为了避开边缘可能的粘连干扰
    safe_w = int(gw * 0.6)
    safe_h = int(gh * 0.6)
    safe_x = cx - safe_w // 2
    safe_y = cy - safe_h // 2
    # 边界检查
    safe_x = max(0, safe_x)
    safe_y = max(0, safe_y)
    safe_w = min(img.width() - safe_x, safe_w)
    safe_h = min(img.height() - safe_y, safe_h)

    veto_roi = (safe_x, safe_y, safe_w, safe_h)
    veto_area = safe_w * safe_h

    # 辅助映射：Blob Code -> 对应的颜色阈值
    THRESHOLD_MAP = {
        1: RED_THRESHOLD,     # TNT
        2: YELLOW_THRESHOLD,  # Box
        4: LA_PINK_THRESHOLD, # Dest
        8: CAR_THRESHOLD      # Car
    }

    # 辅助函数：检查是否是背景 (地面或墙)
     # 逻辑修正：不再使用排除法，而是使用 "严格的自我校验"
     # 即：如果当前 Blob 认为是箱子，那这个格子的中心点必须也是箱子色
    def is_not_self_color(l, a, b, blob_code):
         # 1. 获取当前 Blob 对应的颜色阈值
         self_thresh = THRESHOLD_MAP.get(blob_code)
         if not self_thresh:
             return False # 如果没有定义阈值，保守起见，不否决

         # 2. 检查中心点颜色是否符合该阈值
         if check_color_in_threshold(l, a, b, self_thresh):
             return False # 颜色符合，说明是自己 -> 不否决

         # 3. 颜色不符合 -> 说明这里虽然被大框覆盖，但中心点不是该物体 -> 否决
         return True

    candidates = []

    for blob in detected_blobs:
        bx, by, bw, bh = blob.rect()

        # 2. 计算交集矩形 (Intersection)
        # 交集左上角
        ix = max(cell_x, bx)
        iy = max(cell_y, by)
        # 交集右下角
        ir = min(cell_x + gw, bx + bw)
        ib = min(cell_y + gh, by + bh)

        iw = ir - ix
        ih = ib - iy

        if iw > 0 and ih > 0:
            intersection_area = iw * ih

            # 3. 计算覆盖率
            # 策略A: Blob 有多少在格子内? (适合小物体如 Target)
            blob_coverage = intersection_area / (bw * bh)

            # 策略B: 格子有多少被 Blob 覆盖? (适合大物体如 Box/TNT)
            cell_coverage = intersection_area / cell_area

            # 判定阈值：
            is_match = False

            # 特殊处理 Car (Code 8): 必须“Blob中心在格子内”
            # 因为小车是单体，不应该像箱子那样粘连，所以用更严格的“唯一归属”判定
            # 这能彻底防止一个巨大的小车 Blob 占据相邻的格子
            if blob.code() == 8:
                blob_cx, blob_cy = blob.cx(), blob.cy()
                if (cell_x <= blob_cx < cell_x + gw) and (cell_y <= blob_cy < cell_y + gh):
                    is_match = True

            # 通用逻辑 (TNT, Box, Dest) - 适用于可能粘连的物体
            else:
                # 检查 Blob 是否包含了当前格子的中心点
                # 这是一个非常强的特征：如果物体占据了这个格子，它通常会覆盖格子中心
                blob_rect = (bx, by, bw, bh)
                is_cell_center_in_blob = (bx <= center_x < bx + bw) and \
                                         (by <= center_y < by + bh)

                if is_cell_center_in_blob:
                    # 情况1：命中中心 (格子中心在 Blob 内)
                    # 这说明这个 Blob 确实占据了这个格子的核心位置
                    # 此时我们对覆盖率的要求可以大幅降低
                    if intersection_area > (cell_area * 0.2): # 只要覆盖20%以上
                        is_match = True
                else:
                    # 情况2：未命中中心 (边缘擦过)
                    # 这通常是邻居的大物体延伸过来的部分
                    # 此时需要极高的覆盖率才能认领
                    if cell_coverage > 0.7:
                        is_match = True
                    # 特殊情况：对于很小的目标点 (Code 4)，它可能不覆盖中心，但 Blob 自身大部分在格子里
                    elif blob.code() == 4 and blob_coverage > 0.5:
                        is_match = True

            if is_match:
                # --- 新增：区域覆盖率二次校验 (Area Coverage Veto) ---
                # 豁免1：小车 (Code 8) 永远不进行背景校验
                if blob.code() != 8:
                    # 使用中心点颜色快速校验 (比 find_blobs 更快且对单点噪声更敏感，适合检测虚空中心)
                    # 重新获取颜色统计 (使用 veto_roi，即中心 60% 区域)
                    center_stats = img.get_statistics(roi=veto_roi)
                    cl, ca, cb = center_stats.l_mode(), center_stats.a_mode(), center_stats.b_mode()

                    # 适应性校验策略：
                    # 只有当 Blob 很大 (超过一个格子的 1.5 倍) 时，才说明发生了粘连，此时必须进行严格的 "自我校验"
                    # 因为大 Blob 的包围盒里肯定包含虚空，不校验就会误判
                    # 但如果 Blob 很小 (就是一个独立的箱子)，那么它本身就是实体，不需要也没必要校验 (防止因颜色波动误杀)
                    unit_area = (gw * gh)
                    is_large_blob = blob.area() > (unit_area * 1.5)

                    if is_large_blob:
                        # 对于大粘连块：必须严格校验中心点是否是该物体
                        if is_not_self_color(cl, ca, cb, blob.code()):
                            is_match = False
                    else:
                        # 对于独立小块：只要 find_blobs 认为它是，且位置对上了，我们就相信它
                        # 不需要再画蛇添足去查中心点颜色 (因为独立小块通常不会包含虚空)
                        pass

                if is_match:
                    candidates.append({'blob': blob, 'score': intersection_area})

    # 4. 决策最佳匹配
    if candidates:
        # 排序规则：
        # Key 1: 优先级 (数值小优先)
        # Key 2: 重叠面积 (面积大优先)
        def sort_key(c):
            b = c['blob']
            prio = PRIORITY_MAP.get(b.code(), 99)
            return (prio, -c['score']) # score 取负实现降序

        candidates.sort(key=sort_key)
        best_match = candidates[0]['blob']

        code = best_match.code()
        if code == 1: return '*'
        elif code == 2: return '$'
        elif code == 4: return '.'
        elif code == 8: return '@'

    # 5. Fallback: 地面/墙壁检测
    # 重新获取颜色统计 (使用 veto_roi，即中心 60% 区域)
    center_stats = img.get_statistics(roi=veto_roi)
    cl, ca, cb = center_stats.l_mode(), center_stats.a_mode(), center_stats.b_mode()

    if check_color_in_threshold(cl, ca, cb, ground_threshold):
        return '-'
    else:
        return '#'

def find_map_corners(img):
    """
    寻找地图的最大边框，并返回四个角点坐标
    返回: [(x1,y1), (x2,y2), (x3,y3), (x4,y4)] (左上, 右上, 右下, 左下)
    """
    img_gray = img.copy()
    img_gray = img_gray.to_grayscale(True)
    # ==========================================================
    # 图像预处理部分 (在灰度副本上进行)
    # ==========================================================
    # 二值化
    THRESHOLD = [(123, 255)]
    img_gray.binary(THRESHOLD)
    # 膨胀 (Dilate) - 连接断开的边框
    img_gray.close(2)
    img_gray.erode(1)

    # ==========================================================
    # 查找边框部分
    # ==========================================================
    # 查找连通域 (Blob)
    # pixels_threshold: 忽略像素数过小的噪点
    # area_threshold: 忽略面积过小的区域
    # merge=True: 合并重叠或邻近的色块
    blobs = img_gray.find_blobs([(255, 255)], pixels_threshold=100, area_threshold=100, merge=True)
    if blobs:
        # 找到像素最多或外接矩形面积最大的 blob
        max_blob = max(blobs, key=lambda b: b.rect()[2] * b.rect()[3])
        x, y, w, h = max_blob.rect()
        corners = [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]
        return corners
    return []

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
    STATE_WAIT_PATH = 1
    STATE_TRACKING = 2

    current_state = STATE_FIND_MAP

    # 状态数据
    map_history = []
    stable_map = ""
    map_corners = None
    path = []
    current_path_idx = 0
    path_rx_buf = ""

    while True:
        clock.tick()
        img = sensor.snapshot().lens_corr(strength = 1.2) # 获取当前图像

        if current_state == STATE_FIND_MAP:
            # 1. 寻找地图边框
            corners = find_map_corners(img)

            if corners:
                map_corners = corners # 保存边框供后续使用

                # 可视化边框
                for i in range(4):
                    x1, y1 = corners[i]
                    x2, y2 = corners[(i + 1) % 4]
                    img.draw_line(x1, y1, x2, y2, color=(0, 255, 0), thickness=2)

                # --- 全局检测色块 (TNT, Box, Dest, Car) ---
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

                # 2. 查找色块
                blobs = img.find_blobs([RED_THRESHOLD, YELLOW_THRESHOLD, LA_PINK_THRESHOLD, CAR_THRESHOLD],
                                    roi=search_roi, pixels_threshold=20, area_threshold=20, merge=False)

                # 3. 过滤色块
                for blob in blobs:
                    min_p, min_a, max_p, max_a = THRESHOLDS_CONFIG.get(blob.code(), (30, 30, 200, 200))
                    if blob.pixels() < min_p or blob.area() < min_a or blob.pixels() > max_p or blob.area() > max_a:
                        continue
                    detected_blobs.append(blob)

                # 4. 计算网格中心并识别
                centers = find_grid_centers(corners)
                if centers:
                    map_string = ""
                    cols_count = RawGrid_cols
                    car_raw_r = -1
                    car_raw_c = -1
                    car_dr = 0.0
                    car_dc = 0.0

                    # 预估网格大小
                    est_cell_w = w / RawGrid_cols
                    est_cell_h = h / RawGrid_rows

                    for idx, (cx, cy) in enumerate(centers):
                        # 识别当前格子的元素
                        element = identify_cell_element(img, cx, cy, detected_blobs, est_cell_w, est_cell_h, roi_size=8)
                        map_string += element
                        if element == '@' and car_raw_r == -1:
                            car_raw_r = idx // cols_count
                            car_raw_c = idx % cols_count
                            chosen = None
                            for b in detected_blobs:
                                if b.code() == 8:
                                    bx, by, bw, bh = b.rect()
                                    if bx <= cx < bx + bw and by <= cy < by + bh:
                                        chosen = b
                                        break
                            if chosen:
                                dv_row = (chosen.cy() - cy) / est_cell_h
                                dv_col = (chosen.cx() - cx) / est_cell_w
                                car_dr = dv_col
                                car_dc = -dv_row
                        if (idx + 1) % cols_count == 0:
                            map_string += "\n"

                    print("Detected Map:")
                    print(map_string)
                    print("-" * 20)

                    # 5. 稳定性检测
                    if len(map_history) > 0 and map_history[-1] == map_string:
                        map_history.append(map_string)
                    else:
                        map_history = [map_string]

                    # 连续3帧一致则认为稳定
                    if len(map_history) >= 3:
                        stable_map = map_string
                        print("Stable Map Found!")

                        # 发送地图（转换为 12x16 单行）
                        lines = map_string.replace("\r", "").split("\n")
                        payload_chars = []
                        for r in range(12):
                            for c in range(16):
                                rr = c
                                cc = 11 - r
                                ch = '-' if rr >= len(lines) or cc >= len(lines[rr]) else lines[rr][cc]
                                payload_chars.append(ch)
                        map_payload = "".join(payload_chars)
                        packet = "MAP:" + map_payload + "\n"
                        uart.write(packet)
                        last_send = time.ticks_ms()

                        # 改为带超时的握手等待，防止死循环
                        handshake_start = time.ticks_ms()
                        handshake_timeout = 2000 # 2秒超时
                        handshake_success = False

                        while time.ticks_diff(time.ticks_ms(), handshake_start) < handshake_timeout:
                            if uart.any():
                                line = uart.read()
                                if line:
                                    try:
                                        s = line.decode().strip()
                                        if "OK" in s:
                                            current_state = STATE_TRACKING
                                            print("Map Sent. Switching to Tracking Mode...")
                                            handshake_success = True
                                            break
                                        if "ACK" in s:
                                            uart.write(packet)
                                            last_send = time.ticks_ms()
                                    except:
                                        pass
                            if time.ticks_diff(time.ticks_ms(), last_send) > 300:
                                uart.write(packet)
                                last_send = time.ticks_ms()
                            time.sleep_ms(5)

                        if not handshake_success:
                            print("Handshake failed (Timeout). Resetting map history...")
                            map_history = [] # 清空历史，重新开始稳定性检测
                draw_grid(img, map_corners, RawGrid_rows, RawGrid_cols)

        elif current_state == STATE_TRACKING:
             # 保持显示边框
            if map_corners:
                for i in range(4):
                    p1 = map_corners[i]
                    p2 = map_corners[(i+1)%4]
                    img.draw_line(p1[0], p1[1], p2[0], p2[1], color=(255, 0, 0), thickness=2)
                draw_grid(img, map_corners, RawGrid_rows, RawGrid_cols)
            else:
                 # 如果丢失地图信息，重新扫描
                 current_state = STATE_FIND_MAP
                 continue

            # -----------------------------
            # 1. 接收单片机发送的目标点
            # 格式: $point$r,c (例如 $point$3,3)
            # -----------------------------
            if uart.any():
                data = uart.read()
                try:
                    # 处理可能的分包或多包，简单拼接处理
                    path_rx_buf += data.decode()
                except:
                    pass

                # 处理缓冲区中的完整指令
                while "$" in path_rx_buf:
                    # 寻找指令头 $point$
                    start_idx = path_rx_buf.find("$point$")
                    if start_idx == -1:
                        # 清理前面的无效数据，保留最后一部分防止截断
                        if len(path_rx_buf) > 20: path_rx_buf = path_rx_buf[-20:]
                        break

                    # 找到开头，尝试找结尾 (假设以换行或下一个$或其他分隔符结束，或者直接解析固定格式)
                    # 这里假设指令较短，直接截取后续内容进行尝试
                    # 简单起见，我们查找随后的数字模式

                    content = path_rx_buf[start_idx:]
                    # 示例: $point$3,3
                    # 查找逗号和数字
                    try:
                        # 移除前缀
                        payload = content[7:] # len("$point$") == 7
                        # 寻找 r,c
                        # 假设后面跟着 "3,3" 并且可能有 \n 或其他字符
                        # 提取直到非数字/逗号/点号的字符
                        end_idx = 0
                        for i, char in enumerate(payload):
                            if char.isdigit() or char == ',' or char == '.' or char == '-':
                                end_idx = i + 1
                            else:
                                break

                        val_str = payload[:end_idx]
                        if "," in val_str:
                            r_str, c_str = val_str.split(",", 1)
                            target_r = float(r_str)
                            target_c = float(c_str)
                            # 更新当前目标点
                            path = [(target_r, target_c)] # 复用 path 变量存储当前单个目标
                            print("New Target Received:", path[0])

                            # 清理缓冲区
                            path_rx_buf = path_rx_buf[start_idx + 7 + end_idx:]
                        else:
                            # 数据可能还没收全
                            break
                    except Exception as e:
                        print("Parse Error:", e)
                        # 跳过错误的 $point$
                        path_rx_buf = path_rx_buf[start_idx + 7:]

            # -----------------------------
            # 2. 实时检测与偏差发送
            # -----------------------------
            if not path:
                # 还没有收到目标点，仅显示等待提示
                img.draw_string(0, 0, "Waiting for Target...", color=(255, 0, 0), scale=2)
                continue

            target = path[0] # 当前只有一个目标点

            # 查找小车位置 (复用原有逻辑)
            xs = [c[0] for c in map_corners]
            ys = [c[1] for c in map_corners]
            x_min, x_max = min(xs), max(xs)
            y_min, y_max = min(ys), max(ys)
            w = int(x_max - x_min)
            h = int(y_max - y_min)

            if w <= 0 or h <= 0: continue

            roi = (max(0, int(x_min)), max(0, int(y_min)), w, h)

            # 使用小车阈值查找
            blobs = img.find_blobs([CAR_THRESHOLD], roi=roi, pixels_threshold=20, area_threshold=20, merge=True)
            car_blob = None
            if blobs:
                car_blob = max(blobs, key=lambda b: b.pixels())
                img.draw_rectangle(car_blob.rect(), color=(0, 255, 0))

            if car_blob:
                # 计算小车在网格中的坐标 (浮点数)
                car_x_pixel = car_blob.cx() - x_min
                car_y_pixel = car_blob.cy() - y_min

                # 归一化坐标 (0.0 - 1.0)
                u = car_x_pixel / w
                v = car_y_pixel / h

                # 坐标变换修正：
                # 地图发送时进行了逆时针90度旋转 (Source(rr,cc) -> Target(r,c) 映射关系为 rr=c, cc=11-r)
                # 即: TargetRow = 11 - SourceCol
                #     TargetCol = SourceRow
                # u 对应 SourceCol (宽), v 对应 SourceRow (高)

                # 计算浮点坐标以提高偏差计算精度
                car_float_row = 12.0 - (u * 12.0)
                car_float_col = v * 16.0

                car_final_row = int(car_float_row)
                car_final_col = int(car_float_col)

                img.draw_string(car_blob.cx(), car_blob.cy(), "%d,%d" % (car_final_row, car_final_col), color=(0,0,0))

                # 计算偏差 (使用浮点数计算更精确)
                target_row, target_col = target
                err_row = target_row - car_float_row
                err_col = target_col - car_float_col

                output_str = "CAR:%d,%d;VEC:%.2f,%.2f\n" % (car_final_row, car_final_col, err_row, err_col)
                uart.write(output_str)
                # print("Sent:", output_str.strip())
            else:
                # 未找到小车
                # 可以选择发送特定错误码，或者保持静默
                pass


        #print(f"FPS: {clock.fps()}")
