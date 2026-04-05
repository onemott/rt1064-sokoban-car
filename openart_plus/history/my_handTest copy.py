import sensor, image, time,math
from machine import UART

sensor.reset()  # 重置摄像头，恢复默认配置
sensor.set_pixformat(sensor.RGB565)  # 可改为 sensor.GRAYSCALE / sensor.BAYER / sensor.YUV422
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_whitebal(False)  # True/False；若 False 可追加 rgb_gain_db=(r,g,b) 手动设增益
sensor.set_auto_exposure(False, exposure_us=2000)  # True/False；若 False 可改 exposure_us=任意整数微秒
sensor.set_auto_gain(False)  # True/False；若 False 可追加 gain_db=任意浮点增益值
sensor.skip_frames(time=2000)  # time=毫秒 或 n=帧数；可改任意正整数
sensor.set_vflip(True)  # True/False；可改
time.sleep_ms(100)  # 可改任意延时毫秒数
sensor.set_hmirror(True)  # True/False；可改
# 以下参数可根据实际需求继续调整或启用
# sensor.set_brightness(0)          # 设置亮度，范围[-3,3]，默认0
# sensor.set_contrast(0)            # 设置对比度，范围[-3,3]，默认0
# sensor.set_saturation(0)          # 设置饱和度，范围[-3,3]，默认0
# sensor.set_sharpness(0)           # 设置锐度，范围[-3,3]，默认0
# sensor.set_quality(95)            # 设置JPEG压缩质量，范围[10,100]，仅对JPEG有效
# sensor.set_colorbar(False)        # 启用/关闭彩条测试图，False关闭
# sensor.set_lens_correction(False) # 启用/关闭镜头畸变校正，False关闭
# sensor.set_windowing((224,224))   # 设置ROI窗口大小，例如224×224，可减小视野用于模型输入

uart = UART(12,baudrate=57600)
# 颜色阈值配置 (Updated from 寻找色块 调试版.py)
# 1=TNT, 2=Box, 4=Dest, 8=Car
RED_THRESHOLD =  (0, 100, 48, 127, -23, 127)       # 红色(TNT)
YELLOW_THRESHOLD = (77, 100, -22, -1, 54, 127)     # 黄色(箱子)准确的
LA_PINK_THRESHOLD = (54, 66, 90, 105, -64, -52)    # 紫粉色(目的地)准确的
CAR_THRESHOLD = (66, 100, -128, -41, -128, 127)    # 小车(淡蓝/淡绿)

ground_threshold = (0, 100, -128, 127, -128, -70) # 地面阈值 (原有)
BORDER_THRESHOLD = [(50, 100, -20, 20, -20, 20)] # 地图边框

# 针对不同物体设置独立的过滤阈值 {code: (min_pixels, min_area, max_pixels, max_area)}
THRESHOLDS_CONFIG = {
    1: (55, 60, 150, 200), # TNT
    2: (60, 70, 150, 200), # Box
    4: (100, 100, 150, 200), # Dest
    8: (70, 80, 150, 200)  # Car
}

init_attempts = 3
RawGrid_rows = 16
RawGrid_cols = 12
find_roi = None
boxes = []
destinations = []
TNTs = []
old_TNTs = []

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
            
            # 特殊处理 Car (Code 8)：防止“多占一两格”
            # 只有当 Blob 中心在当前格子里，或者它覆盖了当前格子绝大部分面积时，才认为是 Car
            if blob.code() == 8:
                blob_cx, blob_cy = blob.cx(), blob.cy()
                # 检查 Blob 中心是否在当前格子矩形内
                is_center_in_cell = (cell_x <= blob_cx < cell_x + gw) and \
                                    (cell_y <= blob_cy < cell_y + gh)
                
                if is_center_in_cell:
                    # 中心在格子里：使用标准阈值
                    if cell_coverage > 0.3 or blob_coverage > 0.4: is_match = True
                else:
                    # 中心不在格子里：必须是极高覆盖率才算 (防止邻居投影误认)
                    # 这通常意味着车实际上主要在这个格子里，只是中心点偏了一点点，或者车真的非常大
                    if cell_coverage > 0.75: is_match = True
                    
            elif blob.code() == 4: # Target
                if blob_coverage > 0.4: is_match = True
            else: # Box, TNT
                # 放宽一点，防止物体偏小
                if cell_coverage > 0.3 or blob_coverage > 0.4: is_match = True
                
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
    rx = max(0, center_x - roi_size // 2)
    ry = max(0, center_y - roi_size // 2)
    rw = min(img.width() - rx, roi_size)
    rh = min(img.height() - ry, roi_size)
    roi = (rx, ry, rw, rh)

    stats = img.get_statistics(roi=roi)
    l, a, b = stats.l_mode(), stats.a_mode(), stats.b_mode()

    if check_color_in_threshold(l, a, b, ground_threshold):
        return '-'
    else:
        return '#'

def find_map_corners(img):
    """
    寻找地图的最大边框，并返回四个角点坐标
    返回: [(x1,y1), (x2,y2), (x3,y3), (x4,y4)] (左上, 右上, 右下, 左下)
    """
    # 直接在原图上查找符合颜色阈值的色块 (使用 LAB 阈值)
    # merge=True: 合并重叠的边界框
    # margin=10: 合并距离较近的色块 (替代之前的 close 形态学操作)
    # blobs = img.find_blobs(BORDER_THRESHOLD, pixels_threshold=30, area_threshold=30, merge=True, margin=10)
    # if not blobs:
    #     return []
    # # 找到最大的 blob (假设地图是画面中最大的连通区域)
    # max_blob = max(blobs, key=lambda b: b.rect()[2] * b.rect()[3])
    # # 获取矩形框并转换为四个角点
    # x, y, w, h = max_blob.rect()
    # corners = [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]
    # # 可视化找到的框 (画绿色，因为原图 img 是彩色的，所以可以看到绿色)
    # img.draw_rectangle(max_blob.rect(), color=(255, 255, 255), thickness=1)
    #参考myhelloworld-副本--------------------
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

# ==========================================================
# 主程序运行示例
# ==========================================================
if __name__ == "__main__":
    clock = time.clock()

    while True:
        clock.tick()
        img = sensor.snapshot() # 获取当前图像

        # 1. 寻找地图边框
        corners = find_map_corners(img)
        for i in range(4):
            x1, y1 = corners[i]
            x2, y2 = corners[(i + 1) % 4]  # 首尾相连
            img.draw_line(x1, y1, x2, y2, color=(0, 255, 0), thickness=2)
        if corners:
            # print(f"Found Corners: {corners}")

            # --- 新增: 全局检测色块 (TNT, Box, Dest, Car) ---
            detected_blobs = []
            # 1. 确定搜索区域 (根据 corners 计算 bounding box)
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

            # 3. 查找色块
            blobs = img.find_blobs([RED_THRESHOLD, YELLOW_THRESHOLD, LA_PINK_THRESHOLD, CAR_THRESHOLD],
                                   roi=search_roi, pixels_threshold=20, area_threshold=20, merge=False)

            # 4. 过滤色块
            for blob in blobs:
                min_p, min_a, max_p, max_a = THRESHOLDS_CONFIG.get(blob.code(), (30, 30, 200, 200))
                if blob.pixels() < min_p or blob.area() < min_a or blob.pixels() > max_p or blob.area() > max_a:
                    continue
                detected_blobs.append(blob)
                # 可视化检测到的物体
                img.draw_rectangle(blob.rect(), color=(0,0,0)) # 画黑框

            # 2. 计算网格中心
            # 使用默认参数: rows = RawGrid_rows , cols = RawGrid_cols
            # 假设识别的是地图的外部边框，且地图周围有一圈墙壁
            centers = find_grid_centers(corners)
            if centers:
                # 3. 遍历每个点进行识别
                map_string = ""

                # 用于打印换行的计数器
                cols_count = RawGrid_cols

                # 预估网格大小 (用于距离判定)
                map_width = max(c[0] for c in corners) - min(c[0] for c in corners)
                map_height = max(c[1] for c in corners) - min(c[1] for c in corners)
                est_cell_w = map_width / RawGrid_cols
                est_cell_h = map_height / RawGrid_rows

                for idx, (cx, cy) in enumerate(centers):
                    # 识别当前格子的元素
                    element = identify_cell_element(img, cx, cy, detected_blobs, est_cell_w, est_cell_h, roi_size=8)
                    map_string += element

                    # 可视化：在屏幕上画出识别结果
                    # img.draw_string(cx-4, cy-4, element, color=(255,255,255))

                    # 每满一行添加换行符 (仅用于字符串打印)
                    if (idx + 1) % cols_count == 0:
                        map_string += "\n"

                # 打印识别到的地图
                print("Detected Map:")
                print(map_string)
                print("-" * 20)

                # 如果连接了串口，可以在这里通过 UART 发送 map_string
                # uart.write(map_string)

        print(f"FPS: {clock.fps()}")

