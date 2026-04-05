import sensor, image, time

# 初始化摄像头
sensor.reset()
sensor.set_pixformat(sensor.RGB565)    # 1. 确保原始图像是彩色的
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_gain(False)            # 关闭自动增益
sensor.set_auto_whitebal(False)        # 关闭自动白平衡
sensor.set_auto_exposure(False, exposure_us=2000)  # 固定曝光时间
sensor.skip_frames(time=2000)
sensor.set_vflip(True)
time.sleep_ms(100)
sensor.set_hmirror(True)

clock = time.clock()

# ==========================================================
# 颜色阈值定义 (来自 寻找色块.py)
# ==========================================================
# 边框阈值 (灰度)
BORDER_THRESHOLD = [(123, 255)]

# 色块阈值 (RGB/LAB)
RED_THRESHOLD = (0, 61, 44, 127, -20, 127)          # 红色(TNT)
YELLOW_THRESHOLD = (77, 100, -22, -1, 54, 127)         # 黄色(箱子)准确的
LA_PINK_THRESHOLD = (54, 66, 90, 105, -64, -52)     # 紫粉色(目的地)准确的
CAR_THRESHOLD = (66, 100, -128, -41, -128, 127)       # 小车(淡蓝/淡绿)

# 针对不同物体设置独立的过滤阈值 {code: (min_pixels, min_area, max_pixels, max_area)}
THRESHOLDS_CONFIG = {
    1: (55, 60, 150, 200), # TNT
    2: (60, 70, 150, 200), # Box
    4: (100, 100, 150, 200), # Dest
    8: (70, 80, 150, 200)  # Car
}

# 针对不同物体设置独立的标准面积 {code: unit_area}
UNIT_AREA_CONFIG = {
    1: 60,  # TNT
    2: 80,  # Box
    4: 120, # Dest
    8: 80   # Car
}

while(True):
    clock.tick()
    img = sensor.snapshot().lens_corr(strength = 1.2)   # 获取彩色原图

    # ==========================================================
    # 第一步：查找外部边框 (使用灰度图)
    # ==========================================================

    # 1. 获取灰度副本用于处理，不修改原彩图
    img_copy = img.copy()
    img_gray = img_copy.to_grayscale()
    #img_gray = img.to_grayscale()
    # 2. 预处理：二值化 + 膨胀
    img_gray.binary(BORDER_THRESHOLD)
    #img_gray.dilate(2)
    img_gray.close(2)
    img_gray.erode(1)
    # 3. 查找连通域 (Blob)
    border_blobs = img_gray.find_blobs(BORDER_THRESHOLD, pixels_threshold=1000, area_threshold=1000, merge=True)

    # 默认 ROI 为全图
    roi_rect = (0, 0, img.width(), img.height())

    if border_blobs:
        # 找到最大的 blob 作为边框
        max_blob = max(border_blobs, key=lambda b: b.rect()[2] * b.rect()[3])

        # 更新 ROI 为找到的边框区域
        roi_rect = max_blob.rect()

        # 在原图上绘制绿色边框
        img.draw_rectangle(roi_rect, color=(0, 255, 0), thickness=4)
        # img.draw_cross(max_blob.cx(), max_blob.cy(), color=(0, 255, 0))

        # print("Found Border ROI:", roi_rect)

    # ==========================================================
    # 第二步：在 ROI 区域内查找色块 (来自 寻找色块.py)
    # ==========================================================
    continue
    # 使用找到的 ROI 进行色块查找
    # 注意：find_blobs 的 roi 参数接受 (x, y, w, h)
    color_blobs = img.find_blobs([RED_THRESHOLD, YELLOW_THRESHOLD, LA_PINK_THRESHOLD, CAR_THRESHOLD],
                           roi=roi_rect, pixels_threshold=20, area_threshold=20, merge=False)

    if color_blobs:
        for blob in color_blobs:
            # 严出：根据物体类型应用特定的阈值
            min_p, min_a, max_p, max_a = THRESHOLDS_CONFIG.get(blob.code(), (30, 30, 10000, 10000))

            if blob.pixels() < min_p or blob.area() < min_a:
                continue

            # 获取标签
            blob_label = "Unknown"
            rect_color = (0, 0, 0)

            if blob.code() == 1:
                blob_label = "TNT"
                rect_color = (255, 0, 0) # 红
            elif blob.code() == 2:
                blob_label = "Box"
                rect_color = (255, 255, 0) # 黄
            elif blob.code() == 4:
                blob_label = "Dest"
                rect_color = (255, 0, 255) # 紫
            elif blob.code() == 8:
                blob_label = "Car"
                rect_color = (0, 255, 255) # 青

            # 智能拆分逻辑
            unit_area = UNIT_AREA_CONFIG.get(blob.code(), 80)
            count = int(round(blob.area() // unit_area))
            if count < 1: count = 1

            # 绘制色块结果
            img.draw_rectangle(blob.rect(), color=rect_color)
            img.draw_cross(blob.cx(), blob.cy(), color=rect_color)

            # 标注数量和信息
            info_str = f"{blob_label} x{count}"
            img.draw_string(blob.x(), blob.y() - 10, info_str, color=rect_color)

            # print(f"Found {blob_label}: Area={blob.area()} -> Count={count}")

    print(clock.fps())
