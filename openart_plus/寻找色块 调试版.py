import sensor, image, time

# 初始化摄像头
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_gain(False)  # 关闭自动增益，这对颜色识别很重要
sensor.set_auto_whitebal(False)  # 关闭自动白平衡，这对颜色识别很重要
sensor.set_auto_exposure(False, exposure_us=2000)  # 固定曝光时间
sensor.skip_frames(time=2000) # 跳过帧使设置生效
sensor.set_vflip(True)                              #反转摄像头获取的图象,依照摄像头位置状态决定是否启用
time.sleep_ms(100)                                  # 给硬件 100 毫秒处理寄存器
sensor.set_hmirror(True)

my_roi=(0,0,210,240)
# 定义颜色阈值 (从 test3.py 复制并整合)
RED_THRESHOLD =  (0, 100, 48, 127, -23, 127)       # 红色(TNT) (0, 61, 44, 127, -20, 127)
YELLOW_THRESHOLD = (77, 100, -22, -1, 54, 127)         # 黄色(箱子)准确的
LA_PINK_THRESHOLD = (62, 100, 72, 127, -128, 127)     # 紫粉色(目的地)准确的(54, 66, 90, 105, -64, -52)
CAR_THRESHOLD = (66, 100, -128, -41, -128, 127)       # 小车(淡蓝/淡绿)

# 针对不同物体设置独立的过滤阈值 {code: (min_pixels, min_area, max_pixels, max_area)}
# 根据你的实测数据：Box min_p=72, min_a=81; Dest min_p=57, min_a=121
# 我们取观测值的约 50%-60% 作为阈值，既过滤噪点又不漏检
THRESHOLDS_CONFIG = {
    1: (55, 60, 150, 200), # TNT
    2: (60, 70, 150, 200), # Box
    4: (100, 100, 150, 200), # Dest
    8: (70, 80, 150, 200)  # Car
}

clock = time.clock()
while(True):
    clock.tick()
    img = sensor.snapshot()
    # 0. 预处理：轻微腐蚀以分离紧挨着的色块 (解决粘连问题)
    # threshold=1 表示只要周围有1个非目标像素，该点就被腐蚀掉（削瘦）
    img.erode(2)
    # 法1----
    # img.dilate(3)  # 增加像素宽度，连接邻近断裂处
    # img.erode(3)
    # 法2----
    # # 1. 闭运算：填补缝隙，连接断裂边缘
    # img.close(3)
    # # 2. 可选：轻微开运算去除毛刺
    # img.open(1)
    # # 3. 再次 close 以增强连通性
    # img.close(1)
    # 1. 宽进：使用较小的全局阈值 (10, 10)，确保所有目标都被检出, RED_THRESHOLD,YELLOW_THRESHOLD, LA_PINK_THRESHOLD, CAR_THRESHOLD
    blobs = img.find_blobs([RED_THRESHOLD,YELLOW_THRESHOLD, LA_PINK_THRESHOLD, CAR_THRESHOLD],
                           roi=my_roi, pixels_threshold=20, area_threshold=20, merge=False)

    if blobs:
        for blob in blobs:
            # 2. 严出：根据物体类型应用特定的阈值
            # get(key, default) 如果没定义则默认 (30, 30, 200, 200)
            min_p, min_a, max_p, max_a = THRESHOLDS_CONFIG.get(blob.code(), (30, 30, 200, 200))

            # 获取标签
            blob_label = "Unknown"
            if blob.code() == 1: blob_label = "TNT"
            elif blob.code() == 2: blob_label = "Box"
            elif blob.code() == 4: blob_label = "Dest"
            elif blob.code() == 8: blob_label = "Car"

            if blob.pixels() < min_p or blob.area() < min_a or blob.pixels() > max_p or blob.area() > max_a:
                # 打印被忽略的色块信息，标记为 [IGNORED]
                print(f"[IGNORED] {blob_label}: Pixels={blob.pixels()}, Area={blob.area()} (Thresh: {min_p}<P<{max_p}, {min_a}<A<{max_a})")
                continue # 忽略不达标的噪点

            # 根据色块的代码（索引）判断颜色并画不同颜色的框
            # find_blobs 返回的 blob.code() 是一个位掩码
            # 传入阈值列表时：index 0 -> 1, index 1 -> 2, index 2 -> 4, index 3 -> 8 ...

            rect_color = (0, 0, 0) # 默认黑色

            if blob.code() == 1: # RED
                blob_label = "TNT"
            elif blob.code() == 2: # YELLOW
                blob_label = "Box"
            elif blob.code() == 4: # PINK
                blob_label = "Dest"
            elif blob.code() == 8: # CAR (Blue/Green)
                blob_label = "Car"

            # 在图像上画框和十字
            img.draw_rectangle(blob.rect(), color=rect_color)
            img.draw_cross(blob.cx(), blob.cy(), color=rect_color)

            # 打印信息便于调试，用于确定 pixels_threshold 和 area_threshold
            print(f"Found {blob_label}: Pixels={blob.pixels()}, Area={blob.area()}")
            # img.draw_string(blob.x(), blob.y() - 10, blob_label, color=rect_color)

