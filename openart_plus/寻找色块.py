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
RED_THRESHOLD = (0, 100, 48, 127, -23, 127)          # 红色(TNT)
YELLOW_THRESHOLD = (33, 100, -41, 127, 40, 127)        # 黄色(箱子)准确的
LA_PINK_THRESHOLD = (0, 100, 127, 83, -128, 127)     # 紫粉色(目的地)准确的
CAR_THRESHOLD = (0, 100, -128, -35, -128, 127)     # 小车(淡蓝/淡绿)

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
    #img.median(1)
    # 1. 宽进：使用较小的全局阈值 (10, 10)，确保所有目标都被检出
    blobs = img.find_blobs([RED_THRESHOLD,YELLOW_THRESHOLD, LA_PINK_THRESHOLD, CAR_THRESHOLD],
                           roi=my_roi, pixels_threshold=20, area_threshold=20, merge=False)

    # 预设的标准单元格面积 (Standard Unit Area)，假设标准距离下，一个独立箱子大约是 80-100 像素
    # 这个值需要你根据实测数据微调，取一个独立物体的平均面积
    # UNIT_AREA = 80 # 已废弃，改用 UNIT_AREA_CONFIG

    # 针对不同物体设置独立的标准面积 {code: unit_area}
    # 根据之前的打印数据：Box~80, Dest~120
    UNIT_AREA_CONFIG = {
        1: 60,  # TNT (假设值，待实测)
        2: 80,  # Box
        4: 120, # Dest (目的地面积通常比箱子大)
        8: 120   # Car
    }

    if blobs:
        for blob in blobs:
            # 2. 严出：根据物体类型应用特定的阈值
            min_p, min_a, max_p, max_a = THRESHOLDS_CONFIG.get(blob.code(), (30, 30, 10000, 10000))

            # 注意：这里我们放宽了 max_p 和 max_a 的限制，
            # 因为粘连的色块面积肯定会超标，我们要在下面处理它，而不是直接忽略。

            if blob.pixels() < min_p or blob.area() < min_a:
                # 确实是噪点，忽略
                continue

            # 获取标签
            blob_label = "Unknown"
            if blob.code() == 1: blob_label = "TNT"
            elif blob.code() == 2: blob_label = "Box"
            elif blob.code() == 4: blob_label = "Dest"
            elif blob.code() == 8: blob_label = "Car"

            # 3. 智能拆分逻辑
            # 获取该物体的标准单位面积，默认 80
            unit_area = UNIT_AREA_CONFIG.get(blob.code(), 80)

            # 计算这个色块相当于几个标准单元格
            # 例如：Box面积 250 / 80 = 3.125 -> 3 个
            # 例如：Dest面积 250 / 120 = 2.08 -> 2 个
            count = int(round(blob.area() // unit_area))
            if count < 1: count = 1 # 至少算 1 个

            rect_color = (0, 0, 0)
            if blob.code() == 1: rect_color = (255, 0, 0)
            elif blob.code() == 2: rect_color = (255, 255, 0)
            elif blob.code() == 4: rect_color = (255, 0, 255)
            elif blob.code() == 8: rect_color = (0, 255, 255)

            # 在图像上画大框
            img.draw_rectangle(blob.rect(), color=rect_color)
            img.draw_cross(blob.cx(), blob.cy(), color=rect_color)

            # 标注数量和信息
            info_str = f"{blob_label} x{count}"
            img.draw_string(blob.x(), blob.y() - 10, info_str, color=(0,0,0))

            print(f"Found {blob_label}: Area={blob.area()} -> Count={count}")

            # (进阶) 如果需要画出每个子格子的位置，可以根据长宽比进一步切分
            # 比如 blob.w() > blob.h() * 1.5 说明是横向连在一起

            #continue

            # 打印信息便于调试，用于确定 pixels_threshold 和 area_threshold
            print(f"Found {blob_label}: Pixels={blob.pixels()}, Area={blob.area()}")
            img.draw_string(blob.x(), blob.y() - 10, blob_label,  color=(0,0,0))

    # print(clock.fps())
