import sensor, image, time

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False, exposure_us=500)
sensor.set_auto_gain(False)
sensor.skip_frames(time=2000)

# 小车特征色阈值 (与主程序保持一致)
CAR_THRESHOLD_PART1_GREEN = (65, 100, -128, -57, -128, 127)
CAR_THRESHOLD_PART2_BLUE = (65, 100, -128, -25, -59, 0)

# 其他色块阈值，用于发车区判定
RED_THRESHOLD = (35, 100, 30, 127, 0, 127)      # 红色（TNT炸弹）
YELLOW_THRESHOLD = (45, 100, -20, 20, 30, 127)  # 黄色（木箱子）
LA_PINK_THRESHOLD = (40, 100, 20, 127, -50, -10)# 粉色（目的地）

# 蓝色背景的阈值
GROUND_THRESHOLD = (30, 80, -20, 20, -50, -10)  # 根据实际调整，确保能识别发车区的蓝色地面
WALL_THRESHOLD = (0, 30, -10, 10, -10, 10)      # 黑色墙体（如果有用的话）

clock = time.clock()

while True:
    clock.tick()
    img = sensor.snapshot()

    # 1. 查找所有可能的目标物体
    green_blobs = img.find_blobs([CAR_THRESHOLD_PART1_GREEN], pixels_threshold=10, area_threshold=10, merge=False)
    blue_blobs = img.find_blobs([CAR_THRESHOLD_PART2_BLUE], pixels_threshold=10, area_threshold=10, merge=False)

    red_blobs = img.find_blobs([RED_THRESHOLD], pixels_threshold=50, area_threshold=50, merge=True)
    yellow_blobs = img.find_blobs([YELLOW_THRESHOLD], pixels_threshold=50, area_threshold=50, merge=True)
    pink_blobs = img.find_blobs([LA_PINK_THRESHOLD], pixels_threshold=50, area_threshold=50, merge=True)

    # 2. 测试小车组合逻辑
    car_found = False
    car_rect = None

    for bb in blue_blobs:
        for gb in green_blobs:
            dist_sq = (bb.cx() - gb.cx())**2 + (bb.cy() - gb.cy())**2
            limit_dist_sq = (max(bb.w(), bb.h()) * 1.5) ** 2

            if dist_sq < limit_dist_sq:
                car_found = True
                car_x = min(bb.x(), gb.x())
                car_y = min(bb.y(), gb.y())
                car_w = max(bb.x() + bb.w(), gb.x() + gb.w()) - car_x
                car_h = max(bb.y() + bb.h(), gb.y() + gb.h()) - car_y
                car_rect = (car_x, car_y, car_w, car_h)

                img.draw_rectangle(car_x, car_y, car_w, car_h, color=(255, 0, 0), thickness=3)
                img.draw_string(car_x, car_y - 20, "CAR", color=(255, 0, 0), scale=2)

    # 3. 画出其他障碍物（如果有）
    for b in red_blobs: img.draw_rectangle(b.rect(), color=(255, 0, 0))
    for b in yellow_blobs: img.draw_rectangle(b.rect(), color=(255, 255, 0))
    for b in pink_blobs: img.draw_rectangle(b.rect(), color=(255, 0, 255))

    # ========================================================
    # 4. 发车区（无地图状态 NOMAP）判定逻辑模拟
    # ========================================================

    # 统计画面中出现的物体数量
    other_obstacles_count = len(red_blobs) + len(yellow_blobs) + len(pink_blobs)

    # 计算背景颜色占比（简单模拟）
    # 在主程序中是通过寻找到网格后，网格周围是墙体且失败来触发的。
    # 在这里，我们用一种更直接的方式测试：如果画面中有小车，没有其他障碍物，
    # 且画面中大部分是蓝色地面（或者黑墙非常少），则认为是发车区。

    # 找黑墙色块（这可能会受到阴影干扰，所以设置合适的阈值）
    wall_blobs = img.find_blobs([WALL_THRESHOLD], pixels_threshold=100, area_threshold=100, merge=True)

    # 假设画面被分成 16x12 的网格，总面积大概是 QVGA (320x240)
    # 我们粗略计算墙体占据的面积比例
    total_wall_area = sum([b.area() for b in wall_blobs]) if wall_blobs else 0
    img_area = img.width() * img.height()
    wall_ratio = total_wall_area / img_area

    # 判定条件：
    # 1. 找到了小车
    # 2. 没有炸弹、箱子、目的地
    # 3. 墙体占比极低（比如小于 15% 的画面面积，主程序是 wall_count <= 15 格）
    is_start_zone = False

    if car_found and other_obstacles_count == 0 :
        is_start_zone = True

    # 结果显示
    if is_start_zone:
        img.draw_string(10, 10, "NOMAP: START ZONE", color=(0, 255, 0), scale=2)
        print("-> State: MAP:NOMAP (Ready to depart)")
    else:
        img.draw_string(10, 10, "MAP MODE", color=(255, 0, 0), scale=2)
        print(f"-> State: MAP (Obstacles: {other_obstacles_count}, Wall Ratio: {wall_ratio:.2f})")

    print("-----------------------------------------")
