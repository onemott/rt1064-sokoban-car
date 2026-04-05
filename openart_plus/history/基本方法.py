import sensor, time

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_gain(False)  # 关闭自动增益
sensor.set_auto_whitebal(False)  # 关闭自动白平衡
sensor.set_auto_exposure(False, exposure_us=2000)  # 固定曝光时间为2ms
sensor.skip_frames(10) # 跳过10帧，使新设置生效

sensor.set_vflip(True)                              #反转摄像头获取的图象,依照摄像头位置状态决定是否启用
time.sleep_ms(100)                                  # 给硬件 100 毫秒处理寄存器
sensor.set_hmirror(True)
# 定义两个大小相同的 ROI 用于对比
# ROI格式: (x, y, w, h)
ROI_FAST = (50, 80, 10, 10)   # 用 draw_rectangle
ROI_SLOW = (150, 80, 10, 10)  # 用 set_pixel 循环

clock = time.clock()

while True:
    clock.tick()
    img = sensor.snapshot()

    # --- 方法 1: 使用 draw_rectangle (快速) ---
    t1_start = time.ticks_us()
    img.draw_rectangle(ROI_FAST, color=(255, 0, 0), fill=True)
    t1_end = time.ticks_us()

    # 标记文字
    img.draw_string(ROI_FAST[0], ROI_FAST[1] - 15, "Fast", color=(255, 255, 255))


    # --- 方法 2: 使用 set_pixel 循环 (慢速) ---
    t2_start = time.ticks_us()
    x_start, y_start, w, h = ROI_SLOW
    for x in range(x_start, x_start + w):
        for y in range(y_start, y_start + h):
            img.set_pixel(x, y, (255, 0, 0))
    t2_end = time.ticks_us()

    # 标记文字
    img.draw_string(ROI_SLOW[0], ROI_SLOW[1] - 15, "Slow", color=(255, 255, 255))

    # --- 计算耗时并打印 ---
    time_fast = (t1_end - t1_start) / 1000  # ms
    time_slow = (t2_end - t2_start) / 1000  # ms

    print(f"FPS: {clock.fps():.2f} | draw_rect: {time_fast:.3f}ms | set_pixel loop: {time_slow:.3f}ms")

    # OpenMV IDE 会自动显示当前的 img 对象到缓冲区
