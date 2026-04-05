# This work is licensed under the MIT license.
# Copyright (c) 2013-2023 OpenMV LLC. All rights reserved.
# https://github.com/openmv/openmv/blob/master/LICENSE
#
# Hello World Example
#
# Welcome to the OpenMV IDE! Click on the green run arrow button below to run the script!

import sensor
import time

sensor.reset()
sensor.set_pixformat(sensor.RGB565)     # 设置为彩色模式
sensor.set_framesize(sensor.QVGA)       # 320x240
sensor.set_auto_gain(False)             # 关闭自动增益，这对颜色识别很重要
sensor.set_auto_whitebal(False)         # 关闭自动白平衡，这对颜色识别很重要
sensor.set_auto_exposure(False, exposure_us=2000)  # 固定曝光时间
sensor.skip_frames(time=2000)           # 跳过帧使设置生效
sensor.set_vflip(True)                  # 反转摄像头获取的图象,依照摄像头位置状态决定是否启用
time.sleep_ms(100)                      # 给硬件 100 毫秒处理寄存器
sensor.set_hmirror(True)

clock = time.clock()

# 阈值设置：使用 LAB 阈值查找白色/灰色墙壁，避免转灰度
# (L Min, L Max, A Min, A Max, B Min, B Max)
BORDER_THRESHOLD = [(50, 100, -20, 20, -20, 20)]
GROUND_THRESHOLD = [(0, 52, -128, 127, -128, -54)]
while True:
    clock.tick()
    img = sensor.snapshot().lens_corr(strength = 0.1)  # 获取彩色原图 (RGB565)

    # ==========================================================
    # 直接在彩色图像上查找边框
    # ==========================================================

    # 4. 查找连通域 (Blob)
    # pixels_threshold: 忽略像素数过小的噪点
    # area_threshold: 忽略面积过小的区域
    # merge=True: 合并重叠或邻近的色块
    # margin=10: 替代之前的 close(2) 操作，合并距离较近的色块
    blobs = img.find_blobs(BORDER_THRESHOLD, pixels_threshold=30, area_threshold=30, merge=True, margin=10)

    if blobs:
        # 找到像素最多或外接矩形面积最大的 blob
        max_blob = max(blobs, key=lambda b: b.rect()[2] * b.rect()[3])

        # 5. 在彩色原图 img 上绘制结果
        # rect() 返回 (x, y, w, h)
        # color=(0, 255, 0) 代表绿色 (Red=0, Green=255, Blue=0)
        img.draw_rectangle(max_blob.rect(), color=(0, 255, 0), thickness=4)
        # img.draw_cross(max_blob.cx(), max_blob.cy(), color=(0, 255, 0))
        # (x, y, w, h) = max_blob.rect()
        # corners = [
        #     (x, y),         # 左上
        #     (x + w, y),     # 右上
        #     (x + w, y + h), # 右下
        #     (x, y + h)      # 左下
        # ]
        # #corners = max_blob.min_corners()  # ← 关键！
        # for i in range(4):
        #     x1, y1 = corners[i]
        #     x2, y2 = corners[(i + 1) % 4]  # 首尾相连
        #     img.draw_line(x1, y1, x2, y2, color=(0, 255, 0), thickness=2)
        print("Found Border:", max_blob.rect())

    print(clock.fps())
