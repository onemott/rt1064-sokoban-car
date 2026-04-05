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

# 阈值设置：与找框.py保持一致
# (低阈值, 高阈值)
THRESHOLD = [(123, 255)]
while True:
    # clock.tick()
    img = sensor.snapshot()  # 获取彩色原图 (RGB565)

    # 1. 获取灰度副本用于处理，保留 img 为彩图用于显示
    # to_grayscale() 会返回一个新的灰度图像对象，不会修改原图 img
    img_gray = img.to_grayscale(True)

    # ==========================================================
    # 图像预处理部分 (在灰度副本上进行)
    # ==========================================================

    # 2. 二值化
    img_gray.binary(THRESHOLD)

    # 3. 膨胀 (Dilate) - 连接断开的边框
    # img_gray.dilate(2)
    # img_gray.erode(2)
    img_gray.close(2)
    # ==========================================================
    # 查找边框部分
    # ==========================================================

    # 4. 查找连通域 (Blob)
    # pixels_threshold: 忽略像素数过小的噪点
    # area_threshold: 忽略面积过小的区域
    # merge=True: 合并重叠或邻近的色块
    blobs = img_gray.find_blobs(THRESHOLD, pixels_threshold=100, area_threshold=100, merge=True)

    if blobs:
        # 找到像素最多或外接矩形面积最大的 blob
        max_blob = max(blobs, key=lambda b: b.rect()[2] * b.rect()[3])

        # 5. 在彩色原图 img 上绘制结果
        # rect() 返回 (x, y, w, h)
        # color=(0, 255, 0) 代表绿色 (Red=0, Green=255, Blue=0)
        img.draw_rectangle(max_blob.rect(), color=(0, 255, 0), thickness=4)
        img.draw_cross(max_blob.cx(), max_blob.cy(), color=(0, 255, 0))

        print("Found Border:", max_blob.rect())
