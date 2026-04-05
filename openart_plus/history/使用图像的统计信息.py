import sensor, image, time

sensor.reset() # 初始化摄像头
sensor.set_pixformat(sensor.RGB565) # 格式为 RGB565.
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_gain(False)  # 关闭自动增益
sensor.set_auto_whitebal(False)  # 关闭自动白平衡
sensor.set_auto_exposure(False, exposure_us=2000)  # 固定曝光时间为2ms
sensor.skip_frames(10) # 跳过10帧，使新设置生效

sensor.set_vflip(True)                              #反转摄像头获取的图象,依照摄像头位置状态决定是否启用
time.sleep_ms(100)                                  # 给硬件 100 毫秒处理寄存器
sensor.set_hmirror(True)
ROI=(165,81,13,13)

while(True):
    img = sensor.snapshot()         # Take a picture and return the image.
    statistics = img.get_statistics(roi=ROI)
    color_l = statistics.l_median()
    color_a = statistics.a_median()
    color_b = statistics.b_median()
    print(color_l, color_a, color_b)
    img.draw_rectangle(ROI)
#结果记录：
#黄色（箱子）颜色median color_l, color_a, color_b
#第一组 74_space_10_space_75
#第二组 73_space_12_space_72
#第三组 78_space_15_space_79

#红色 （TNT）颜色median color_l, color_a, color_b
#第一组 54_space_83_space_18
#第二组 55_space_84_space_0
#第三组 54_space_80_space_28

#紫粉色(目的地)颜色median color_l, color_a, color_b
#第一组 60_space_97_space_-58
#第二组 60_space_97_space_-58
#第三组 60_space_97_space_-58

#淡蓝淡绿合并检测(车)颜色median color_l, color_a, color_b
#第一组 79_space_-42_space_-11
#第二组 74_space_-39_space_-5
#第三组 76_space_-40_space_-8

# statistics.mean（） 返回灰度的平均数（0-255） （int）。你也可以通过statistics[0]获得。

# statistics.median（） 返回灰度的中位数（0-255） （int）。你也可以通过statistics[1]获得。

# statistics.mode（） 返回灰度的众数（0-255） （int）。你也可以通过statistics[2]获得。

# statistics.stdev（） 返回灰度的标准差（0-255） （int）。你也可以通过统计学[3]获得。

# statistics.min（） 返回灰度的最小值（0-255） （int）。你也可以通过统计学[4]获得。

# statistics.max（） 返回灰度的最大值（0-255） （int）。你也可以通过statistics[5]获得。

# statistics.lq（） 返回灰度的第一四分数（0-255） （int）。你也可以通过statistics[6]获得。

# statistics.uq（） 返回灰度的第三四分数（0-255） （int）。你也可以通过statistics[7]获得。
