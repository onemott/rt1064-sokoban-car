# 预处理实时预览 —— 灰度 → Otsu → 腐蚀，在 OpenMV IDE 帧缓冲区直接看处理后的画面

import sensor, image, time

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framerate(60)
sensor.set_framesize(sensor.QQVGA)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False, exposure_us=500)
sensor.set_auto_gain(False)
time.sleep_ms(100)
sensor.set_vflip(True)
time.sleep_ms(100)
sensor.set_hmirror(True)
time.sleep_ms(100)
sensor.skip_frames(time=200)

print("实时预处理预览启动 —— 画面是灰度+Otsu+腐蚀后的结果")

clock = time.clock()
while True:
    clock.tick()
    img = sensor.snapshot()
    img.to_grayscale()
    thresh = img.get_histogram().get_threshold().value()
    img.binary([(thresh, 255)])
    img.erode(1)
    print("Otsu={:3d}  FPS={:.1f}".format(thresh, clock.fps()))
