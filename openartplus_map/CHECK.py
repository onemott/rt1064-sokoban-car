# Untitled - By: Kinda - Sun Mar 15 2026

import sensor
import time
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False, exposure_us=500)
sensor.set_auto_gain(False)
sensor.skip_frames(time=2000)
sensor.set_vflip(True)
time.sleep_ms(100)
sensor.set_hmirror(True)
time.sleep_ms(100)

clock = time.clock()

while True:
    clock.tick()
    img = sensor.snapshot()
    print(clock.fps())
