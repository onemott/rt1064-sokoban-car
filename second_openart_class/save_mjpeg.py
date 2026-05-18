# ============================================================
# 补数据采集录像脚本 - OpenART Plus
# 用途：录制卡通角色视频，用于补充训练数据
#
# 使用方式：
#   串口发送 's' → 开始录制
#   串口发送 'p' → 停止录制（自动保存并关闭文件）
#   录制中绿灯常亮，待机时蓝灯闪烁
#
# 保存路径：/sd/record_001.mjpeg, /sd/record_002.mjpeg, ...
# 分辨率：QVGA (320×240)，与模型输入尺寸匹配
# ============================================================

import sensor, image, time, mjpeg
from machine import UART
from pyb import LED

# ---- LED ----
red   = LED(1)
green = LED(2)
blue  = LED(3)


uart = UART(2, baudrate=115200)

# ---- 摄像头初始化 ----
# ⚠️ 此处参数必须与推理脚本 actual_use_model.py 保持完全一致
#    确保训练数据分布与推理输入分布相同，消除 domain gap
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)       # 320×240，与现有训练数据集分辨率一致
sensor.set_auto_whitebal(False)         # 关闭自动白平衡（LCD色温固定，无需自动）
sensor.set_auto_exposure(False, exposure_us=600) # 实测值：LCD自身亮度大，500μs合适
sensor.set_auto_gain(False)             # 关闭自动增益（封闭稳定光源下不需要）
sensor.set_windowing(224, 224)
# sensor.set_vflip(True)                  # 依据摄像头安装方向决定是否翻转
# time.sleep_ms(100)
# sensor.set_hmirror(True)
# time.sleep_ms(100)
sensor.skip_frames(time=2000)           # 等待摄像头曝光充分稳定
clock = time.clock()

# ---- 状态变量 ----
recording  = False
m          = None
fps_count  = 0
file_index = 1          # 文件编号，每次停止后自增
MAX_FRAMES = 30000       # 单段最大帧数（约 30fps × 100s），防止 SD 卡写满

def start_recording():
    global m, fps_count, file_index, recording
    filename = "/sd/record_{:03d}.mjpeg".format(file_index)
    m = mjpeg.Mjpeg(filename)
    fps_count  = 0
    recording  = True
    red.off()
    green.on()
    blue.off()
    print("▶ 开始录制：" + filename)
    uart.write("REC:" + filename + "\r\n")

def stop_recording():
    global m, recording, file_index
    if m is not None:
        m.close(clock.fps())
        m = None
    recording   = False
    file_index += 1
    green.off()
    red.off()
    print("■ 录制停止，已保存。下一段编号：{:03d}".format(file_index))
    uart.write("STOP:OK\r\n")

# ---- 主循环 ----
print("待机中，串口发送 's' 开始，'p' 停止")
blue.on()

while True:
    clock.tick()
    img = sensor.snapshot()

    # ---- 串口指令检测 ----
    if uart.any():
        cmd = uart.read(1)
        if cmd:
            c = chr(cmd[0]).lower().strip()
            if c == 's' and not recording:
                start_recording()
            elif c == 'p' and recording:
                stop_recording()
                blue.on()

    # ---- 录制帧 ----
    if recording:
        m.add_frame(img)
        fps_count += 1

        # 每100帧打印一次进度
        if fps_count % 100 == 0:
            print("已录 {} 帧，FPS={:.1f}".format(fps_count, clock.fps()))
            uart.write("FRAMES:{}\r\n".format(fps_count))

        # 超过最大帧数自动停止，防止内存/SD 问题
        if fps_count >= MAX_FRAMES:
            print("⚠ 达到最大帧数 {}，自动停止".format(MAX_FRAMES))
            stop_recording()
            blue.on()

    else:
        # 待机状态，蓝灯慢闪
        if fps_count % 30 == 0:
            blue.toggle()
        fps_count += 1
