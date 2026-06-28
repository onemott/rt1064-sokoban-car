import sensor,time
import tf
from machine import UART
import struct

# ====================== 相机设置 ======================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_brightness(2000)
sensor.skip_frames(time = 10)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False,500)
sensor.set_vflip(True)
time.sleep_ms(100)
sensor.set_hmirror(True)

clock = time.clock()
net_path = "model.tflite"

# ====================== 串口初始化 ======================
uart = UART(12, 115200, bits=8, parity=None, stop=1, timeout_char=1000)
uart_rx_buffer = b""

def send_num(num):
    uart.write("@")
    uart.write(struct.pack("<b",num))

def commun_in():
    global uart_rx_buffer
    if uart.any():
        uart_rx_buffer += uart.read(uart.any())
    end = uart_rx_buffer.find(b"@*")
    if end == -1:
        return None
    frame = uart_rx_buffer[:end]
    uart_rx_buffer = uart_rx_buffer[end+2:]
    return frame.strip()

# ====================== 标签 & 模型 ======================
labels = []
try:
    with open("/sd/test.txt", "r") as f:
        labels = [line.rstrip() for line in f if line.strip()]
except:
    labels = ["未知"]

net = None
try:
    net = tf.load(net_path, load_to_fb=True)
except:
    pass

find = False
last_label = ""
last_last_label = ""

# ====================== 主循环 ======================
while(True):
    clock.tick()
    img = sensor.snapshot()
    getup = commun_in()
    if getup != None:
        if getup == b"IDENT":
            find = True
        elif getup == b"OVER":
            find = False

    if net is not None and find:
        for obj in tf.classify(net, img,
                               min_scale=1.0,
                               scale_mul=0.99,
                               x_overlap=0.0,
                               y_overlap=0.0):

            sorted_list = sorted(zip(labels, obj.output()), key=lambda x: x[1], reverse=True)
            current = sorted_list[0][0]
            score = sorted_list[0][1]

            if current == last_label == last_last_label:
                print("---------find---------")
                print(f"{current} = {score:.3f}")

                if current in ("box.class", "end.class"):
                    send_num(10)
                elif current in ("0.class", "MQ.class"):
                    send_num(0)
                elif current in ("1.class", "PKQ.class"):
                    send_num(1)
                elif current in ("2.class", "HMBB.class"):
                    send_num(2)
                elif current in ("3.class", "XYY.class"):
                    send_num(3)
                elif current in ("4.class", "TLY.class"):
                    send_num(4)
                elif current in ("5.class", "LZ.class"):
                    send_num(5)
                elif current in ("6.class", "DTEZ.class"):
                    send_num(6)
                elif current in ("7.class", "GGB.class"):
                    send_num(7)
                elif current in ("8.class", "HLW.class"):
                    send_num(8)
                elif current in ("9.class", "HTL.class"):
                    send_num(9)

            last_last_label = last_label
            last_label = current

    print(f"FPS：{clock.fps():.2f}")
