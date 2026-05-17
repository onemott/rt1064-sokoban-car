# ============================================================
# 双模型切换推理 - OpenART Plus 部署脚本（无屏幕版）
# 设备：逐飞科技 OpenART Plus（NXP i.MX RT1176）
#
# 模型 A - 物体识别（卡通角色）：
#       文件：loong_cnn_model_simple_int8_io_uint8.tflite
#       输入：uint8 [0,255]，shape (1, 120, 160, 3)
#       输出：uint8，11 类 softmax 置信度
#       分辨率：QQVGA (160×120)
#
# 模型 B - 数字识别：
#       文件：digit_cnn_model_simple_int8_io_uint8.tflite
#       输入：uint8 [0,255]，shape (1, 120, 160, 3)（请根据实际调整）
#       输出：uint8，10 类（0~9）softmax 置信度（请根据实际类别数调整）
#       分辨率：QQVGA (160×120)（请根据实际输入尺寸调整）
#
# 串口指令协议：
#   SWITCH:OBJECT → 切换到物体识别模型（Object）
#   SWITCH:DIGIT  → 切换到数字识别模型（Digit）
#   REQ:ID        → 请求当前识别结果
#   ACK:ID        → 确认收到结果，让 OpenART 重新进入等待/识别状态
#   QUERY:STATUS  → 查询当前状态（Status）
#
#   注：切换指令需要连续接收到两次相同的才生效，生效后会回传 3 次 SW_OK:OBJECT 或 SW_OK:DIGIT
#   识别结果通过 UART 回传格式：RES:ID:X:CRC （X为 A-J 或 0-9，N代表负样本，CRC为前部分字符串的CRC8）
# ============================================================

import sensor, image, time
import tf, gc
from machine import UART
from pyb import LED

try:
    SCRIPT_NAME = __file__.replace("\\", "/").split("/")[-1]
except:
    SCRIPT_NAME = ""

IS_RELEASE_MODE = (SCRIPT_NAME == "main.py")
ENABLE_DEBUG_LOG = not IS_RELEASE_MODE


# ==================== 模型配置 ====================
# 每个模型的独立配置，切换时自动套用

# ----- 模型 A：物体识别（卡通角色）-----
MODEL_A_PATH    = "/sd/loong_cnn_model_simple_int8_io_uint8.tflite"
MODEL_A_LABELS  = [
    "background",
    "mickey_mouse",
    "pikachu",
    "spongebob",
    "pleasant_sheep",
    "donald_duck",
    "nezha",
    "big_head_son",
    "gg_bond",
    "calabash_brothers",
    "grey_wolf",
]
MODEL_A_THRESH  = 0.90
MODEL_A_FRAMESIZE = sensor.QVGA   # 160×120

# ----- 模型 B：数字识别 -----
# ⚠️ 以下参数请根据你的数字模型实际情况修改！
MODEL_B_PATH    = "/sd/digit_cnn_model_simple_int8_io_uint8.tflite"
MODEL_B_LABELS  = [
    "digit_0",
    "digit_1",
    "digit_2",
    "digit_3",
    "digit_4",
    "digit_5",
    "digit_6",
    "digit_7",
    "digit_8",
    "digit_9",
]
MODEL_B_THRESH  = 0.80              # 数字识别阈值可适当降低
MODEL_B_FRAMESIZE = sensor.QQVGA     # 如果模型输入尺寸不同，请修改

# ----- 通用配置 -----
ENABLE_RESULT_CACHE = False   # True=启用连续一致缓存，False=每帧直接输出当前识别结果
RESULT_CACHE_HISTORY_LEN = 3 # 连续多少帧一致后才锁存结果
PRINT_TOPK  = 3              # 每帧打印 Top-K 候选
PRINT_EVERY = 0              # 每 N 帧打印一次（0 = 每帧都打）

# ==================== LED ====================
red   = LED(1)
green = LED(2)
blue  = LED(3)

# ==================== UART ====================
# OpenART Plus 可用用户串口：UART(5) / UART(11) / UART(12)
# UART(12) → TXD=LPSR_06  RXD=LPSR_07  ← 推荐
uart = UART(12, baudrate=115200)


# ==================== 全局状态 ====================
current_model_id = 'A'       # 当前加载的模型：'A'=物体识别, 'B'=数字识别
net = None                    # 当前加载的模型对象
current_labels = []           # 当前使用的标签列表
current_thresh = 0.0          # 当前使用的置信度阈值

LABEL_TO_ID = {
    "background": "N",
    "mickey_mouse": "A",
    "pikachu": "B",
    "spongebob": "C",
    "pleasant_sheep": "D",
    "donald_duck": "E",
    "nezha": "F",
    "big_head_son": "G",
    "gg_bond": "H",
    "calabash_brothers": "I",
    "grey_wolf": "J"
}

# 双重校验全局变量
last_switch_cmd = ""
switch_cmd_count = 0

# 新增：连续一致性校验与交互状态
history_labels = []
history_len = RESULT_CACHE_HISTORY_LEN
cached_result = None
wait_for_ack = False
need_to_send_result = False
last_sent_time = 0

# ==================== 工具函数 ====================

def debug_log(*args):
    if not ENABLE_DEBUG_LOG:
        return
    print(*args)

def calc_crc8(data_str):
    """计算字符串的 CRC8 校验值 (多项式 x^8 + x^2 + x + 1, 即 0x07)"""
    crc = 0x00
    for char in data_str:
        crc ^= ord(char)
        for _ in range(8):
            if crc & 0x80:
                crc = (crc << 1) ^ 0x07
            else:
                crc <<= 1
            crc &= 0xFF
    return crc

def reset_recognition_state():
    """重置识别和通信状态，用于模型切换或收到 ACK 后重新开始"""
    global history_labels, cached_result, wait_for_ack, need_to_send_result
    history_labels.clear()
    cached_result = None
    wait_for_ack = False
    need_to_send_result = False
    debug_log("[State] Reset recognition and comm state.")

def load_model(model_id):
    """
    加载指定模型，并更新全局状态。
    加载成功返回 True，失败返回 False。
    切换时需要：
      1. 卸载旧模型（释放内存）
      2. 可能切换摄像头分辨率
      3. 加载新模型
      4. 更新标签和阈值
    """
    global net, current_labels, current_thresh, current_model_id

    # ---- 选择目标配置 ----
    if model_id == 'A':
        model_path  = MODEL_A_PATH
        model_labels = MODEL_A_LABELS[:]
        model_thresh = MODEL_A_THRESH
        framesize   = MODEL_A_FRAMESIZE
        model_name  = "物体识别(Object)"
    else:  # 'B'
        model_path  = MODEL_B_PATH
        model_labels = MODEL_B_LABELS[:]
        model_thresh = MODEL_B_THRESH
        framesize   = MODEL_B_FRAMESIZE
        model_name  = "数字识别(Digit)"

    # ---- 1. 卸载旧模型，释放内存 ----
    if net is not None:
        del net
        net = None
        gc.collect()
        debug_log("[Switch] Old model unloaded, GC done.")

    # ---- 2. 切换分辨率（仅在分辨率不同时切换，避免不必要的跳变）----
    try:
        current_fs = sensor.get_framesize()
        if current_fs != framesize:
            sensor.set_framesize(framesize)
            debug_log("[Switch] Framesize changed to:", framesize)
            time.sleep_ms(100)       # 等待分辨率切换稳定
            sensor.skip_frames(time=500)  # 跳过若干帧让曝光重新稳定
    except Exception as e:
        debug_log("[Switch] Warning - framesize switch error:", e)

    # ---- 3. 加载新模型 ----
    debug_log("=" * 40)
    debug_log("[Loading] {} -> {}".format(model_name, model_path))
    red.on()   # 红灯：加载中

    try:
        net = tf.load(model_path, load_to_fb=True)
        gc.collect()
        # ---- 4. 更新全局状态 ----
        current_labels = model_labels
        current_thresh = model_thresh
        current_model_id = model_id
        # 更新LED状态
        red.off()
        green.on()
        debug_log("[OK] Model loaded: {}".format(model_name))
        debug_log("      Labels: {}, Thresh: {:.2f}".format(
            len(current_labels), current_thresh))
        uart.write("SWITCH:{} OK\r\n".format(model_name))
        return True

    except Exception as e:
        red.on()
        green.off()
        debug_log("[FAILED] Load error:", e)
        uart.write("SWITCH:FAIL {}\r\n".format(str(e)))
        return False

    finally:
        debug_log("=" * 40)


def handle_uart_command():
    """
    检查串口缓冲区，读取并处理完整字符串指令。
    非阻塞设计，每循环最多读 1 行。

    协议格式（必须以 \r\n 结尾）：
      SWITCH:OBJECT  → 切换到物体识别模型（卡通角色）
      SWITCH:DIGIT   → 切换到数字识别模型（0~9）
      REQ:ID         → 请求当前结果
      ACK:ID         → 确认收到结果
      QUERY:STATUS   → 查询当前模型状态
    """
    global last_switch_cmd, switch_cmd_count, need_to_send_result, wait_for_ack

    if not uart.any():
        return

    try:
        data = uart.readline()
        if not data:
            return
        # MicroPython 的 decode 可能不支持 errors 关键字参数
        cmd = data.decode().strip().upper()
        if not cmd:
            return

        if cmd in ["SWITCH:OBJECT", "SWITCH:DIGIT"]:
            if cmd == last_switch_cmd:
                switch_cmd_count += 1
            else:
                last_switch_cmd = cmd
                switch_cmd_count = 1

            if switch_cmd_count >= 2:
                # 连续两次接收到相同指令，执行切换
                if cmd == "SWITCH:OBJECT":
                    if current_model_id != 'A':
                        debug_log("[CMD] Switch to Object model")
                        load_model('A')
                        reset_recognition_state()
                    for _ in range(3):
                        uart.write("SW_OK:OBJECT\r\n")
                        time.sleep_ms(10)
                elif cmd == "SWITCH:DIGIT":
                    if current_model_id != 'B':
                        debug_log("[CMD] Switch to Digit model")
                        load_model('B')
                        reset_recognition_state()
                    for _ in range(3):
                        uart.write("SW_OK:DIGIT\r\n")
                        time.sleep_ms(10)

                switch_cmd_count = 0
                last_switch_cmd = ""

        elif cmd == "REQ:ID":
            need_to_send_result = True

        elif cmd == "ACK:ID":
            debug_log("[CMD] Received ACK, resuming wait.")
            reset_recognition_state()

        elif cmd == "QUERY:STATUS":
            model_name = "Object(A)" if current_model_id == 'A' else "Digit(B)"
            status_line = "STATUS:Model={} Labels={} Thresh={:.2f}\r\n".format(
                model_name, len(current_labels), current_thresh)
            debug_log("[Status]", status_line.strip())
            uart.write(status_line)

        else:
            debug_log("[CMD] Unknown: '{}' (Valid: SWITCH:OBJECT | SWITCH:DIGIT | QUERY:STATUS)".format(cmd))
            uart.write("ERROR:Unknown '{}'\r\n".format(cmd))

    except Exception as e:
        debug_log("[CMD] UART read error:", e)


def run_inference(img):
    """
    对当前加载的模型执行推理，返回 (top_label, top_conf) 或 (None, None)
    """
    if net is None:
        return None, None

    try:
        # ======= 路线一：数字识别专属预处理 =======
        if current_model_id == 'B':
            # 直接在原图上进行灰度转换和二值化（原地修改，避免分配新的 Frame Buffer 导致内存溢出）
            # 1. 原地转为灰度图
            img.to_grayscale()

            # 2. 自适应阈值二值化（Otsu大津法）
            thresh = img.get_histogram().get_threshold().value()
            img.binary([(thresh, 255)])

            # 3. 形态学操作：腐蚀
            # 极度关键！这一步必须与电脑端生成数据集时的操作 (cv2.erode) 完全一致，
            # 以确保推理时画面中的黑色数字笔画具有相同的晕染变粗效果，填补实拍断码。
            img.erode(1)

            # 4. 转回 RGB565 格式以匹配模型要求的 3 通道输入
            img.to_rgb565()

            infer_img = img
        else:
            infer_img = img
        # =======================================

        objs = tf.classify(net, infer_img, min_scale=1.0, scale_mul=0.5,
                           x_overlap=0.0, y_overlap=0.0)
        if not objs:
            return None, None

        scores = objs[0].output()

        # 排序取最高分
        indexed = sorted(enumerate(scores), key=lambda x: x[1], reverse=True)
        top_idx, top_conf = indexed[0]

        if top_conf >= current_thresh:
            label = current_labels[top_idx] if top_idx < len(current_labels) else "Unknown"
        else:
            label = "Unknown"

        return label, top_conf

    except Exception as e:
        debug_log("Inference error:", e)
        return None, None


# ==================== 摄像头初始化 ====================
# ⚠️ 此处参数必须与录制脚本 save_mjpeg.py 保持完全一致
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)       # 320×240，与现有训练数据集分辨率一致
sensor.set_auto_whitebal(False)         # 关闭自动白平衡（LCD色温固定，无需自动）
sensor.set_auto_exposure(False, exposure_us=500) # 实测值：LCD自身亮度大，500μs合适
sensor.set_auto_gain(False)             # 关闭自动增益（封闭稳定光源下不需要）
sensor.set_windowing(224, 224)
sensor.set_vflip(True)                  # 依据摄像头安装方向决定是否翻转
time.sleep_ms(100)
sensor.set_hmirror(True)
time.sleep_ms(100)
sensor.skip_frames(time=2000)


# ==================== 启动 & 加载默认模型 ====================
debug_log("#" * 50)
debug_log("#  Dual-Model Inference System Started")
debug_log("#  Commands: O=Object | D=Digit | S=Status")
debug_log("#  Result Cache: {}".format("ON" if ENABLE_RESULT_CACHE else "OFF"))
debug_log("#" * 50)

# 默认加载物体识别模型（模型 A）
load_model('A')


# ==================== 主循环 ====================
frame_count = 0
clock = time.clock()

while True:
    clock.tick()
    img = sensor.snapshot()
    blue.toggle()   # 蓝灯闪烁：表示正在采集帧

    # ---- 1. 串口指令检测（非阻塞）----
    handle_uart_command()

    # ---- 2. 推理与连续一致性校验 ----
    if not ENABLE_RESULT_CACHE:
        label, conf = run_inference(img)
        cached_result = None
        history_labels.clear()
    else:
        # 仅当尚未产生确定结果时，才进行推理更新
        if cached_result is None:
            label, conf = run_inference(img)
            if label is not None and label != "Unknown":
                # 记录历史
                history_labels.append(label)
                if len(history_labels) > history_len:
                    history_labels.pop(0)

                # 校验是否连续 N 次一致
                if len(history_labels) == history_len and all(l == history_labels[0] for l in history_labels):
                    cached_result = history_labels[0]
                    debug_log("[Match] Valid result cached: {}".format(cached_result))
            else:
                # 如果识别失败或者Unknown，可以考虑清空历史，或者保留，这取决于是否允许中间穿插杂帧。
                # 为了严格一致性，遇到不符合条件的帧时清空历史
                history_labels.clear()
        else:
            # 已有缓存结果，可以选择停止运行推理以节省资源，或仅供调试打印
            label = cached_result
            conf = 1.0

    # ---- 3. 串口输出与状态响应 ----
    frame_count += 1
    if (ENABLE_DEBUG_LOG and label is not None and
            (PRINT_EVERY == 0 or frame_count % PRINT_EVERY == 0)):
        fps = clock.fps()
        model_tag = "OBJ" if current_model_id == 'A' else "DIG"

        # 终端调试输出
        line = "[{}|F{:05d}] {} ({:.1f}%)  FPS={:.1f} Cached={}".format(
            model_tag, frame_count, label, conf * 100, fps, cached_result is not None)
        debug_log(line)

    # 响应单片机的请求
    if need_to_send_result:
        if ENABLE_RESULT_CACHE:
            result_to_send = cached_result
        elif label is not None and label != "Unknown":
            result_to_send = label
        else:
            result_to_send = None

        if result_to_send is not None:
            # 准备发送数据
            if current_model_id == 'A':
                out_id = LABEL_TO_ID.get(result_to_send, 'N')
            else:
                # 提取 digit_X 中的 X
                if result_to_send.startswith('digit_'):
                    out_id = result_to_send.split('_')[-1]
                else:
                    out_id = 'N'

            # 拼接并计算 CRC
            res_str = "RES:ID:{}".format(out_id)
            crc_val = calc_crc8(res_str)
            send_str = "{}:{:02X}\r\n".format(res_str, crc_val)

            uart.write(send_str)
            debug_log("[TX] " + send_str.strip())

            # 发送后可以设置等待 ACK 状态，也可以靠单片机发送 ACK 清除
            wait_for_ack = True
            need_to_send_result = False
        else:
            # 如果还没有识别出确定结果，可以不回复或回复等待，这里选择回复NONE或者不回复
            # 为了单片机不卡死，可以回复 RES:ID:NONE:CRC
            res_str = "RES:ID:NONE"
            crc_val = calc_crc8(res_str)
            send_str = "{}:{:02X}\r\n".format(res_str, crc_val)
            uart.write(send_str)
            debug_log("[TX Wait] " + send_str.strip())
            need_to_send_result = False
