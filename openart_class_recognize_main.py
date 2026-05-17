# ============================================================
# 双模型切换推理 - OpenART Plus 部署脚本（无屏幕版）
# 设备：逐飞科技 OpenART Plus（NXP i.MX RT1176）
#
# 模型 A - 物体识别（卡通角色）：
#       文件：loong_cnn_model_simple_int8_io_uint8.tflite
#       代码侧配置：A 模型切换到 QVGA，摄像头窗口固定为 224x224
#       输出：11 类标签（1背景+10角色），按 current_thresh 做阈值判定
#
# 模型 B - 数字识别：
#       文件：digit_cnn_model_simple_int8_io_uint8.tflite
#       代码侧配置：B 模型切换到 QQVGA，并在推理前执行灰度/二值化/腐蚀预处理
#       输出：10 类标签，按 current_thresh 做阈值判定
#
# 串口指令协议：
#   SWITCH:OBJECT → 切换到物体识别模型（Object）
#   SWITCH:DIGIT  → 切换到数字识别模型（Digit）
#   REQ:ID        → 请求当前识别结果
#   ACK:ID        → 确认收到结果，让 OpenART 重新进入等待/识别状态

#
#   注：SWITCH 收到即执行，由 MCU 端 150ms 周期重发兜底丢包；
#       确认后回传 2 次 SW_OK:OBJECT 或 SW_OK:DIGIT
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
MODEL_A_FRAMESIZE = sensor.QVGA
MODEL_A_WINDOWING = (224, 224)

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
MODEL_B_WINDOWING = (160, 120)       # 数字模型显式使用 160x120 窗口，避免继承 A 模型窗口

# ----- 通用配置 -----
ENABLE_RESULT_CACHE = True   # True=启用连续一致缓存，False=每帧直接输出当前识别结果
RESULT_CACHE_HISTORY_LEN = 1 # 连续多少帧一致后才锁存结果
PRINT_TOPK  = 3              # 预留调试参数，当前代码未使用
PRINT_EVERY = 3              # 每 N 帧打印一次（0 = 每帧都打）

# ----- 失败帧保存配置 -----
# 可选抓拍总开关：
#   False = 默认关闭抓拍，优先保证推理帧率
#   True  = 开启失败抓拍，失败时按 takephotos.py 的方式保存到 /sd/ 根目录
ENABLE_FAIL_FRAME_SAVE = False
DEBUG_LEDS_OFF = True  # 调试：True=关闭所有LED闪烁，减少干扰
FAIL_FRAME_DIR = "/sd/"
FAIL_FRAME_QUALITY = 99
FAIL_FRAME_LAST_NUM_FILE = "/sd/last_shoot_num.txt"
FAIL_FRAME_TRIGGER_STREAK = 3       # 连续多少帧同类失败后才触发一次抓拍

# ----- LAB 黄色箱子检测（已废弃，首点观察改为模型直接判定）-----
USE_LAB_CLASSIC_DETECTION = False         # True=LAB辅助检测, False=纯模型
# find_blobs 阈值格式：(L_min,L_max,A_min,A_max,B_min,B_max)  L:0-100 A/B:-128~127
YELLOW_THRESHOLD     = (66, 88, -128, 127, 17, 127)  # Classic 黄色箱子
LAB_CLASSIC_ROI_RATIO   = 0.7   # 画面中心检测区域占比
LAB_CLASSIC_PIXELS_MIN  = 10000     # 最小像素数，避免图像类别中的相似颜色触发
LAB_CLASSIC_AREA_MIN    = 10000     # 最小面积
DEBUG_LAB_CLASSIC_VISUAL = False  # True=框出检测色块+打印判定，调试完改回 False
# ==================== LED ====================
red   = LED(1)
green = LED(2)
blue  = LED(3)

# ==================== UART ====================
# OpenART Plus 可用用户串口：UART(5) / UART(11) / UART(12)
# UART(12) → TXD=LPSR_06  RXD=LPSR_07  ← 推荐
UART_BAUDRATE = 115200
# 当前 OpenART 固件的 machine.UART 构造函数不支持 rxbuf/timeout/timeout_char 等扩展关键字，
# 这里保持为已验证可运行的最小初始化方式；串口抗残包能力由下方的软件缓冲解析逻辑负责。
uart = UART(12, baudrate=UART_BAUDRATE)
UART_RX_BUFFER_MAX = 512
MODEL_SWITCH_MIN_INTERVAL_MS = 150
MODEL_SWITCH_WARMUP_FRAMES = 2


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

VALID_OBJECT_IDS = "ABCDEFGHIJN"
VALID_DIGIT_IDS = "0123456789N"

# 连续一致性校验、抓拍与串口交互状态
history_labels = []
history_len = RESULT_CACHE_HISTORY_LEN
cached_result = None
cached_result_generation = -1
wait_for_ack = False
need_to_send_result = False
result_generation = 0
pending_request_generation = None
pending_request_is_fresh = False
pending_request_seq = 0
pending_request_model_seq = 0
last_sent_time = 0
save_img_num = 0
uart_rx_buffer = ""
fail_capture_last_reason = None
fail_capture_streak = 0
fail_capture_armed = True
desired_model_id = None
desired_switch_seq = 0
current_model_seq = 0
last_switch_ack_model_id = None
last_switch_ack_seq = 0
switch_last_complete_ms = 0
switch_warmup_remaining = 0
last_result_packet_body = None
last_result_request_seq = 0
last_result_model_seq = 0


# ==================== 工具函数 ====================

def debug_log(*args):
    if not ENABLE_DEBUG_LOG:
        return
    print(*args)


def encode_result_to_protocol_id(model_id, result_label):
    """
    将当前模型的识别标签收敛为统一协议 ID。
    约束:
      - 物体模型仅允许 A-J / N
      - 数字模型仅允许 0-9 / N
    """
    out_id = 'N'

    if model_id == 'A':
        out_id = LABEL_TO_ID.get(result_label, 'N')
        if out_id not in VALID_OBJECT_IDS:
            debug_log("[PROTO] Invalid object id from label '{}': {}, fallback to N".format(
                result_label, out_id))
            out_id = 'N'
    else:
        if result_label and result_label.startswith('digit_'):
            candidate = result_label.split('_')[-1]
            if len(candidate) == 1 and candidate in VALID_DIGIT_IDS:
                out_id = candidate
            else:
                debug_log("[PROTO] Invalid digit label '{}', fallback to N".format(result_label))
        elif result_label not in (None, "Unknown"):
            debug_log("[PROTO] Unexpected non-digit label '{}', fallback to N".format(result_label))

    return out_id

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


def send_protocol_line(body, repeat=1, delay_ms=10):
    packet = "{}:{:02X}\r\n".format(body, calc_crc8(body))
    for i in range(repeat):
        uart.write(packet)
        if i + 1 < repeat and delay_ms > 0:
            time.sleep_ms(delay_ms)
    return packet.strip()


def send_switch_ack(model_id, switch_seq, status):
    global last_switch_ack_model_id, last_switch_ack_seq
    model_name = "OBJECT" if model_id == 'A' else "DIGIT"
    body = "SW_ACK:{}:{}:{}".format(model_name, switch_seq, status)
    sent = send_protocol_line(body, repeat=2, delay_ms=10)
    if status == "OK":
        last_switch_ack_model_id = model_id
        last_switch_ack_seq = switch_seq
    debug_log("[TX] " + sent)


def send_cached_result_packet():
    if last_result_packet_body is None:
        return False
    sent = send_protocol_line(last_result_packet_body)
    debug_log("[TX-RESEND] " + sent)
    return True

def check_classic_via_lab(img, verbose=True):
    """
    Box-only 黄色检测：画面中心 ROI 内是否有 Classic 黄色箱子色块。
    返回 True 表示检测到黄色（可能是 Classic 黄箱 or 皮卡丘等黄色角色），需模型验证。
    verbose=False 时仅画框不打印，用于每帧实时可视化。
    """
    if not USE_LAB_CLASSIC_DETECTION:
        return False

    w = img.width()
    h = img.height()
    roi_w = int(w * LAB_CLASSIC_ROI_RATIO)
    roi_h = int(h * LAB_CLASSIC_ROI_RATIO)
    roi = (w // 2 - roi_w // 2, h // 2 - roi_h // 2, roi_w, roi_h)

    if DEBUG_LAB_CLASSIC_VISUAL:
        img.draw_rectangle(roi, color=(255, 255, 255), thickness=1)

    yellow_blobs = img.find_blobs([YELLOW_THRESHOLD], roi=roi,
                                  pixels_threshold=LAB_CLASSIC_PIXELS_MIN,
                                  area_threshold=LAB_CLASSIC_AREA_MIN,
                                  merge=True)

    if DEBUG_LAB_CLASSIC_VISUAL and yellow_blobs:
        for b in yellow_blobs:
            img.draw_rectangle(b.rect(), color=(0, 255, 255), thickness=2)  # 青色框

    if DEBUG_LAB_CLASSIC_VISUAL and verbose:
        print("[LAB_DEBUG] yellow=%d blobs" % (len(yellow_blobs) if yellow_blobs else 0))

    return bool(yellow_blobs)


def get_last_shoot_num():
    """按当前代码逻辑读取起始序号：仅使用配置文件记录值。"""
    num_from_images = 0
    num_from_config = 0

    try:
        with open(FAIL_FRAME_LAST_NUM_FILE, "r") as f:
            content = f.read().strip()
            if content.isdigit():
                num_from_config = int(content)
    except Exception as e:
        print("[提示] 未找到配置文件或读取异常：{}".format(e))
        num_from_config = 0

    final_start_num = max(num_from_images, num_from_config)
    print("[初始化] 图片扫描最大序号：{}，配置文件记录序号：{}，起始序号：{}".format(
        num_from_images, num_from_config, final_start_num + 1))
    return final_start_num

def save_current_num(current_num):
    try:
        with open(FAIL_FRAME_LAST_NUM_FILE, "w") as f:
            f.write(str(current_num))
        print("[记录] 已更新配置文件，当前序号：{}".format(current_num))
    except Exception as e:
        print("[警告] 写入配置文件失败：{}".format(e))

def save_fail_frame(reason, label=None, conf=None):
    global save_img_num
    if not ENABLE_FAIL_FRAME_SAVE:
        return False

    print("[拍摄中] 失败触发抓拍，reason={} label={} conf={}".format(reason, label, conf))
    blue.on()
    try:
        sensor.skip_frames(n=2)
        img_to_save = sensor.snapshot()
        save_img_num += 1
        file_path = FAIL_FRAME_DIR + str(save_img_num) + ".jpg"
        img_to_save.save(file_path, quality=FAIL_FRAME_QUALITY)
        print("[成功] 图片已保存：{}".format(file_path))
        save_current_num(save_img_num)
        blue.off()
        green.on()
        return True
    except Exception as e:
        blue.off()
        red.on()
        print("[失败] 拍摄或保存异常：{}".format(e))
        return False

def update_fail_capture_state(fail_reason, label=None, conf=None):
    """
    失败抓拍节流：
      1. 仅当同一种失败原因连续出现 FAIL_FRAME_TRIGGER_STREAK 帧后才抓拍
      2. 同一段连续失败只抓拍一次，直到识别恢复成功后重新武装
    """
    global fail_capture_last_reason, fail_capture_streak, fail_capture_armed

    if not ENABLE_FAIL_FRAME_SAVE:
        return

    if fail_reason is None:
        fail_capture_last_reason = None
        fail_capture_streak = 0
        fail_capture_armed = True
        return

    if fail_reason == fail_capture_last_reason:
        fail_capture_streak += 1
    else:
        fail_capture_last_reason = fail_reason
        fail_capture_streak = 1
        fail_capture_armed = True

    if fail_capture_armed and fail_capture_streak >= FAIL_FRAME_TRIGGER_STREAK:
        if save_fail_frame(fail_reason, label, conf):
            fail_capture_armed = False

def settle_sensor_after_switch(discard_frames=3, delay_ms=40):
    """
    模型切换后的相机稳定过程。
    不使用 sensor.skip_frames(time=500)，避免当前固件在数字模型切换时偶发卡死。
    """
    for _ in range(discard_frames):
        time.sleep_ms(delay_ms)
        try:
            sensor.snapshot()
        except Exception as e:
            debug_log("[Switch] warmup snapshot skipped:", e)
            break

def normalize_uart_command(raw_cmd):
    """对串口命令做清洗、CRC校验、别名兼容。
    格式：CMD:CRC 或 CMD（无 CRC 时兼容旧版）
    CRC 为命令体 CMD 的 CRC8 十六进制（2 字符）。校验失败返回 None 丢弃。
    """
    s = raw_cmd.strip().upper()
    if not s:
        return None

    # 尝试提取 CRC 后缀（最后 :XX 两字符十六进制）
    last_colon = s.rfind(':')
    crc_ok = False
    if last_colon > 0 and len(s) - last_colon == 3:
        crc_str = s[last_colon + 1:]
        cmd_body = s[:last_colon]
        if all(c in '0123456789ABCDEF' for c in crc_str):
            expected = calc_crc8(cmd_body)
            try:
                if int(crc_str, 16) == expected:
                    crc_ok = True
                    s = cmd_body  # CRC 通过，用校验前的命令体继续
                else:
                    debug_log("[CRC] Fail on '{}' rx={} calc={:02X}".format(cmd_body, crc_str, expected))
                    return None
            except:
                debug_log("[CRC] Exception parsing CRC '{}', rejecting command.".format(crc_str))
                return None
    # 无 CRC 后缀或格式不匹配 → 兼容旧协议直接通过

    # 清洗：保留 A-Z、数字、冒号
    cleaned = []
    for ch in s:
        if ("A" <= ch <= "Z") or ("0" <= ch <= "9") or ch == ":":
            cleaned.append(ch)
    cmd = "".join(cleaned)
    if not cmd:
        return None

    if cmd.startswith("SWITCH:OBJECT:"):
        return cmd
    if cmd in ["SWITCH:OBJECT", "SWITCHOBJECT", "OBJECT"]:
        return "SWITCH:OBJECT"
    if cmd.startswith("SWITCH:DIGIT:"):
        return cmd
    if cmd in ["SWITCH:DIGIT", "SWITCHDIGIT", "DIGIT"]:
        return "SWITCH:DIGIT"
    if cmd.startswith("REQ:ID:"):
        return cmd
    if cmd == "REQ:ID" or cmd == "REQID":
        return "REQ:ID"
    if cmd in ["REQ:FRESH", "REQFRESH", "REQ:ID:FRESH", "REQIDFRESH"]:
        return "REQ:ID"
    if cmd.startswith("ACK:ID:"):
        return cmd
    if cmd == "ACK:ID" or cmd == "ACKID":
        return "ACK:ID"
    return cmd


def parse_protocol_command(cmd):
    parts = cmd.split(":")
    if len(parts) >= 2 and parts[0] == "SWITCH":
        target = parts[1]
        if target in ("OBJECT", "DIGIT"):
            seq = 0
            if len(parts) >= 3 and parts[2].isdigit():
                seq = int(parts[2])
            return ("SWITCH", target, seq, 0)
    if len(parts) >= 2 and parts[0] == "REQ" and parts[1] == "ID":
        req_seq = 0
        model_seq = 0
        if len(parts) >= 3 and parts[2].isdigit():
            req_seq = int(parts[2])
        if len(parts) >= 4 and parts[3].isdigit():
            model_seq = int(parts[3])
        return ("REQ:ID", None, req_seq, model_seq)
    if len(parts) >= 2 and parts[0] == "ACK" and parts[1] == "ID":
        req_seq = 0
        model_seq = 0
        if len(parts) >= 3 and parts[2].isdigit():
            req_seq = int(parts[2])
        if len(parts) >= 4 and parts[3].isdigit():
            model_seq = int(parts[3])
        return ("ACK:ID", None, req_seq, model_seq)
    return (cmd, None, 0, 0)


def queue_model_switch(target_model_id, switch_seq):
    global desired_model_id, desired_switch_seq, current_model_seq

    if switch_seq == 0:
        switch_seq = current_model_seq

    if last_switch_ack_model_id == target_model_id and last_switch_ack_seq == switch_seq:
        send_switch_ack(target_model_id, switch_seq, "OK")
        return

    if net is not None and current_model_id == target_model_id and desired_model_id is None:
        current_model_seq = switch_seq
        send_switch_ack(target_model_id, current_model_seq, "OK")
        return

    if desired_model_id == target_model_id and desired_switch_seq == switch_seq:
        return

    desired_model_id = target_model_id
    desired_switch_seq = switch_seq
    debug_log("[CMD] Queued switch -> {} seq={}".format(target_model_id, switch_seq))


def process_pending_model_switch():
    global desired_model_id, desired_switch_seq, current_model_seq
    global switch_last_complete_ms, switch_warmup_remaining

    if desired_model_id is None:
        return

    now = time.ticks_ms()
    if current_model_id != desired_model_id and time.ticks_diff(now, switch_last_complete_ms) < MODEL_SWITCH_MIN_INTERVAL_MS:
        return

    target_model_id = desired_model_id
    switch_seq = desired_switch_seq

    if net is not None and current_model_id == target_model_id:
        current_model_seq = switch_seq
        desired_model_id = None
        desired_switch_seq = 0
        send_switch_ack(target_model_id, current_model_seq, "OK")
        return

    debug_log("[Switch] Begin {} seq={}".format(target_model_id, switch_seq))
    reset_recognition_state(preserve_pending_request=False, begin_new_generation=True)
    if load_model(target_model_id):
        current_model_seq = switch_seq
        switch_warmup_remaining = MODEL_SWITCH_WARMUP_FRAMES
        switch_last_complete_ms = time.ticks_ms()
        desired_model_id = None
        desired_switch_seq = 0
        send_switch_ack(target_model_id, current_model_seq, "OK")
        debug_log("[Switch] Complete {} seq={}".format(target_model_id, current_model_seq))
    else:
        desired_model_id = None
        desired_switch_seq = 0
        switch_last_complete_ms = time.ticks_ms()
        send_switch_ack(target_model_id, switch_seq, "FAIL")
        debug_log("[Switch] Failed {} seq={}".format(target_model_id, switch_seq))


def handle_identification_request(req_seq, model_seq):
    if model_seq == 0:
        model_seq = current_model_seq

    if desired_model_id is not None:
        debug_log("[CMD] REQ ignored, switch pending")
        return

    if model_seq != 0 and current_model_seq != 0 and model_seq != current_model_seq:
        debug_log("[CMD] REQ ignored due to stale model seq req={} cur={}".format(
            model_seq, current_model_seq))
        return

    if wait_for_ack:
        if req_seq == last_result_request_seq and model_seq == last_result_model_seq:
            send_cached_result_packet()
        else:
            debug_log("[CMD] REQ ignored, waiting for ACK")
        return

    start_fresh_identification_request(req_seq=req_seq, model_seq=model_seq)


def handle_identification_ack(req_seq, model_seq):
    if not wait_for_ack:
        return

    if req_seq and req_seq != last_result_request_seq:
        debug_log("[CMD] ACK ignored stale req seq={}".format(req_seq))
        return
    if model_seq and model_seq != last_result_model_seq:
        debug_log("[CMD] ACK ignored stale model seq={}".format(model_seq))
        return

    debug_log("[CMD] Received ACK, resuming wait.")
    reset_recognition_state()

def process_uart_command(cmd):
    base_cmd, target, req_seq, model_seq = parse_protocol_command(cmd)

    if base_cmd == "SWITCH":
        queue_model_switch('A' if target == "OBJECT" else 'B', req_seq)
    elif base_cmd == "REQ:ID":
        handle_identification_request(req_seq, model_seq)
    elif base_cmd == "ACK:ID":
        handle_identification_ack(req_seq, model_seq)
    else:
        debug_log("[CMD] Unknown: '{}'".format(cmd))

def reset_recognition_state(preserve_pending_request=False, begin_new_generation=False):
    """重置识别和通信状态，用于模型切换或收到 ACK 后重新开始"""
    global history_labels, cached_result, cached_result_generation
    global wait_for_ack, need_to_send_result, result_generation, pending_request_generation
    global pending_request_is_fresh, pending_request_seq, pending_request_model_seq
    global last_result_packet_body, last_result_request_seq, last_result_model_seq

    if begin_new_generation:
        result_generation += 1

    history_labels.clear()
    cached_result = None
    cached_result_generation = -1
    wait_for_ack = False
    if preserve_pending_request and need_to_send_result:
        pending_request_generation = result_generation
    else:
        need_to_send_result = False
        pending_request_generation = None
        pending_request_is_fresh = False
        pending_request_seq = 0
        pending_request_model_seq = 0
    if not preserve_pending_request:
        last_result_packet_body = None
        last_result_request_seq = 0
        last_result_model_seq = 0
    debug_log("[State] Reset recognition and comm state. gen={}".format(result_generation))

def start_fresh_identification_request(req_seq=0, model_seq=0):
    """开启一次当前模型下的新鲜识别请求，禁止复用旧缓存。"""
    global history_labels, cached_result, cached_result_generation
    global wait_for_ack, need_to_send_result, result_generation, pending_request_generation
    global pending_request_is_fresh, pending_request_seq, pending_request_model_seq

    if model_seq == 0:
        model_seq = current_model_seq

    if pending_request_is_fresh and need_to_send_result and req_seq == pending_request_seq and model_seq == pending_request_model_seq:
        debug_log("[CMD] Duplicate request ignored while waiting fresh result. gen={}".format(result_generation))
        return

    result_generation += 1
    history_labels.clear()
    cached_result = None
    cached_result_generation = -1
    wait_for_ack = False
    need_to_send_result = True
    pending_request_generation = result_generation
    pending_request_is_fresh = True
    pending_request_seq = req_seq
    pending_request_model_seq = model_seq
    debug_log("[State] Fresh identification request started. gen={} req_seq={} model_seq={}".format(
        result_generation, req_seq, model_seq))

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
        windowing   = MODEL_A_WINDOWING
        model_name  = "物体识别(Object)"
    else:  # 'B'
        model_path  = MODEL_B_PATH
        model_labels = MODEL_B_LABELS[:]
        model_thresh = MODEL_B_THRESH
        framesize   = MODEL_B_FRAMESIZE
        windowing   = MODEL_B_WINDOWING
        model_name  = "数字识别(Digit)"

    # ---- 1. 卸载旧模型，释放内存 ----
    if net is not None:
        del net
        net = None
        gc.collect()
        debug_log("[Switch] Old model unloaded, GC done.")

    # ---- 2. 加载新模型 ----
    debug_log("=" * 40)
    debug_log("[Loading] {} -> {}".format(model_name, model_path))
    if not DEBUG_LEDS_OFF:
        red.on()   # 红灯：加载中

    try:
        # 先切相机配置并稳定，再把模型加载到 framebuffer，避免底层内存区互相踩踏。
        sensor.set_framesize(framesize)
        time.sleep_ms(60)
        debug_log("[Switch] Framesize changed to:", framesize)
        sensor.set_windowing(windowing)
        debug_log("[Switch] Windowing changed to:", windowing)
        settle_sensor_after_switch(discard_frames=2, delay_ms=30)

        net = tf.load(model_path, load_to_fb=True)
        gc.collect()

        # ---- 4. 更新全局状态 ----
        current_labels = model_labels
        current_thresh = model_thresh
        current_model_id = model_id
        if not DEBUG_LEDS_OFF:
            red.off()
            green.on()
        debug_log("[OK] Model loaded: {}".format(model_name))
        debug_log("      Labels: {}, Thresh: {:.2f}".format(
            len(current_labels), current_thresh))
        return True

    except Exception as e:
        if not DEBUG_LEDS_OFF:
            red.on()
            green.off()
        debug_log("[FAILED] Load error:", e)
        return False

    finally:
        debug_log("=" * 40)


def handle_uart_command():
    """
    检查串口缓冲区，累计读取所有可用字节，并解析完整字符串指令。
    使用缓冲区拼接残包，避免低 FPS 时因积压导致的命令截断。

    协议格式（优先按换行分帧）：
      SWITCH:OBJECT  → 切换到物体识别模型（卡通角色）
      SWITCH:DIGIT   → 切换到数字识别模型（0~9）
      REQ:ID         → 清空当前缓存并等待重新识别结果
      ACK:ID         → 确认收到结果
    """
    global uart_rx_buffer

    if not uart.any() and ("\r" not in uart_rx_buffer) and ("\n" not in uart_rx_buffer):
        return

    try:
        while uart.any():
            data = uart.read()
            if not data:
                break
            uart_rx_buffer += data.decode()

        if len(uart_rx_buffer) > UART_RX_BUFFER_MAX:
            debug_log("[CMD] UART RX buffer overflow, resync to next line.")
            tail = uart_rx_buffer[-UART_RX_BUFFER_MAX:]
            split_pos = tail.find("\n")
            uart_rx_buffer = tail[split_pos + 1:] if split_pos >= 0 else ""

        if "\r" not in uart_rx_buffer and "\n" not in uart_rx_buffer:
            return

        uart_rx_buffer = uart_rx_buffer.replace("\r", "\n")
        lines = uart_rx_buffer.split("\n")
        uart_rx_buffer = lines.pop()

        for raw_cmd in lines:
            cmd = normalize_uart_command(raw_cmd)
            if cmd is None:
                continue
            if cmd not in ["SWITCH:OBJECT", "SWITCH:DIGIT", "REQ:ID", "ACK:ID"] and ":" not in cmd[4:]:
                debug_log("[CMD RAW]", repr(raw_cmd))
            process_uart_command(cmd)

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

            infer_img = img
        else:
            infer_img = img
        # =======================================

        objs = tf.classify(net, infer_img, min_scale=1.0, scale_mul=0.5,
                           x_overlap=0.0, y_overlap=0.0)
        if not objs:
            return None, None

        scores = objs[0].output()

        # 对分类得分做排序，取 top1 结果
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
# 摄像头基础配置；模型切换时会按模型分别设置 framesize 和 windowing
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framerate(60)
sensor.set_framesize(MODEL_A_FRAMESIZE)       # 默认先按 A 模型对应的 framesize 启动
sensor.set_auto_whitebal(False)         # 关闭自动白平衡（LCD色温固定，无需自动）
sensor.set_auto_exposure(False, exposure_us=500) # 实测值：LCD自身亮度大，500μs合适
sensor.set_auto_gain(False)             # 关闭自动增益（封闭稳定光源下不需要）
sensor.set_windowing(MODEL_A_WINDOWING)
sensor.set_vflip(True)                  # 依据摄像头安装方向决定是否翻转
time.sleep_ms(100)
sensor.set_hmirror(True)
time.sleep_ms(100)
sensor.skip_frames(time=2000)


# ==================== 启动 & 加载默认模型 ====================
debug_log("#" * 50)
debug_log("#  Dual-Model Inference System Started")
debug_log("#  Commands: SWITCH:OBJECT[:SEQ] | SWITCH:DIGIT[:SEQ] | REQ:ID[:REQ_SEQ[:MODEL_SEQ]] | ACK:ID[:REQ_SEQ[:MODEL_SEQ]]")
debug_log("#  Result Cache: {}".format("ON" if ENABLE_RESULT_CACHE else "OFF"))
print("[配置] Fail Frame Save: {}".format("ON" if ENABLE_FAIL_FRAME_SAVE else "OFF"))
debug_log("#" * 50)

if ENABLE_FAIL_FRAME_SAVE:
    save_img_num = get_last_shoot_num()

# 上电预启动物体模型，车端首次 SWITCH:OBJECT / REQ:ID 无需等待加载
debug_log("[Init] Preloading object model A...")
load_model('A')
debug_log("[Init] Model A ready.")


# ==================== 主循环 ====================
frame_count = 0
clock = time.clock()

while True:
    clock.tick()
    handle_uart_command()
    process_pending_model_switch()
    img = sensor.snapshot()
    if not DEBUG_LEDS_OFF:
        blue.toggle()   # 蓝灯闪烁：表示正在采集帧

    fail_reason = None
    label = None
    conf = 0.0

    # ---- 1. 串口指令检测（非阻塞）----
    handle_uart_command()

    # ---- 2. 推理与连续一致性校验 ----
    if switch_warmup_remaining > 0:
        switch_warmup_remaining -= 1
        debug_log("[Switch] Warmup frame discarded, remain={}".format(switch_warmup_remaining))
    elif net is not None:
        if not ENABLE_RESULT_CACHE:
            label, conf = run_inference(img)
            cached_result = None
            cached_result_generation = -1
            history_labels.clear()
            if label is None or label == "Unknown":
                fail_reason = "unknown"
        else:
            # 仅当尚未产生确定结果时，才进行推理更新
            if cached_result is None:
                label, conf = run_inference(img)
                if label is not None and label != "Unknown":
                    if history_labels and label != history_labels[-1]:
                        fail_reason = "break"
                    # 记录历史
                    history_labels.append(label)
                    if len(history_labels) > history_len:
                        history_labels.pop(0)

                    # 校验是否连续 N 次一致
                    if len(history_labels) == history_len and all(l == history_labels[0] for l in history_labels):
                        cached_result = history_labels[0]
                        cached_result_generation = result_generation
                        debug_log("[Match] Valid result cached: {}".format(cached_result))
                else:
                    # 如果识别失败或者Unknown，可以考虑清空历史，或者保留，这取决于是否允许中间穿插杂帧。
                    # 为了严格一致性，遇到不符合条件的帧时清空历史
                    fail_reason = "unknown"
                    history_labels.clear()
            else:
                # 已有缓存结果，可以选择停止运行推理以节省资源，或仅供调试打印
                label = cached_result
                conf = 1.0
    update_fail_capture_state(fail_reason, label, conf)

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

    handle_uart_command()

    if fail_reason is not None:
        handle_uart_command()

    # 响应单片机的请求
    if need_to_send_result:
        if ENABLE_RESULT_CACHE:
            if (cached_result is not None and
                    cached_result_generation == result_generation and
                    pending_request_generation == result_generation):
                result_to_send = cached_result
            else:
                result_to_send = None
        elif label is not None and label != "Unknown":
            result_to_send = label
        else:
            result_to_send = None

        if result_to_send is not None:
            # 准备发送数据
            out_id = encode_result_to_protocol_id(current_model_id, result_to_send)
            result_body = "RES:ID:{}:{}:{}".format(
                out_id,
                pending_request_seq,
                pending_request_model_seq or current_model_seq)
            last_result_packet_body = result_body
            last_result_request_seq = pending_request_seq
            last_result_model_seq = pending_request_model_seq or current_model_seq
            sent = send_protocol_line(result_body)
            debug_log("[TX] " + sent)

            # 发送后可以设置等待 ACK 状态，也可以靠单片机发送 ACK 清除
            wait_for_ack = True
            need_to_send_result = False
            pending_request_generation = None
            pending_request_is_fresh = False
        else:
            # 切换模型后的新结果尚未锁定时，保持请求挂起，禁止发送上一代缓存或占位响应。
            pass
