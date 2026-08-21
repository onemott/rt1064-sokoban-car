# ============================================================
# 单模型推理 - OpenART Plus 部署脚本（无屏幕版）
# 设备：逐飞科技 OpenART Plus（NXP i.MX RT1176）
#
# 模型 - 物体识别（卡通角色）：
#       文件：ZVZNet_mobilenetv2_11class_160_qat_flat_20260522_164058_int8_uint8_in_float_out.tflite
#       输入 uint8 / 输出 float32（保留 softmax 精度）
#       代码侧配置：摄像头窗口固定为 160x160，QVGA
#       输出：11 类标签（1背景+10角色），按 current_thresh 做阈值判定
#
# 串口指令协议：
#   REQ:ID        → 请求当前识别结果
#   ACK:ID        → 确认收到结果，让 OpenART 重新进入等待/识别状态
#
#   识别结果通过 UART 回传格式：RES:ID:X:CRC （X为 A-J，N代表负样本，CRC为前部分字符串的CRC8）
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

MODEL_PATH    = "/sd/ZVZNet_repvggmicro_11class_96_v4_0_repvggmicro_detailfusion_grouped192_20260815_225127_int8_uint8_in_float_out.tflite"
MODEL_LABELS  = [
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
MODEL_THRESH  = 0.10         # 单帧最低置信度（仅滤除明显噪声，真正的决策由小车端实现）
MODEL_FRAMESIZE = sensor.QVGA
MODEL_WINDOWING = (192,192)
# 连续识别结果一致的帧数；达到该次数后才通过串口发送识别结果。
CONSISTENT_FRAMES_REQUIRED = 5

# ----- 通用配置 -----
ENABLE_DIAG   = False       # True=每帧打印全部 11 类分数，False=仅打印决策结果
PRINT_EVERY   = 5      # 每 N 帧打印一次状态行（0 = 不打印）

# ----- FPS UART 发送配置 -----
ENABLE_FPS_UART = False       # 是否通过 UART 向小车发送帧率
FPS_SEND_EVERY  = 30         # 每 N 帧发送一次帧率（30 帧 ≈ 约 1 秒）

# ----- 识别结果记录配置 -----
# 每次响应 REQ:ID 时，将识别结果以 CSV 表格形式追加保存到 SD 卡。
ENABLE_RECOGNITION_LOG = True
RECOGNITION_LOG_PATH = "/sd/recognition_log.csv"

# ----- ACK 握手配置 -----
# 双摄架构下两个模型独立推理，无需 ACK 握手同步状态。
# 小车端通过 seq 号过滤过期响应，REQ 丢包时靠 180ms 超时重发即可。
ENABLE_ACK_HANDSHAKE = False  # True=旧行为(等ACK防重发), False=无ACK直接返结果

# ----- 失败帧保存配置 -----
ENABLE_FAIL_FRAME_SAVE = False
DEBUG_LEDS_OFF = True
FAIL_FRAME_DIR = "/sd/"
FAIL_FRAME_QUALITY = 99
FAIL_FRAME_LAST_NUM_FILE = "/sd/last_shoot_num.txt"
FAIL_FRAME_TRIGGER_STREAK = 3

# ----- LAB 黄色箱子检测（已废弃）-----
USE_LAB_CLASSIC_DETECTION = False
YELLOW_THRESHOLD     = (66, 88, -128, 127, 17, 127)
LAB_CLASSIC_ROI_RATIO   = 0.7
LAB_CLASSIC_PIXELS_MIN  = 10000
LAB_CLASSIC_AREA_MIN    = 10000
DEBUG_LAB_CLASSIC_VISUAL = False

# ==================== LED ====================
red   = LED(1)
green = LED(2)
blue  = LED(3)

# ==================== UART ====================
UART_BAUDRATE = 115200
uart = UART(12, baudrate=UART_BAUDRATE)
UART_RX_BUFFER_MAX = 512
# ==================== 全局状态 ====================
net = None
current_labels = MODEL_LABELS[:]
current_thresh = MODEL_THRESH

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

# 串口交互状态（决策由小车端实现，OpenART 仅做单帧识别+直出）
wait_for_ack = False
need_to_send_result = False
result_generation = 0
pending_request_generation = None
pending_request_is_fresh = False
pending_request_seq = 0
pending_request_model_seq = 0
save_img_num = 0
uart_rx_buffer = ""
fail_capture_last_reason = None
fail_capture_streak = 0
fail_capture_armed = True
last_result_packet_body = None
last_result_request_seq = 0
last_result_model_seq = 0
consistent_last_label = None
consistent_frame_count = 0


# ==================== 工具函数 ====================

def debug_log(*args):
    if not ENABLE_DEBUG_LOG:
        return
    print(*args)


def reset_consistency_state():
    global consistent_last_label, consistent_frame_count
    consistent_last_label = None
    consistent_frame_count = 0


def result_is_consistent(result_label):
    """连续帧结果一致达到要求时返回 True。"""
    global consistent_last_label, consistent_frame_count

    if result_label is None:
        reset_consistency_state()
        return False

    if result_label == consistent_last_label:
        consistent_frame_count += 1
    else:
        consistent_last_label = result_label
        consistent_frame_count = 1

    return consistent_frame_count >= CONSISTENT_FRAMES_REQUIRED


def encode_result_to_protocol_id(result_label):
    out_id = LABEL_TO_ID.get(result_label, 'N')
    if out_id not in VALID_OBJECT_IDS:
        debug_log("[PROTO] Invalid object id from label '{}': {}, fallback to N".format(
            result_label, out_id))
        out_id = 'N'
    return out_id


def calc_crc8(data_str):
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


def send_cached_result_packet():
    if last_result_packet_body is None:
        return False
    sent = send_protocol_line(last_result_packet_body)
    debug_log("[TX-RESEND] " + sent)
    return True


def append_recognition_log(result_label, out_id, conf, req_seq, model_seq,
                           response_body):
    """将已发送的识别结果追加到 SD 卡 CSV；记录失败不影响串口通信。"""
    if not ENABLE_RECOGNITION_LOG:
        return False

    need_header = False
    try:
        try:
            with open(RECOGNITION_LOG_PATH, "r") as f:
                need_header = not bool(f.read(1))
        except:
            need_header = True

        with open(RECOGNITION_LOG_PATH, "a") as f:
            if need_header:
                f.write("uptime_ms,request_seq,model_seq,label,object_id,confidence,response_body\r\n")

            uptime_ms = time.ticks_ms()
            safe_label = str(result_label).replace(",", "_")
            safe_body = str(response_body).replace(",", "_")
            f.write("{},{},{},{},{},{:.6f},{}\r\n".format(
                uptime_ms,
                req_seq,
                model_seq,
                safe_label,
                out_id,
                conf if conf is not None else 0.0,
                safe_body))
        return True

    except Exception as e:
        print("[警告] 识别结果写入 SD 卡失败：{}".format(e))
        return False


def check_classic_via_lab(img, verbose=True):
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
            img.draw_rectangle(b.rect(), color=(0, 255, 255), thickness=2)

    if DEBUG_LAB_CLASSIC_VISUAL and verbose:
        print("[LAB_DEBUG] yellow=%d blobs" % (len(yellow_blobs) if yellow_blobs else 0))

    return bool(yellow_blobs)


def get_last_shoot_num():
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


def normalize_uart_command(raw_cmd):
    s = raw_cmd.strip().upper()
    if not s:
        return None

    last_colon = s.rfind(':')
    if last_colon > 0 and len(s) - last_colon == 3:
        crc_str = s[last_colon + 1:]
        cmd_body = s[:last_colon]
        if all(c in '0123456789ABCDEF' for c in crc_str):
            expected = calc_crc8(cmd_body)
            try:
                if int(crc_str, 16) == expected:
                    s = cmd_body
                else:
                    debug_log("[CRC] Fail on '{}' rx={} calc={:02X}".format(cmd_body, crc_str, expected))
                    return None
            except:
                debug_log("[CRC] Exception parsing CRC '{}', rejecting command.".format(crc_str))
                return None

    cleaned = []
    for ch in s:
        if ("A" <= ch <= "Z") or ("0" <= ch <= "9") or ch == ":":
            cleaned.append(ch)
    cmd = "".join(cleaned)
    if not cmd:
        return None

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


def handle_identification_request(req_seq, model_seq):
    if ENABLE_ACK_HANDSHAKE and wait_for_ack:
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

    if base_cmd == "REQ:ID":
        handle_identification_request(req_seq, model_seq)
    elif base_cmd == "ACK:ID":
        if ENABLE_ACK_HANDSHAKE:
            handle_identification_ack(req_seq, model_seq)
    else:
        debug_log("[CMD] Unknown: '{}'".format(cmd))


def reset_recognition_state(preserve_pending_request=False, begin_new_generation=False):
    global wait_for_ack, need_to_send_result, result_generation, pending_request_generation
    global pending_request_is_fresh, pending_request_seq, pending_request_model_seq
    global last_result_packet_body, last_result_request_seq, last_result_model_seq

    if begin_new_generation:
        result_generation += 1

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
    reset_consistency_state()
    debug_log("[State] Reset recognition and comm state. gen={}".format(result_generation))


def start_fresh_identification_request(req_seq=0, model_seq=0):
    global wait_for_ack, need_to_send_result, result_generation, pending_request_generation
    global pending_request_is_fresh, pending_request_seq, pending_request_model_seq

    if pending_request_is_fresh and need_to_send_result and req_seq == pending_request_seq and model_seq == pending_request_model_seq:
        debug_log("[CMD] Duplicate request ignored while waiting fresh result. gen={}".format(result_generation))
        return

    result_generation += 1
    wait_for_ack = False
    need_to_send_result = True
    pending_request_generation = result_generation
    pending_request_is_fresh = True
    pending_request_seq = req_seq
    pending_request_model_seq = model_seq
    reset_consistency_state()
    debug_log("[State] Fresh identification request started. gen={} req_seq={} model_seq={}".format(
        result_generation, req_seq, model_seq))


def load_model():
    global net

    debug_log("=" * 40)
    debug_log("[Loading] Object model -> {}".format(MODEL_PATH))
    if not DEBUG_LEDS_OFF:
        red.on()

    try:
        # 卸载旧模型
        if net is not None:
            del net
            net = None
            gc.collect()
            debug_log("[Switch] Old model unloaded, GC done.")

        sensor.set_framesize(MODEL_FRAMESIZE)
        time.sleep_ms(60)
        debug_log("[Switch] Framesize changed to:", MODEL_FRAMESIZE)
        sensor.set_windowing(MODEL_WINDOWING)
        debug_log("[Switch] Windowing changed to:", MODEL_WINDOWING)

        # 相机稳定
        for _ in range(2):
            time.sleep_ms(30)
            try:
                sensor.snapshot()
            except Exception as e:
                debug_log("[Init] warmup snapshot skipped:", e)
                break

        net = tf.load(MODEL_PATH, load_to_fb=True)
        gc.collect()

        if not DEBUG_LEDS_OFF:
            red.off()
            green.on()
        debug_log("[OK] Model loaded: 物体识别(Object)")
        debug_log("      Labels: {}, Thresh: {:.2f}".format(len(MODEL_LABELS), MODEL_THRESH))
        return True

    except Exception as e:
        if not DEBUG_LEDS_OFF:
            red.on()
            green.off()
        debug_log("[FAILED] Load error:", e)
        return False

    finally:
        debug_log("=" * 40)


def handle_uart_input():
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
            if cmd not in ["REQ:ID", "ACK:ID"] and ":" not in cmd[4:]:
                debug_log("[CMD RAW]", repr(raw_cmd))
            process_uart_command(cmd)

    except Exception as e:
        debug_log("[CMD] UART read error:", e)


def run_inference(img):
    """
    执行单帧推理，返回 (label, conf)。
    小车端应负责多帧累积、阈值判定等决策逻辑，OpenART 只做原始识别。
    """
    if net is None:
        return None, None

    try:
        objs = tf.classify(net, img, min_scale=1.0, scale_mul=0.5,
                           x_overlap=0.0, y_overlap=0.0)
        if not objs:
            return None, None

        scores = objs[0].output()
        scores = [float(s) for s in scores]

        indexed = sorted(enumerate(scores), key=lambda x: x[1], reverse=True)
        top_idx, top_conf = indexed[0]
        label = current_labels[top_idx] if top_idx < len(current_labels) else "Unknown"

        # 诊断：打印全部类别分数（仅调试模式）
        if ENABLE_DIAG:
            debug_log("[Diag] All scores:")
            for idx, score in indexed:
                lbl = current_labels[idx] if idx < len(current_labels) else "?"
                bar = "#" * int(score * 40)
                debug_log("  {:2d} {:20s} {:.4f}  {}".format(idx, lbl, score, bar))

        return label, top_conf

    except Exception as e:
        debug_log("Inference error:", e)
        return None, None


# ==================== 摄像头初始化 ====================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framerate(60)
sensor.set_framesize(MODEL_FRAMESIZE)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False, exposure_us=450)
sensor.set_auto_gain(False)
sensor.set_windowing(MODEL_WINDOWING)
sensor.set_vflip(True)
time.sleep_ms(100)
sensor.set_hmirror(True)
time.sleep_ms(100)
sensor.skip_frames(time=1500)   # 至少 1.5 秒


# ==================== 启动 & 加载模型 ====================
debug_log("#" * 50)
debug_log("#  Single-Model Inference System Started (Object Only)")
debug_log("#  Commands: REQ:ID[:REQ_SEQ[:MODEL_SEQ]] | ACK:ID[:REQ_SEQ[:MODEL_SEQ]]")
print("[配置] 模型: {}  thresh={:.2f}".format(MODEL_PATH, MODEL_THRESH))
print("[配置] Fail Frame Save: {}".format("ON" if ENABLE_FAIL_FRAME_SAVE else "OFF"))
debug_log("#" * 50)

if ENABLE_FAIL_FRAME_SAVE:
    save_img_num = get_last_shoot_num()

load_model()
debug_log("[Init] Object model ready.")


# ================================================================
#  小车端（MCU）推荐决策伪代码（写在 MCU 固件中，不在此脚本执行）
# ================================================================
#
#  OpenART 每次收到 REQ:ID 后，连续指定帧数结果一致才返回 RES:ID:X。
#  MCU 还可以通过以下方式做进一步决策：
#
#  --- 方案 A：多帧标签投票（最简单）---
#
#    results = []
#    for i in range(5):              # 连续请求 5 次
#        uart_send("REQ:ID")
#        resp = uart_recv()          # 收到 "RES:ID:X:..."
#        results.append(resp.id)     # X = A~J 或 N
#        delay(100ms)
#
#    # 取出现次数最多的标签
#    final = majority_vote(results)
#    if final != 'N' and count(final) >= 3:
#        确认识别 = final
#    else:
#        识别失败
#
#  --- 方案 B：带置信度的加权累积（更精准，需扩展协议）---
#
#    如需更精准的决策，可在 RES:ID 协议中增加置信度字段：
#      协议: RES:ID:X:CONF:SEQ:...
#      MCU 累积多次响应的 (类别, 置信度)，取平均置信度最高且
#      与第二名差距 > MARGIN 的类别。
#
#  --- 阈值调节建议 ---
#
#   MODEL_THRESH = 0.10 时 OpenART 几乎不过滤（仅挡明显噪音）。
#   如需 MCU 做更严格的过滤，调高 OpenART 阈值或由 MCU 自行判断。
#
# ================================================================

# 加在 L587 之后,main loop 之前
for _ in range(3):
    img = sensor.snapshot()
    if net is not None:
        run_inference(img)
gc.collect()
# ==================== 主循环 ====================
# 每帧持续推理，收到 REQ:ID 后等待连续指定帧数结果一致再返回
frame_count = 0
clock = time.clock()

while True:
    clock.tick()
    handle_uart_input()
    img = sensor.snapshot()
    if not DEBUG_LEDS_OFF:
        blue.toggle()

    label = None
    conf = 0.0

    # ---- 1. 串口 ----
    handle_uart_input()

    # ---- 2. 单帧推理 ----
    if net is not None:
        label, conf = run_inference(img)

    # ---- 3. 收到 REQ:ID → 连续指定帧数结果一致后发送 ----
    result_label = None
    result_ready = False
    if need_to_send_result and label is not None:
        # 低于阈值的识别结果以 Unknown (N) 回应
        if conf < current_thresh:
            result_label = "Unknown"
        else:
            result_label = label

        result_ready = result_is_consistent(result_label)
    elif need_to_send_result:
        reset_consistency_state()

    if need_to_send_result and result_ready:
        out_id = encode_result_to_protocol_id(result_label)
        result_body = "RES:ID:{}:{}:{}".format(
            out_id,
            pending_request_seq,
            pending_request_model_seq)
        last_result_packet_body = result_body
        last_result_request_seq = pending_request_seq
        last_result_model_seq = pending_request_model_seq
        sent = send_protocol_line(result_body)
        if ENABLE_DEBUG_LOG:
            debug_log("[TX] " + sent)

        append_recognition_log(
            result_label,
            out_id,
            conf,
            pending_request_seq,
            pending_request_model_seq,
            result_body)

        wait_for_ack = ENABLE_ACK_HANDSHAKE
        need_to_send_result = False
        pending_request_generation = None
        pending_request_is_fresh = False
        reset_consistency_state()

    # ---- 4. 调试打印 & FPS 发送 ----
    frame_count += 1
    if (ENABLE_DEBUG_LOG and PRINT_EVERY > 0 and label is not None and
            frame_count % PRINT_EVERY == 0):
        fps = clock.fps()
        line = "[F{:05d}] {} ({:.1f}%)  FPS={:.1f}".format(
            frame_count, label, conf * 100, fps)
        debug_log(line)

    if ENABLE_FPS_UART and FPS_SEND_EVERY > 0 and \
            frame_count % FPS_SEND_EVERY == 0:
        fps = clock.fps()
        fps_body = "FPS:{:.1f}".format(fps)
        send_protocol_line(fps_body)

    handle_uart_input()
