# ============================================================
# 串口触发拍照脚本 - OpenART Plus 部署脚本
# 设备：逐飞科技 OpenART Plus (NXP i.MX RT1176)
#
# 工作流程：
#   1. 上电 -> 初始化摄像头 -> 打开 UART(12)
#   2. 主循环中持续 skip 新鲜帧，并检查 UART
#   3. 收到 's' (来自小车端 WiFi 收到 "BTN_RIGHT" 后的串口转发)
#      -> 拍照保存到 SD 卡 -> uart.write("photo_ok\r\n")
#      -> 小车 WiFi 将 "photo_ok" 原样回传到电脑，供 auto_control 的
#         wait_reply 阻塞解除，进入下一轮 uart_send
#
# 串口与 uart_cankao.py 完全一致：UART(12), 115200, readline()/write()
# ============================================================

import sensor, image, time
import os
from machine import UART
from pyb import LED

# ===================== 硬件与配置 =====================
red   = LED(1)
green = LED(2)
blue  = LED(3)

# 关键配置：图片保存目录、配置文件路径
IMG_SAVE_DIR = "/sd/"
IMG_QUALITY  = 99
LAST_NUM_FILE = "/sd/last_shoot_num.txt"  # 独立记录最后序号的配置文件

# 串口：与 uart_cankao.py 完全一致
# UART(12) -> TXD=LPSR_06  RXD=LPSR_07
uart = UART(2, baudrate=115200)


# ===================== 摄像头初始化（保持原有参数） =====================
sensor.reset()
sensor.set_pixformat(sensor.GRAYSCALE)
sensor.set_framesize(sensor.QQVGA)       # 320×240，与现有训练数据集分辨率一致
sensor.set_framerate(60)
sensor.set_auto_whitebal(False)         # 关闭自动白平衡（LCD色温固定，无需自动）
sensor.set_auto_exposure(False, exposure_us=500)  # 实测值：LCD自身亮度大，500μs合适
sensor.set_auto_gain(False)             # 关闭自动增益（封闭稳定光源下不需要）
sensor.set_vflip(True)
time.sleep_ms(100)
sensor.set_hmirror(True)
time.sleep_ms(100)
sensor.skip_frames(time=200)



# ===================== 核心功能1：获取上次的拍摄序号 =====================
def get_last_shoot_num():
    """
    从独立配置文件读取上次的最大序号。
    找不到/为空 返回 0，后续拍照从 1 开始。
    """
    num_from_config = 0
    try:
        with open(LAST_NUM_FILE, "r") as f:
            content = f.read().strip()
            if content.isdigit():
                num_from_config = int(content)
    except Exception as e:
        print("[提示] 未找到配置文件或读取异常:", e)
        num_from_config = 0
    print("[初始化] 配置文件记录序号: {}, 起始序号: {}".format(
        num_from_config, num_from_config + 1))
    return num_from_config


# ===================== 核心功能2：保存当前序号 =====================
def save_current_num(current_num):
    """把当前拍摄序号写入独立配置文件，下次启动直接读取"""
    try:
        with open(LAST_NUM_FILE, "w") as f:
            f.write(str(current_num))
        print("[记录] 已更新配置文件，当前序号:", current_num)
    except Exception as e:
        print("[警告] 写入配置文件失败:", e)


# ===================== 核心功能3：执行一次拍照 =====================
def do_shoot(current_num):
    """
    拍一张并保存到 SD 卡，成功返回 新的 num；失败返回传入的 num。
    LED 逻辑：
      - 拍摄中 蓝灯亮
      - 成功 绿灯亮短闪
      - 失败 红灯亮短闪
    """
    blue.on()
    new_num = current_num
    try:
        # 跳过2帧，避免曝光尚未稳定
        sensor.skip_frames(n=2)
        img = sensor.snapshot()
        # img = sensor.snapshot()
        # img.to_grayscale()
        # thresh = img.get_histogram().get_threshold().value()
        # img.binary([(thresh, 255)])
        # img.erode(1)
        new_num = current_num + 1
        image_path = IMG_SAVE_DIR + str(new_num) + ".jpg"
        img.save(image_path, quality=IMG_QUALITY)
        save_current_num(new_num)

        print("[成功] 图片已保存:", image_path)
        blue.off()
        green.on()
        time.sleep_ms(80)
        green.off()
    except Exception as e:
        blue.off()
        red.on()
        print("[失败] 拍摄或保存异常:", e)
        time.sleep_ms(200)
        red.off()
    return new_num


# ===================== 主循环（UART 触发式拍照）=====================
print("#" * 50)
print("#  Shoot-on-UART System Started")
print("#  等待小车端串口发来 's' 字符以触发拍照...")
print("#" * 50)

save_img_num = get_last_shoot_num()

# 持续滚动一些帧，让画面保持新鲜
sensor.skip_frames(time=500)

while True:
    # 持续拉取新画面（避免上一帧过旧），非阻塞
    sensor.snapshot()

    # 非阻塞检查 UART
    if uart.any():
        try:
            data = uart.readline()
            if not data:
                # 某些情况下 readline 可能返回空，尝试 read 全部
                try:
                    data = uart.read()
                except Exception:
                    data = None
            if data:
                # 注意：OpenART 的 MicroPython 上 bytes.decode() 不支持 keyword 参数，
                # 必须用位置参数 ('ascii', 'ignore')，
                # 否则会报 "_space_function doesn't take keyword arguments"。
                cmd = data.decode('ascii', 'ignore').strip().lower()
                print("[UART] 收到:", repr(cmd))
                # 收到 's' 或以 's' 开头（小车端可能追加换行/回车）即触发拍照
                if cmd == 's' or cmd.startswith('s'):
                    save_img_num = do_shoot(save_img_num)
                    # 向小车回传完成信号，小车 WiFi 透传回电脑端
                    # 由 auto_control 的 wait_reply 捕获以解除阻塞
                    uart.write("photo_ok\r\n")
                    print("[UART] -> photo_ok")
        except Exception as e:
            print("[UART] 读取/处理异常:", e)
            time.sleep_ms(50)

    # 小歇，降低空转 CPU
    time.sleep_ms(10)
