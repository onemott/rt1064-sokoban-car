from machine import UART
import pyb
import struct
from pyb import LED
import sensor, image, time, math, tf
import os

# ===================== 硬件与配置定义 =====================
red = LED(1)
green = LED(2)
blue = LED(3)

# 关键配置：图片保存目录、配置文件路径
IMG_SAVE_DIR = "/sd/"
IMG_QUALITY = 99
LAST_NUM_FILE = "/sd/last_shoot_num.txt"  # 独立记录最后序号的配置文件

# ===================== 摄像头初始化（保持原有参数不变） =====================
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

# ===================== 核心功能1：获取上次的拍摄序号（双重保险） =====================
def get_last_shoot_num():
    """
    双重保险获取起始序号：
    1. 先扫描目录下所有.jpg图片，找到最大序号
    2. 再读取独立配置文件，取两者最大值
    """
    num_from_images = 0
    num_from_config = 0

    # --- 保险1：扫描现有图片 ---
    try:
        file_list = os.listdir(IMG_SAVE_DIR)
        for f in file_list:
            # 严格匹配：仅处理 .jpg 结尾，且文件名是纯数字的文件
            if f.endswith(".jpg"):
                file_name_no_ext = f[:-4]
                if file_name_no_ext.isdigit():  # 确保文件名是纯数字，避免干扰
                    try:
                        n = int(file_name_no_ext)
                        if n > num_from_images:
                            num_from_images = n
                    except ValueError:
                        continue
    except Exception as e:
        print(f"[提示] 扫描图片目录异常（可能无SD卡）：{e}")
        num_from_images = 0

    # --- 保险2：读取独立配置文件 ---
    try:
        with open(LAST_NUM_FILE, "r") as f:
            content = f.read().strip()
            if content.isdigit():
                num_from_config = int(content)
    except Exception as e:
        print(f"[提示] 未找到配置文件或读取异常：{e}")
        num_from_config = 0

    # --- 取最大值作为最终起始序号 ---
    final_start_num = max(num_from_images, num_from_config)
    print(f"[初始化] 图片扫描最大序号：{num_from_images}，配置文件记录序号：{num_from_config}，起始序号：{final_start_num + 1}")
    return final_start_num

# ===================== 核心功能2：保存当前序号到配置文件 =====================
def save_current_num(current_num):
    """把当前拍摄的序号写入独立配置文件，下次启动直接读取"""
    try:
        with open(LAST_NUM_FILE, "w") as f:
            f.write(str(current_num))
        print(f"[记录] 已更新配置文件，当前序号：{current_num}")
    except Exception as e:
        print(f"[警告] 写入配置文件失败：{e}")

# ===================== 主程序执行 =====================
if __name__ == "__main__":
    # 1. 获取起始序号
    save_img_num = get_last_shoot_num()

    # 2. 拍摄并保存图片
    print("[拍摄中] 正在采集图像...")
    blue.on()  # 蓝灯亮表示拍摄中

    try:
        # 跳过2帧，避免复位后的画面波动
        sensor.skip_frames(n=2)
        img = sensor.snapshot()

        # 序号+1，生成新文件名
        save_img_num += 1
        image_path = IMG_SAVE_DIR + str(save_img_num) + ".jpg"

        # 保存图片
        img.save(image_path, quality=IMG_QUALITY)
        print(f"[成功] 图片已保存：{image_path}")

        # 3. 更新配置文件（关键！记录本次的序号）
        save_current_num(save_img_num)

        # 成功状态提示
        blue.off()
        green.on()

    except Exception as e:
        blue.off()
        red.on()
        print(f"[失败] 拍摄或保存异常：{e}")

    # 4. 进入空循环，避免重复执行
    while True:
        time.sleep_ms(1000)
