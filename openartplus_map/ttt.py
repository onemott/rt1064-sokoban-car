import sensor, time
from ulab import numpy as np
from machine import UART
import struct

# ===================== 颜色阈值 =====================
thresholds = {
    "gray": [(20, 100, -10, 35, -80, -10)],#(27, 100, -6, 30, -80, 30),(17, 94, -15, 45, -69, -12)，(20, 100, -10, 45, -80, -10)
    "yellow": [(39, 100, -51, 29, 30, 127)],
    "red": [(53, 76, 67, 127, -74, -50)],
    "green": [(50, 88, -128, -50, 0, 96)],#(60, 100, -128, -60, -28, 96),(57, 100, -128, -13, -56, 54)
    "blue": [(29, 52, -6, 94, -128, -85)],#(29, 52, -6, 94, -128, -73),(27, 52, -6, 94, -128, -56)
    "tnt": [(0, 100, 44, 127, -47, 58)]
}

# ===================== 全局字典 =====================
g = {
    "x": 0, "y": 0, "w": 0, "h": 0,
    "grid_rows": 14, "grid_cols": 10,

    "grid": np.ones((16, 12), dtype=np.int8),
    "pre_pre_grid": np.full((16, 12), 1, dtype=np.int8),
    "pre_grid": np.full((16, 12), 1, dtype=np.int8),

    "change_max": 2,
    "pre_blob": None,
    "grid_send_key": False,
    "pre_grid_num": 0,
    "grid_num": 0,
    "grid_init": False,

    "scale_x": 0.0,
    "scale_y": 0.0,
    "offset_x": 0.0,
    "offset_y": 0.0,

    "kalman_F": np.array([[1,0,1,0],[0,1,0,1],[0,0,1,0],[0,0,0,1]], dtype=np.float),
    "kalman_H": np.array([[1,0,0,0],[0,1,0,0]], dtype=np.float),
    "kalman_P": np.eye(4, dtype=np.float) * 1000,
    "kalman_Q": np.eye(4, dtype=np.float) * 0.01,
    "kalman_R": np.eye(2, dtype=np.float) * 0.5,
    "state_x": np.array([0,0,0,0], dtype=np.float),
    "matrix_init": False,

    "green": (),
    "green_send": False,
    "gray_find": True,
    "gray_find_num": 0,
    "row":0,
    "col":0,
    "pre_row":0,
    "pre_col":0,

    "yellow_num": 0, "pre_yellow_num": 0,
    "yellow_first": True,
    "yellow_grid": [], "yellow": [],

    "tnt_num": 0, "pre_tnt_num": 0,
    "tnt_first": True,
    "tnt_grid": [], "tnt": [],

    "red_num": 0, "pre_red_num": 0,
    "red": [], "red_grid": [],

    "send_all": False,
    "yellow_send": False,
    "red_send": False,
    "tnt_send": False,

    "grid_cell_w": 1, "grid_cell_w2": 1,
    "grid_cell_h1": 1, "grid_cell_h2": 1,

    "frist_send_green": True,
    "op": False,
    "green_op": False,      #与op一同设置，pc测试为True，上车为False
    # "op": True,
    # "green_op": True,   #与op一同设置，pc测试为True，上车为False

    "find_blue": False,

    "uart_rx_buffer": b"",
    "last_send_time": 0,

    "pre_green": (0, 0, 0, 0),
    "ok": False,
    "blueok": 17
}

# ===================== 串口初始化 =====================
uart = UART(12, 115200, bits=8, parity=None, stop=1, timeout_char=1000)

# ===================== 串口接收 =====================
def commun_in():
    if uart.any():
        g["uart_rx_buffer"] += uart.read(uart.any())
    end = g["uart_rx_buffer"].find(b"@*")
    if end == -1:
        return None
    frame = g["uart_rx_buffer"][:end]
    g["uart_rx_buffer"] = g["uart_rx_buffer"][end+2:]
    frame = frame.strip().replace(b" ", b"").replace(b"\r", b"").replace(b"\n", b"").replace(b"\x00", b"")
    return frame

# ===================== 发送地图 =====================
def send_grid(grid):
    uart.write("MAP:")
    for row in range(16):
        row_data = [int(grid[row][col]) for col in range(12)]
        data = struct.pack("<bbbbbbbbbbbb", *row_data)
        uart.write(data)
        print(row_data)
    uart.write("@*")

# ===================== 发送小车坐标 =====================
def send_grid_item(row, col):
    row = max(10, min(100, int(row)))
    col = max(10, min(140, int(col)))
    if g["frist_send_green"]:
        uart.write("CAR:")
        print("car:")
        print(f"row ={g["row"]},col ={g["col"]}")
    else:
        uart.write("@")
    uart.write(struct.pack("<BB", row, col))
    if g["frist_send_green"]:
        uart.write("@*")
        g["frist_send_green"] = False

# ===================== 通用发送 =====================
def commun_send(send_list, threshold):
    if threshold == thresholds["yellow"]:
        uart.write("BOX:")
        print("yellow:")
    elif threshold == thresholds["red"]:
        uart.write("END:")
        print("end:")
    elif threshold == thresholds["tnt"]:
        uart.write("TNT:")
        print("tnt:")
    uart.write(struct.pack("<b", len(send_list)))
    for item in send_list:
        r = max(1, min(10, int(item["row"])))
        c = max(1, min(14, int(item["col"])))
        print(f"row = {r},col = {c}")
        # print(r)
        # print(c)
        uart.write(struct.pack("<bb", r, c))
    uart.write("@*")

# ===================== 网格比较 =====================
def grids_equal(a, b):
    for i in range(16):
        for j in range(12):
            if a[i][j] != b[i][j]:
                return False
    return True

# ===================== 扫描墙壁 =====================
def find_gray_threshold():
    g["grid"] = np.full((16, 12), 1, dtype=np.int8)
    roi_y = g["y"] + round(g["grid_cell_h1"] / 2)
    g["grid_num"] = 0
    for col in range(g["grid_cols"]):
        for row in range(g["grid_rows"]):

            roi_x = g["x"] + round((g["grid_cell_w"]+g["grid_cell_w2"])/3) + int(row*((g["grid_cell_w"]+g["grid_cell_w2"])/2))
            roi=(roi_x, roi_y,4,4)
            # img.draw_rectangle(roi, color=(255,255,255))
            if img.find_blobs(thresholds["gray"], roi=(roi_x, roi_y,4,4), pixels_threshold=10):
                img.draw_rectangle(roi, color=(255,255,255))
                g["grid_num"] +=1
            else:
                g["grid"][row+1][10-col] = 0
        roi_y += g["grid_cell_h1"] if col%4==0 else g["grid_cell_h2"]

    same1 = grids_equal(g["grid"], g["pre_grid"])
    same2 = grids_equal(g["pre_grid"], g["pre_pre_grid"])

    if same1 and same2:
        g["gray_find_num"] = 7
    else:
        for i in range(16):
            for j in range(12):
                g["pre_pre_grid"][i][j] = g["pre_grid"][i][j]
                g["pre_grid"][i][j] = g["grid"][i][j]

# ===================== 色块分割通用函数 =====================
def common_cut(blob, threshold):
    if g["grid_cell_w"] <= 0 or (g["grid_cell_h1"] + g["grid_cell_h2"]) <= 0:
        return

    w_num = max(1, round(blob.w() / g["grid_cell_w"]))
    h_num = max(1, round(blob.h() / ((g["grid_cell_h1"] + g["grid_cell_h2"]) / 2)))

    if w_num * h_num == 1:
        data = {"cx": blob.cx(), "cy": blob.cy()}
        if threshold == thresholds["yellow"]:
            g["yellow"].append(data)
        elif threshold == thresholds["red"]:
            g["red"].append(data)
        elif threshold == thresholds["tnt"]:
            g["tnt"].append(data)
        return

    gw = blob.w() / w_num / 2
    gh = blob.h() / h_num / 2
    for a in range(w_num):
        cx = blob.cx() if (a == 0 and w_num == 1) else (blob.x() + gw + a * gw * 2)
        for b in range(h_num):
            cy = blob.cy() if (b == 0 and h_num == 1) else (blob.y() + gh + b * gh * 2)
            if img.find_blobs(threshold, roi=(int(cx), int(cy), 2, 2), pixels_threshold=3, area_threshold=3):
                data = {"cx": cx, "cy": cy}
                if threshold == thresholds["yellow"]:
                    g["yellow"].append(data)
                elif threshold == thresholds["red"]:
                    g["red"].append(data)
                elif threshold == thresholds["tnt"]:
                    g["tnt"].append(data)

# ===================== 绿色小车识别 =====================
def find_green_threshold():
    if not g["matrix_init"]:
        return

    # ===================== 滑动窗口核心参数 =====================
    # 窗口大小：3个网格宽度（可根据实际调整）
    window_size_grid = 3
    # 每个网格的像素宽度
    cell_w = (g["grid_cell_w"] + g["grid_cell_w2"]) / 2
    cell_h = (g["grid_cell_h1"] + g["grid_cell_h2"]) / 2
    # 窗口像素大小
    window_w = int(window_size_grid * cell_w)
    window_h = int(window_size_grid * cell_h)

    # ===================== 滑动窗口ROI计算 =====================
    if g["pre_green"] == (0, 0, 0, 0):
        # 第一帧：全图搜索
        search_roi = (g["x"], g["y"], g["w"], g["h"])
    else:
        # 后续帧：以上一帧小车中心为中心的滑动窗口
        pre_cx = g["pre_green"][0] + g["pre_green"][2] / 2
        pre_cy = g["pre_green"][1] + g["pre_green"][3] / 2

        # 计算窗口左上角坐标
        win_x = int(pre_cx - window_w / 2)
        win_y = int(pre_cy - window_h / 2)

        # 限制窗口不超出地图边界
        win_x = max(g["x"], win_x)
        win_y = max(g["y"], win_y)
        win_w = min(window_w, g["x"] + g["w"] - win_x)
        win_h = min(window_h, g["y"] + g["h"] - win_y)

        search_roi = (win_x, win_y, win_w, win_h)

    # ===================== 只在滑动窗口内搜索小车 =====================
    blobs = img.find_blobs(
        thresholds["green"],
        roi=search_roi,
        pixels_threshold=10,
        area_threshold=10,
        merge=True
    )

    if blobs:
        gg = max(blobs, key=lambda v: v.pixels())
        x, y, w, h = (gg.x(), gg.y(), gg.w(), gg.h())

        # print(f"x ={x},y ={y},w = {w}, h = {h}")

        if x > 200:
            x += 0.9
        else:
            x -= 0.5

        if y > 135:
            y += 2.5
        else:
            y += 0.5

        pre_x, pre_y, pre_w, pre_h = g["pre_green"]

        #滤波防抖
        if pre_x != 0 and pre_y != 0:
            alpha_x = 0.9
            alpha_y = 0.9
            alpha_w = 0.5
            alpha_h = 0.5
            new_x = alpha_x * x + (1 - alpha_x) * pre_x
            new_y = alpha_y * y + (1 - alpha_y) * pre_y
            new_w = alpha_w * w + (1 - alpha_w) * pre_w
            new_h = alpha_h * h + (1 - alpha_h) * pre_h
        else:
            new_x = x
            new_y = y
            new_w = w
            new_h = h

        # 色块中心自适应计算
        if new_w / new_h > 1.9:
            cx = new_x + new_w / 2
            cy = new_y + new_h
        elif new_w / new_h < 0.75:
            cy = new_y + new_h / 2
            cx = new_x
        else:
            cx = new_x + int(new_w / 2)
            cy = new_y + int(new_h / 2)

        g["pre_green"] = (new_x, new_y, new_w, new_h)

        # + 0.5居中 + 平缓偏移(0)
        gx = (cx - g["offset_x"]) * g["scale_x"] + 0.5

        gy = (cy - g["offset_y"]) * g["scale_y"] + 0.5
        # 卡尔曼滤波运算
        g["state_x"] = np.dot(g["kalman_F"], g["state_x"])
        g["kalman_P"] = np.dot(np.dot(g["kalman_F"], g["kalman_P"]), g["kalman_F"].T) + g["kalman_Q"]
        z = np.array([gx, gy], dtype=np.float)
        y_kf = z - np.dot(g["kalman_H"], g["state_x"])
        S = np.dot(np.dot(g["kalman_H"], g["kalman_P"]), g["kalman_H"].T) + g["kalman_R"]
        K = np.dot(np.dot(g["kalman_P"], g["kalman_H"].T), np.linalg.inv(S))
        g["state_x"] += np.dot(K, y_kf)
        g["kalman_P"] = np.dot(np.eye(4) - np.dot(K, g["kalman_H"]), g["kalman_P"])

        # 输出限幅，无强制锚定
        x_out, y_out = g["state_x"][0], g["state_x"][1]
        g["row"] = max(1.0, min(14.0, x_out))*10
        g["col"] = 110 - max(1.0, min(10.0, y_out))*10

        if g["pre_row"] != 0 and g["pre_col"] != 0:

            alpha_row = 0.9
            alpha_col = 0.9

            # print(f"row ={g["row"]},col ={g["col"]}")

            g["row"] = round(alpha_row*g["row"] + (1 - alpha_row)*g["pre_row"])
            g["col"] = round(alpha_col*g["col"] + (1 - alpha_col)*g["pre_col"])

            # print(f"row ={g["row"]},col ={g["col"]}")

            g["pre_row"] = g["row"]
            g["pre_col"] = g["col"]
        else:
            g["pre_row"] = g["row"]
            g["pre_col"] = g["col"]

        if g["green_op"]:
            g["green_send"] = True

        # 绘制
        # print(f"row ={g["row"]},col ={g["col"]}")
        # img.draw_rectangle((gg.x(), gg.y(), w, h), color=(255, 255, 255))
        # img.draw_cross(int(cx), int(cy), color=(0, 0, 0), size=3)
        # img.draw_rectangle(search_roi, color=(0, 255, 0), thickness=1)
        # print(int(110 - col*10), int(row*10))

        if g["green_send"]:
            send_grid_item(int(g["col"]),int( g["row"]))
            g["green_send"] = False

    else:
        # 窗口内没找到小车：重置pre_green，下一帧全图搜索
        g["pre_green"] = (0, 0, 0, 0)

# ===================== 扫描黄色箱子 =====================
def show_yellow_threshold():
    g["yellow_grid"].clear()
    for item in g["yellow"]:
        try:
            cx, cy = int(item["cx"]), int(item["cy"])
            r = int((cx - g["x"]) / ((g["grid_cell_w"] + g["grid_cell_w2"]) / 2)) + 1
            c = int((cy - g["y"]) / ((g["grid_cell_h1"] + g["grid_cell_h2"]) / 2)) + 1
            r = max(1, min(14, r))
            c = max(1, min(10, c))
            img.draw_rectangle((cx, cy, 4, 4), color=(0, 0, 0))
            g["yellow_grid"].append({"row": 11 - c, "col": r})
        except:
            continue
    g["yellow"].clear()

def find_yellow_threshold_num():
    g["yellow"].clear()
    blobs = img.find_blobs(thresholds["yellow"], roi=(g["x"], g["y"], g["w"], g["h"]), pixels_threshold=40, area_threshold=10, merge=True)
    for b in blobs:
        common_cut(b, thresholds["yellow"])

# ===================== 扫描TNT =====================
def show_tnt_threshold():
    g["tnt_grid"].clear()
    for item in g["tnt"]:
        try:
            cx, cy = int(item["cx"]), int(item["cy"])
            r = int((cx - g["x"]) / g["grid_cell_w"]) + 1
            c = int((cy - g["y"]) / ((g["grid_cell_h1"] + g["grid_cell_h2"]) / 2)) + 1
            r = max(1, min(14, r))
            c = max(1, min(10, c))
            # img.draw_rectangle((cx, cy, 4, 4), color=(0, 0, 0))
            g["tnt_grid"].append({"row": 11 - c, "col": r})
        except:
            continue
    g["tnt"].clear()

def find_tnt_threshold_num():
    g["tnt"].clear()
    blobs = img.find_blobs(thresholds["tnt"], roi=(g["x"], g["y"], g["w"], g["h"]), pixels_threshold=80, area_threshold=80, merge=True)
    for b in blobs:
        common_cut(b, thresholds["tnt"])
    g["tnt_num"] = len(g["tnt"])
    if g["tnt_num"] != g["pre_tnt_num"] and g["tnt_first"]:
        g["pre_tnt_num"] = g["tnt_num"]
        g["tnt_first"] = False
    elif g["tnt_num"] != g["pre_tnt_num"] and not g["tnt_first"]:
        # time.sleep_ms(1700)
        g["pre_tnt_num"] = g["tnt_num"]

# ===================== 扫描红色终点 =====================
def show_red_threshold():
    g["red_grid"].clear()
    for item in g["red"]:
        try:
            cx, cy = int(item["cx"]), int(item["cy"])
            r = int((cx - g["x"]) / ((g["grid_cell_w"] + g["grid_cell_w2"]) / 2)) + 1
            c = int((cy - g["y"]) / ((g["grid_cell_h1"] + g["grid_cell_h2"]) / 2)) + 1
            r = max(1, min(14, r))
            c = max(1, min(10, c))
            img.draw_rectangle((cx, cy, 4, 4), color=(255, 255, 255))
            g["red_grid"].append({"row": 11 - c, "col": r})
        except:
            continue

def find_red_threshold_num():
    g["red"].clear()
    blobs = img.find_blobs(thresholds["red"], roi=(g["x"], g["y"], g["w"], g["h"]), pixels_threshold=85, area_threshold=85, merge=True)
    for b in blobs:
        common_cut(b, thresholds["red"])

# ===================== 初始化 =====================
def all_init():
    g["grid_init"] = False
    g["matrix_init"] = False
    g["frist_send_green"] = True
    g["gray_find"] = True
    g["gray_find_num"] = 0
    g["yellow_send"] = False
    g["red_send"] = False
    g["tnt_send"] = False
    g["send_all"] = False
    g["green_op"] = False
    g["op"] = False
    g["find_blue"] = False
    # g["state_x"] = np.array([7,5,0,0], dtype=np.float)
    g["pre_green"] = (0, 0, 0, 0)
    g["green_send"] = False
    g["ok"] = False
    g["blueok"] = 17

# ===================== 摄像头初始化 =====================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_auto_exposure(False, 550)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.skip_frames(time=2000)
clock = time.clock()

# ===================== 主循环 =====================
while True:
    clock.tick()
    img = sensor.snapshot().lens_corr(2.0)
    cmd = commun_in()
    if cmd:
        if cmd == b"BOX":
            g["yellow_send"] = True
        elif cmd == b"GRID":
            g["gray_find"] = True
            g["gray_find_num"] = 0
        elif cmd == b"END":
            g["red_send"] = True
        elif cmd == b"TNT":
            g["tnt_send"] = True
        elif cmd == b"INIT":
            # print("INIT")
            all_init()
        elif cmd == b"SEND":
            # print("SEND")
            g["op"] = True
            g["yellow_send"] = True
            g["red_send"] = True
            g["tnt_send"] = True
            g["send_all"] = True

        elif cmd == b"GREEN":
            g["green_op"] = True

    if not g["grid_init"]:
        bs = img.find_blobs(thresholds["gray"], roi=(0,50,320,220), pixels_threshold=3000)
        if bs:
            # print("op")
            # for b in bs:
            #     x = b.x()
            #     y = b.y()
            #     w = b.w()
            #     h = b.h()
            #     print(f"x ={b.x()},y ={b.y()},w = {b.w()}, h = {b.h()}")
            g["x"],g["y"],g["w"],g["h"] = max(bs, key=lambda v:v.area()).rect()
            gx = g["x"]
            gy = g["y"]
            gw = g["w"]
            gh = g["h"]
            g["grid_init"] = True
            uart.write(struct.pack("<bbbbbbb", 0, 0, 0, 0, 0, 0, 0))

    if g["grid_init"] and g["op"]:
        # print(g["find_blue"])
        if not g["find_blue"]:
            print("test")
            bs = img.find_blobs(thresholds["blue"], roi=(g["x"],g["y"],g["w"],g["h"]), pixels_threshold=3000,area_threshold=3000,merge = True,margin=g["blueok"])
            if bs:
                # for b in bs:
                #     img.draw_rectangle((b.x(),b.y(),b.w(),b.h()), color=(255,255,255))
                #     print(f"x ={b.x()},y ={b.y()},w = {b.w()}, h = {b.h()}")
                nb = max(bs, key=lambda v:v.area())
                g["x"],g["y"],g["w"],g["h"] = nb.rect()

                print(g["w"] / g["h"])

                if g["w"] / g["h"] > 1.39 and g["w"] / g["h"] < 1.46:
                    # print("ok")
                    g["ok"] = True
                    g["matrix_init"] = True
                    g["find_blue"] = True

                    # g["x"] += 1
                    # g["y"] += 1
                    # g["w"] -= 1
                    # g["h"] -= 2
                    g["grid_cell_w"] = int(g["w"]/g["grid_rows"])
                    g["grid_cell_h1"] = int(g["h"]/g["grid_cols"])
                    g["grid_cell_w2"] = round(g["w"]/g["grid_rows"])
                    g["grid_cell_h2"] = round(g["h"]/g["grid_cols"])

                    # print(g["grid_cell_w"])
                    # print(g["grid_cell_w2"])
                    # print(g["grid_cell_h1"])
                    # print(g["grid_cell_h2"])

                    g["scale_x"] = 14.0 / g["w"]
                    g["scale_y"] = 10.0 / g["h"]
                    g["offset_x"] = g["x"]
                    g["offset_y"] = g["y"]
                else:
                    g["x"] = gx
                    g["y"] = gy
                    g["w"] = gw
                    g["h"] = gh
                    if g["breakok"] < 40:
                        g["blueok"] += 1
                    # print(g["blueok"])

        img.draw_rectangle((g["x"],g["y"],g["w"],g["h"]), color=(255,255,255))
        # print(g["ok"])
        if g["gray_find"] and g["ok"]:
            if g["gray_find_num"] < 3:
                find_gray_threshold()
                # print(g["gray_find_num"])
                g["gray_find_num"] += 1
                if g["matrix_init"]:
                    find_green_threshold()
            else:
                g["green_send"] = True
                g["gray_find"]=False
                send_grid(g["grid"])

        if not g["gray_find"]:
            find_tnt_threshold_num()
            show_tnt_threshold()

            # 发送数据
            if g["yellow_send"]:
                find_yellow_threshold_num()
                show_yellow_threshold()
                commun_send(g["yellow_grid"], thresholds["yellow"])
                g["yellow_send"] = False
                # print(f"yellow = {g["yellow_grid"]}")
                g["yellow_grid"].clear()
            # find_yellow_threshold_num()
            # show_yellow_threshold()
            if g["red_send"]:
                find_red_threshold_num()
                show_red_threshold()
                commun_send(g["red_grid"], thresholds["red"])
                # print(f"red = {g["red_grid"]}")
                g["red_send"] = False
                g["red_grid"].clear()
            # find_red_threshold_num()
            # show_red_threshold()
            if g["tnt_send"]:
                # print(f"tnt = {g["tnt_grid"]}")
                commun_send(g["tnt_grid"], thresholds["tnt"])
                g["tnt_send"] = False

            g["tnt_grid"].clear()

            find_green_threshold()
            # find_gray_threshold()

            if g["send_all"]:
                uart.write("OVER")
                g["send_all"] = False

            # print(f"FPS：{clock.fps():.2f}")
            # img.draw_rectangle((x,y,w,h), color=(255,0,0))
