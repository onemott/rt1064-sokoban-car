# Untitled - By: old-wood - 周日 1月 11 2026

import sensor, image, time, math
from machine import UART

# 初始化串口 12 (OpenART Plus), 波特率 115200
uart = UART(12, baudrate=57600)

BLUE_THRESHOLD = (14, 54, 39, 79, -124, -84)        # 蓝色
YELLOW_THRESHOLD = (78, 118, -35, 5, 68, 108)       # 黄色
LA_PINK_THRESHOLD = (41, 81, 70, 110, -79, -39)     # 紫粉色
BLUE_GREEN_THRESHOLD = (68, 108, -96, -56, 55, 95)
RECT_MIN_AREA = 100
GRID_ROWS = 12
GRID_COLS = 16
MAP_ROI = (0, 0, 220, 240)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time = 2000)

clock = time.clock()

sensor.set_vflip(True)
time.sleep_ms(100) # 给硬件 100 毫秒处理寄存器
sensor.set_hmirror(True)
def find_grid_centers(corners, rows = GRID_ROWS, cols = GRID_COLS):
    grid_points = []                                                    #网格节点数组

    for i in range(rows + 1):  # 0 到 rows
        for j in range(cols + 1):  # 0 到 cols
            u = j / cols  # 列方向标准化坐标
            v = i / rows  # 行方向标准化坐标
            grid_points.append((u, v))
    src_points = [(0, 0), (1, 0), (1, 1), (0, 1)]
    dst_points = corners

    def perspective_transform(point):
        x, y = point
        # 使用双线性插值
        x1, y1 = dst_points[0]  # 左上
        x2, y2 = dst_points[1]  # 右上
        x3, y3 = dst_points[2]  # 右下
        x4, y4 = dst_points[3]  # 左下

        # 双线性插值公式
        mapped_x = (1 - x) * (1 - y) * x1 + x * (1 - y) * x2 + x * y * x3 + (1 - x) * y * x4
        mapped_y = (1 - x) * (1 - y) * y1 + x * (1 - y) * y2 + x * y * y3 + (1 - x) * y * y4

        return (int(mapped_x), int(mapped_y))

    transformed_points = [perspective_transform(p) for p in grid_points]

    centers = []
    for i in range(rows):
        for j in range(cols):
            # 获取当前网格的四个角点索引
            # 注意：grid_points是按行优先存储的
            tl_idx = i * (cols + 1) + j          # 左上角索引
            tr_idx = i * (cols + 1) + (j + 1)    # 右上角索引
            bl_idx = (i + 1) * (cols + 1) + j    # 左下角索引
            br_idx = (i + 1) * (cols + 1) + (j + 1)  # 右下角索引

            # 获取四个角点坐标
            tl = transformed_points[tl_idx]
            tr = transformed_points[tr_idx]
            bl = transformed_points[bl_idx]
            br = transformed_points[br_idx]

            # 计算中心点
            cx = (tl[0] + tr[0] + bl[0] + br[0]) // 4
            cy = (tl[1] + tr[1] + bl[1] + br[1]) // 4
            centers.append((cx, cy))

    return centers

def map_init(rows = GRID_ROWS, cols = GRID_COLS):
    total_cells = GRID_ROWS * GRID_ROWS
    grid_status = ['#'] * total_cells
    for i in range(1, 15):
        grid_status[12 * i + 1 : 12 * i + 9] = ['-'] * 10

    return ''.join(grid_status)

def map_wall(centers, binary, map_t):
    grid_status = list(map_t)
    closest_idx = -1

    for i, (center_x, center_y) in enumerate(centers):
        lab_value = binary.get_statistics(roi=(center_x, center_y, 1, 1))
        l_value = lab_value.l_mean()
        if l_value == 255:
            closest_idx = i
            if closest_idx != -1:
                    grid_status[closest_idx] = '#'

    return ''.join(grid_status)

def get_grid_status(centers, a_blobs, b_blobs, map_t, detection_radius = 7, init = False):
    grid_status = list(map_t)

    for blob in a_blobs:
        w = blob.w()
        h = blob.h()
        if (w / h > 1.5 or h / w > 1.5):
            if w > h:
                cx1 = blob.x() + blob.w() // 4
                cy1 = blob.cy()
                cx2 = blob.x() + 3 * blob.w() // 4
                cy2 = blob.cy()
            elif w < h:
                cx1 = blob.cx()
                cy1 = blob.y() +  blob.h() // 4
                cx2 = blob.cx()
                cy2 = blob.y() +  3 * blob.h() // 4
            for (cx, cy) in [(cx1, cy1), (cx2, cy2)]:
                # 找到最近的格子中心
                min_dist = float('inf')
                closest_idx = -1
                for i, (center_x, center_y) in enumerate(centers):
                    dist = math.sqrt((cx - center_x)**2 + (cy - center_y)**2)
                    if dist < min_dist and dist < detection_radius * 2:  # 适当扩大检测半径
                        min_dist = dist
                        closest_idx = i
                if init == True:
                    if closest_idx != -1:
                        grid_status[closest_idx] = '$'
                elif init == False:
                    if closest_idx != -1 and grid_status[closest_idx] != '#':
                        grid_status[closest_idx] = '$'
        else:
            cx = blob.cx()
            cy = blob.cy()
            # 找到最近的网格中心
            min_dist = float('inf')
            closest_idx = -1

            for i, (center_x, center_y) in enumerate(centers):
                dist = math.sqrt((cx - center_x)**2 + (cy - center_y)**2)
                if dist < min_dist and dist < detection_radius:
                    min_dist = dist
                    closest_idx = i

            # 更新网格状态
            if init == True:
                if closest_idx != -1:
                    grid_status[closest_idx] = '$'
            elif init == False:
                if closest_idx != -1 and grid_status[closest_idx] != '#':
                    grid_status[closest_idx] = '$'

    for blob in b_blobs:
        w = blob.w()
        h = blob.h()
        if (w / h > 1.5 or h / w > 1.5):
            if w > h:
                cx1 = blob.x() + blob.w() // 4
                cy1 = blob.cy()
                cx2 = blob.x() + 3 * blob.w() // 4
                cy2 = blob.cy()
            elif w < h:
                cx1 = blob.cx()
                cy1 = blob.y() +  blob.h() // 4
                cx2 = blob.cx()
                cy2 = blob.y() +  3 * blob.h() // 4
            for (cx, cy) in [(cx1, cy1), (cx2, cy2)]:
                # 找到最近的格子中心
                min_dist = float('inf')
                closest_idx = -1
                for i, (center_x, center_y) in enumerate(centers):
                    dist = math.sqrt((cx - center_x)**2 + (cy - center_y)**2)
                    if dist < min_dist and dist < detection_radius * 2:  # 适当扩大检测半径
                        min_dist = dist
                        closest_idx = i
                if init == True:
                    if closest_idx != -1:
                        grid_status[closest_idx] = '.'
                elif init == False:
                    if closest_idx != -1 and grid_status[closest_idx] != '#':
                        grid_status[closest_idx] = '.'
        else:
            cx = blob.cx()
            cy = blob.cy()

            w = blob.w()
            h = blob.h()
            # 找到最近的网格中心
            min_dist = float('inf')
            closest_idx = -1

            for i, (center_x, center_y) in enumerate(centers):
                dist = math.sqrt((cx - center_x)**2 + (cy - center_y)**2)
                if dist < min_dist and dist < detection_radius:
                    min_dist = dist
                    closest_idx = i

            # 更新网格状态
            if init == True:
                if closest_idx != -1:
                    grid_status[closest_idx] = '.'
            elif init == False:
                if closest_idx != -1 and grid_status[closest_idx] != '#':
                    grid_status[closest_idx] = '.'

    return ''.join(grid_status)

def get_cat_status(centers, blobs, map_state, detection_radius = 7, init = False):
    grid_status = list(map_state)

    for blob in blobs:
        cx = blob.cx()
        cy = blob.cy()

        # 找到最近的网格中心
        min_dist = float('inf')
        closest_idx = -1

        for i, (center_x, center_y) in enumerate(centers):
            dist = math.sqrt((cx - center_x)**2 + (cy - center_y)**2)
            if dist < min_dist and dist < detection_radius:
                min_dist = dist
                closest_idx = i

        # 更新网格状态
        if closest_idx != -1:
            grid_status[closest_idx] = '@'

    return ''.join(grid_status)

def element_init(centers, img, binary, map_t):
    grid_status = list(map_t)
    grid_status = map_wall(centers, binary, grid_status)
    a_blobs = img.find_blobs([YELLOW_THRESHOLD], roi=MAP_ROI)
    b_blobs = img.find_blobs([LA_PINK_THRESHOLD], roi=MAP_ROI)
    grid_status = get_grid_status(centers, a_blobs, b_blobs, grid_status, init = True)
    blobs = img.find_blobs([BLUE_GREEN_THRESHOLD], roi=MAP_ROI)
    grid_status = get_cat_status(centers, blobs, grid_status)

    return ''.join(grid_status)

def main():

    last_board_state = None
    map_game = map_init()

    while(True):
        img = sensor.snapshot().lens_corr(strength = 1.5)                   #清除鱼眼畸变
        gray = img.copy()
        gray = gray.to_grayscale()                                          #转换为灰度图象

        binary = gray.binary([(150, 255)]).gaussian(1, sigma = 1.5)           #灰度图象二值化
        binary.dilate(0)                                                    #膨胀,内核3*3
        binary.erode(0)                                                     #侵蚀,内核3*3
        #检测色块,最小像素200,最小面积1000
        blobs = binary.find_blobs([(1, 255)], roi=MAP_ROI, pixels_threshold = 600, area_threshold = 4000, merge=True)
        corners = None

        for blob in blobs:
            roundness = blob.roundness()                                    #获取色块圆度
            if 0.5 < roundness < 0.9:        #判断其是否为矩形,并且面积是否为地图面积(按照实际情况修改)
                img.draw_rectangle(blob.rect(), color=(255, 0, 0), thickness=2)     #测试用
                img.draw_cross(blob.cx(), blob.cy(), color=(0, 255, 0), size=5)
                img.draw_string(blob.x(), blob.y()-10, f"A:{blob.area()}", color=(255, 255, 0))
                (x, y, w, h) = blob.rect()
                #print(f"色块位置: ({x}, {y}), 大小: {w}x{h}, 面积: {blob.area()}")
                corners = [
                    (x, y),         # 左上
                    (x + w, y),     # 右上
                    (x + w, y + h), # 右下
                    (x, y + h)      # 左下
                ]
                #print(f"检测到色块: 面积={blob.area()}, 圆度={roundness:.3f}")
                break
            else:
                # 打印被拒绝的色块信息以便调试
                # img.draw_rectangle(blob.rect(), color=(100, 100, 100), thickness=1)
                print(f"Rejected blob: Area={blob.area()}, Roundness={roundness:.3f}")
         #如果找到了地图，计算网格中心点

        centers = None
        if corners is not None and len(corners) == 4:
            centers = find_grid_centers(corners)
            # 绘制所有中心点（调试用）
            #for i, (cx, cy) in enumerate(centers):
                #img.draw_cross(cx, cy, color=(0, 255, 0), size=3)
                 #可以只标记部分中心点，避免图像过于密集
                #if i % 8 == 0:  # 每隔8个标记一个编号
                    #img.draw_string(cx+2, cy+2, str(i), color=255, scale=0.5)
            #print(f"成功检测到地图，计算了{len(centers)}个中心点")
        else:
            print("未找到符合条件的地图")
            centers = []  #     centers = []  # 返回空列表，避免后续代码出错


        # board_state = element_init(centers, img, binary, map_game)

        # --- TEST MODE START ---
        # 构造一个 16x12 的测试地图字符串
        # # = Wall, - = Empty, $ = Box, . = Target, @ = Player
        TEST_MAP = (
            "################"
            "#--------------#"
            "#---$----------#"
            "#-------@------#"
            "#--------------#"
            "#--------------#"
            "#-------$------#"
            "#--------------#"
            "#--------.-----#"
            "#--------.-----#"
            "#--------------#"
            "################"
        )
        board_state = TEST_MAP
        # --- TEST MODE END ---

        if (board_state != last_board_state):
            for i in range(12):
                print(f"\n{board_state[16*i : 16*i+16]}\n")

            # 发送地图数据到 RT1064
            # 协议格式: MAP:<MAP_STRING>\n
            packet = "MAP:" + board_state + "\n"
            uart.write(packet)
            print(f"Sent Map via UART3 (Len: {len(packet)})")

            last_board_state = board_state
            print(f"E\n")

if __name__ == '__main__':
    main()
