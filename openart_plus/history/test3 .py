
import sensor, image, time, math
from machine import UART

uart = UART(12, baudrate=57600)
RED_THRESHOLD = (27, 67, 52, 92, 24, 64)            #红色(TNT)
BLUE_THRESHOLD = (14, 54, 39, 79, -124, -84)        #蓝色(地面)
YELLOW_THRESHOLD = (51, 91, -15, 33, 53, 93)       #黄色(箱子)
LA_PINK_THRESHOLD = (41, 81, 70, 110, -79, -39)     #紫粉色(目的地)
LIGHT_BLUE_THRESHOLD = (60, 100, -47, -7, -33, 7)  #淡蓝(车)
LIGHT_GREEN_THRESHOLD = (34, 84, -81, -31, 50, 90) #淡绿(车)
MAX_ATTEMPTS = 3                                    #初始化检测次数
GRID_ROWS = 16                                      #地图的长
GRID_COLS = 12                                      #地图的宽
MAP_ROI = (60, 60, 190, 135)                        #地图于屏幕中的ROI区域,依照屏幕位置不同给不同值

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time = 2000)
sensor.set_vflip(True)                              #反转摄像头获取的图象,依照摄像头位置状态决定是否启用
time.sleep_ms(100)                                  # 给硬件 100 毫秒处理寄存器
sensor.set_hmirror(True)


find_roi = None
boxes_list = []
aimes_list = []
tntes_list = []
old_tntes_list = []

def otsu_threshold(img):
    #确保图像是灰度图
    if img.format() != sensor.GRAYSCALE:
        img_gray = img.copy().to_grayscale()
    else:
        img_gray = img

    #获取像素数据的bytearray
    data = img_gray.bytearray()

    #计算直方图
    hist = [0] * 256
    total_pixels = len(data)

    for pixel in data:
        #pixel是0-255的整数
        hist[pixel] += 1

    #大津法计算
    total_sum = 0
    for i in range(256):
        total_sum += i * hist[i]

    best_threshold = 0
    max_variance = 0.0
    sum_back = 0
    weight_back = 0

    for threshold in range(256):
        weight_back += hist[threshold]
        if weight_back == 0:
            continue

        weight_fore = total_pixels - weight_back
        if weight_fore == 0:
            break

        sum_back += threshold * hist[threshold]

        mean_back = sum_back / weight_back
        mean_fore = (total_sum - sum_back) / weight_fore

        #计算类间方差
        variance = weight_back * weight_fore * (mean_back - mean_fore) ** 2

        if variance > max_variance:
            max_variance = variance
            best_threshold = threshold

    return best_threshold

def find_grid_centers(corners, rows = GRID_ROWS - 2, cols = GRID_COLS - 2):
    if not corners or not isinstance(corners, (list, tuple)):
        return []

    grid_points = []                                    #网格节点数组

    for i in range(rows + 1):                           #0到rows
        for j in range(cols + 1):                       #0到cols
            u = j / cols                                #列方向标准化坐标
            v = i / rows                                #行方向标准化坐标
            grid_points.append((u, v))
    src_points = [(0, 0), (1, 0), (1, 1), (0, 1)]
    dst_points = corners

    def perspective_transform(point):
        x, y = point
        #使用双线性插值
        x1, y1 = dst_points[0]  #左上
        x2, y2 = dst_points[1]  #右上
        x3, y3 = dst_points[2]  #右下
        x4, y4 = dst_points[3]  #左下

        #双线性插值公式
        mapped_x = (1 - x) * (1 - y) * x1 + x * (1 - y) * x2 + x * y * x3 + (1 - x) * y * x4
        mapped_y = (1 - x) * (1 - y) * y1 + x * (1 - y) * y2 + x * y * y3 + (1 - x) * y * y4

        return (int(mapped_x), int(mapped_y))

    transformed_points = [perspective_transform(p) for p in grid_points]

    centers = []
    for i in range(rows):
        for j in range(cols):
            #获取当前网格的四个角点索引
            #grid_points是按行优先存储的
            tl_idx = i * (cols + 1) + j             #左上角索引
            tr_idx = i * (cols + 1) + (j + 1)       #右上角索引
            bl_idx = (i + 1) * (cols + 1) + j       #左下角索引
            br_idx = (i + 1) * (cols + 1) + (j + 1) #右下角索引

            #获取四个角点坐标
            tl = transformed_points[tl_idx]
            tr = transformed_points[tr_idx]
            bl = transformed_points[bl_idx]
            br = transformed_points[br_idx]

            #计算中心点
            cx = (tl[0] + tr[0] + bl[0] + br[0]) // 4
            cy = (tl[1] + tr[1] + bl[1] + br[1]) // 4
            centers.append((cx, cy))

    return centers

def map_init(rows = GRID_ROWS, cols = GRID_COLS):
    total_cells = GRID_ROWS * GRID_COLS
    grid_status = ['#'] * total_cells
    for i in range(1, 15):
        grid_status[12 * i + 1 : 12 * i + 9] = ['-'] * 10

    return ''.join(grid_status)

def map_transform(board_state, rows = GRID_ROWS, cols = GRID_COLS):
    grid_status = []
    for i in range(rows):
        row_start = i * cols
        grid_status.append(list(board_state[row_start:row_start+cols]))

    result = []
    for col in range(cols):
        for row in range(rows):
            result.append(grid_status[row][11 - col])

    return ''.join(result)

def map_wall(centers, binary, map_t):
    grid_status = list(map_t)

    #将内部区域对应的状态提取出来
    inner_status = []
    for i in range(1, 15):              #第1-14行
        start_idx = i * GRID_COLS + 1   #每行的第1列
        end_idx = i * GRID_COLS + 11    #每行的第10列
        inner_status.extend(grid_status[start_idx : end_idx])

    #检测墙（只对内部区域）
    for i, (center_x, center_y) in enumerate(centers):
        lab_value = binary.get_statistics(roi=(center_x, center_y, 1, 1))
        l_value = lab_value.l_mean()

        #如果该点是白色（墙），在内部状态中标记为'#'
        if l_value == 255:
            inner_status[i] = '#'

    #将内部状态写回完整地图
    inner_idx = 0
    for i in range(1, 15):              #第1-14行
        start_idx = i * GRID_COLS + 1
        for j in range(10):             #每行的第1-10列
            grid_status[start_idx + j] = inner_status[inner_idx]
            inner_idx += 1

    return ''.join(grid_status)

def wall_update(centers, binary, map_t):
    grid_status = list(map_t)

    #将内部区域对应的状态提取出来
    inner_status = []
    for i in range(1, 15):              #第1-14行
        start_idx = i * GRID_COLS + 1   #每行的第1列
        end_idx = i * GRID_COLS + 11    #每行的第10列
        inner_status.extend(grid_status[start_idx : end_idx])

    #检测墙（只对内部区域）
    for i, (center_x, center_y) in enumerate(centers):
        lab_value = binary.get_statistics(roi=(center_x, center_y, 1, 1))
        l_value = lab_value.l_mean()

        if l_value == 0 and inner_status[i] != '$' and inner_status[i] != '.' and inner_status[i] != '@' and inner_status[i] != '*':
            inner_status[i] = '-'

    #将内部状态写回完整地图
    inner_idx = 0
    for i in range(1, 15):              #第1-14行
        start_idx = i * GRID_COLS + 1
        for j in range(10):             #每行的第1-10列
            grid_status[start_idx + j] = inner_status[inner_idx]
            inner_idx += 1

    return ''.join(grid_status)

def get_grid_status(centers, a_blobs, b_blobs, map_t, detection_radius = 7, init = False):
    grid_status = list(map_t)
    global boxes_list, aimes_list
    new_box_idx = []
    new_aim_idx = []

    inner_status = []
    for i in range(1, 15):              #第1-14行
        start_idx = i * GRID_COLS + 1   #每行的第1列
        end_idx = i * GRID_COLS + 11    #每行的第10列
        inner_status.extend(grid_status[start_idx : end_idx])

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
                #找到最近的格子中心
                min_dist = float('inf')
                closest_idx = -1
                for i, (center_x, center_y) in enumerate(centers):
                    dist = math.sqrt((cx - center_x) ** 2 + (cy - center_y) ** 2)
                    if dist < min_dist and dist < detection_radius * 2:  #适当扩大检测半径
                        min_dist = dist
                        closest_idx = i
                if init is True:
                    if closest_idx != -1:
                        inner_status[closest_idx] = '$'
                        if closest_idx not in boxes_list:
                            boxes_list.append(closest_idx)
                elif init is False:
                    if closest_idx != -1 and inner_status[closest_idx] != '#':
                        inner_status[closest_idx] = '$'
                        if closest_idx not in new_box_idx:
                            new_box_idx.append(closest_idx)

        else:
            cx = blob.cx()
            cy = blob.cy()
            #找到最近的网格中心
            min_dist = float('inf')
            closest_idx = -1

            for i, (center_x, center_y) in enumerate(centers):
                dist = math.sqrt((cx - center_x) ** 2 + (cy - center_y) ** 2)
                if dist < min_dist and dist < detection_radius:
                    min_dist = dist
                    closest_idx = i

            #更新网格状态
            if init is True:
                if closest_idx != -1:
                    inner_status[closest_idx] = '$'
                    if closest_idx not in boxes_list:
                        boxes_list.append(closest_idx)
            elif init is False:
                if closest_idx != -1 and inner_status[closest_idx] != '#':
                    inner_status[closest_idx] = '$'
                    if closest_idx not in new_box_idx:
                        new_box_idx.append(closest_idx)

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
                #找到最近的格子中心
                min_dist = float('inf')
                closest_idx = -1
                for i, (center_x, center_y) in enumerate(centers):
                    dist = math.sqrt((cx - center_x) ** 2 + (cy - center_y) ** 2)
                    if dist < min_dist and dist < detection_radius * 2:  #适当扩大检测半径
                        min_dist = dist
                        closest_idx = i
                if init is True:
                    if closest_idx != -1:
                        inner_status[closest_idx] = '.'
                        if closest_idx not in aimes_list:
                            aimes_list.append(closest_idx)
                elif init is False:
                    if closest_idx != -1 and inner_status[closest_idx] != '#' and inner_status[closest_idx] != '*' and closest_idx in aimes_list:
                        inner_status[closest_idx] = '.'
                        if closest_idx not in new_aim_idx:
                            new_aim_idx.append(closest_idx)

        else:
            cx = blob.cx()
            cy = blob.cy()

            w = blob.w()
            h = blob.h()
            #找到最近的网格中心
            min_dist = float('inf')
            closest_idx = -1

            for i, (center_x, center_y) in enumerate(centers):
                dist = math.sqrt((cx - center_x) ** 2 + (cy - center_y) ** 2)
                if dist < min_dist and dist < detection_radius:
                    min_dist = dist
                    closest_idx = i

            #更新网格状态
            if init is True:
                if closest_idx != -1:
                    inner_status[closest_idx] = '.'
                    if closest_idx not in aimes_list:
                        aimes_list.append(closest_idx)
            elif init is False:
                if closest_idx != -1 and inner_status[closest_idx] != '#' and closest_idx in aimes_list:
                    inner_status[closest_idx] = '.'
                    if closest_idx not in new_aim_idx:
                        new_aim_idx.append(closest_idx)

    if init is True or set(aimes_list).intersection(tntes_list):
        if aimes_list != [] and tntes_list != []:
            for idx in aimes_list:
                if idx in tntes_list:
                    aimes_list.remove(idx)

    elif init is False:
        # print(f"boxes_list: {boxes_list}, new_box_idx: {new_box_idx}")
        for idx in boxes_list:
            if idx not in new_box_idx and new_box_idx != []:
                inner_status[idx] = '-'
        if new_box_idx != [] and len(new_box_idx) <= len(boxes_list):
            boxes_list = new_box_idx.copy()
        for idx in aimes_list:
            if idx not in new_aim_idx and new_aim_idx != [] and len(new_box_idx) == len(new_aim_idx):
                inner_status[idx] = '-'
                # aimes_list.remove(idx)
    # print(f"aimes_list: {aimes_list}, new_aim_idx: {new_aim_idx}")

    inner_idx = 0
    for i in range(1, 15):      #第1-14行
        start_idx = i * GRID_COLS + 1
        for j in range(10):     #每行的第1-10列
            grid_status[start_idx + j] = inner_status[inner_idx]
            inner_idx += 1

    return ''.join(grid_status)

def get_tnt_status(centers, blobs, map_state, detection_radius = 7, init = False):
    grid_status = list(map_state)
    global tntes_list, old_tntes_list
    new_tnt_idx = []

    inner_status = []
    for i in range(1, 15):              #第1-14行
        start_idx = i * GRID_COLS + 1   #每行的第1列
        end_idx = i * GRID_COLS + 11    #每行的第10列
        inner_status.extend(grid_status[start_idx:end_idx])

    for blob in blobs:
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
                #找到最近的格子中心
                min_dist = float('inf')
                closest_idx = -1
                for i, (center_x, center_y) in enumerate(centers):
                    dist = math.sqrt((cx - center_x) ** 2 + (cy - center_y) ** 2)
                    if dist < min_dist and dist < detection_radius * 2:  #适当扩大检测半径
                        min_dist = dist
                        closest_idx = i
                if init is True:
                    if closest_idx != -1:
                        inner_status[closest_idx] = '*'
                        if closest_idx not in tntes_list:
                            tntes_list.append(closest_idx)
                elif init is False:
                    if closest_idx != -1 and inner_status[closest_idx] != '#':
                        inner_status[closest_idx] = '*'
                        if closest_idx not in new_tnt_idx:
                            new_tnt_idx.append(closest_idx)

        else:
            cx = blob.cx()
            cy = blob.cy()
            #找到最近的网格中心
            min_dist = float('inf')
            closest_idx = -1

            for i, (center_x, center_y) in enumerate(centers):
                dist = math.sqrt((cx - center_x) ** 2 + (cy - center_y) ** 2)
                if dist < min_dist and dist < detection_radius:
                    min_dist = dist
                    closest_idx = i

            #更新网格状态
            if init is True:
                if closest_idx != -1:
                    inner_status[closest_idx] = '*'
                    if closest_idx not in tntes_list:
                        tntes_list.append(closest_idx)
            elif init is False:
                if closest_idx != -1 and inner_status[closest_idx] != '#' and inner_status[closest_idx] != '@' and len(new_tnt_idx) < len(old_tntes_list):
                    inner_status[closest_idx] = '*'
                    if closest_idx not in new_tnt_idx:
                        new_tnt_idx.append(closest_idx)

    if init is True:
        old_tntes_list = tntes_list.copy()

    elif init is False:
        for idx in tntes_list:
            if idx not in new_tnt_idx and new_tnt_idx != []:
                inner_status[idx] = '-'
        if new_tnt_idx != [] and len(new_tnt_idx) <= len(tntes_list):
            tntes_list = new_tnt_idx.copy()
    # print(f"tntes_list: {tntes_list}, new_tnt_idx: {new_tnt_idx}")
    # print(f"old_tntes_list: {old_tntes_list}, tntes_list: {tntes_list}")

    inner_idx = 0
    for i in range(1, 15):  # 第1-14行
        start_idx = i * GRID_COLS + 1
        for j in range(10):  # 每行的第1-10列
            grid_status[start_idx + j] = inner_status[inner_idx]
            inner_idx += 1

    return ''.join(grid_status)


last_car_idx = -1

def get_car_status(centers, a_blobs, b_blobs, map_state, detection_radius = 7, init = False):
    grid_status = list(map_state)
    global last_car_idx

    inner_status = []
    for i in range(1, 15):  # 第1-14行
        start_idx = i * GRID_COLS + 1  # 每行的第1列
        end_idx = i * GRID_COLS + 11   # 每行的第10列
        inner_status.extend(grid_status[start_idx:end_idx])

    cx1 = None
    cy1 = None
    for blob in a_blobs:
        cx1 = blob.cx()
        cy1 = blob.cy()
    for blob in b_blobs:
        cx2 = blob.cx()
        cy2 = blob.cy()
        cx = (cx1 + cx2) // 2
        cy = (cy1 + cy2) // 2
        # car_cx = cx
        # car_cy = cy
        # 找到最近的网格中心
        min_dist = float('inf')
        closest_idx = -1

        for i, (center_x, center_y) in enumerate(centers):
            dist = math.sqrt((cx - center_x)**2 + (cy - center_y)**2)
            if dist < min_dist and dist < detection_radius:
                min_dist = dist
                closest_idx = i

        # 更新网格状态
        if init is True:
            if closest_idx != -1:
                inner_status[closest_idx] = '@'
                last_car_idx = closest_idx
        elif init is False:
            if closest_idx != -1 and inner_status[closest_idx] != '#' and inner_status[closest_idx] != '$':
                inner_status[closest_idx] = '@'
                if last_car_idx != closest_idx:
                    inner_status[last_car_idx] = '-'
                    last_car_idx = closest_idx

        inner_idx = 0
        for i in range(1, 15):  # 第1-14行
            start_idx = i * GRID_COLS + 1
            for j in range(10):  # 每行的第1-10列
                grid_status[start_idx + j] = inner_status[inner_idx]
                inner_idx += 1

    return ''.join(grid_status)

def element_init(centers, img, binary, map_t):
    grid_status = list(map_t)
    grid_status = list(map_wall(centers, binary, grid_status))
    Y_blobs = img.find_blobs([YELLOW_THRESHOLD])
    P_blobs = img.find_blobs([LA_PINK_THRESHOLD])
    if Y_blobs and P_blobs:
        grid_status = list(get_grid_status(centers, Y_blobs, P_blobs, grid_status, init = True))
    B_blobs = img.find_blobs([LIGHT_BLUE_THRESHOLD])
    G_blobs = img.find_blobs([LIGHT_GREEN_THRESHOLD])
    if B_blobs and G_blobs:
        grid_status = list(get_car_status(centers, B_blobs, G_blobs, grid_status,  init = True))
    R_blobs = img.find_blobs([RED_THRESHOLD])
    if R_blobs:
        grid_status = list(get_tnt_status(centers, R_blobs, grid_status, init = True))

    return ''.join(grid_status)

temp = 0

def element_update(centers, img, binary, map_t):
    grid_status = list(map_t)
    global tntes_list, old_tntes_list, temp, find_roi

    Y_blobs = img.find_blobs([YELLOW_THRESHOLD], roi=find_roi, area_threshold=30)
    P_blobs = img.find_blobs([LA_PINK_THRESHOLD], roi=find_roi, area_threshold=30)
    if Y_blobs or P_blobs:
        grid_status = list(get_grid_status(centers, Y_blobs, P_blobs, grid_status, init=False))
    elif not P_blobs:
            for index, value in enumerate(grid_status):
                if value == '.'  or value == '$':
                    grid_status[index] = '-'

    R_blobs = img.find_blobs([RED_THRESHOLD], roi=find_roi)
    if R_blobs:
        grid_status = list(get_tnt_status(centers, R_blobs, grid_status, init=False))
    elif not R_blobs:
        for index, value in enumerate(grid_status):
            if value == '*':
                grid_status[index] = '-'
        tntes_list.clear()
    if len(old_tntes_list) != len(tntes_list):
        if temp < 10:
            grid_status = list(wall_update(centers, binary, grid_status))
            temp += 1
        else:
            old_tntes_list = tntes_list.copy()
            temp = 0

    B_blobs = img.find_blobs([LIGHT_BLUE_THRESHOLD], roi=find_roi)
    G_blobs = img.find_blobs([LIGHT_GREEN_THRESHOLD], roi=find_roi)
    if B_blobs and G_blobs:
        grid_status = list(get_car_status(centers, B_blobs, G_blobs, grid_status, init = False))

    return ''.join(grid_status)

def main():

    global find_roi
    last_board_state = None
    map_game = map_init()
    total_tries = 0
    attempts = 0
    # time.sleep_ms(200)

    while(True):
        img = sensor.snapshot().lens_corr(strength = 1.1)                   #清除鱼眼畸变
        gray = img.copy()
        gray = gray.to_grayscale()                                          #转换为灰度图象
        # gray_roi = gray.copy(roi = MAP_ROI)
        # threshold = otsu_threshold(gray)

        binary = gray.binary([(110, 255)])
        binary.dilate(2)                                                    #膨胀,内核3*3
        binary.erode(2)                                                     #侵蚀,内核3*3
        #检测色块,最小像素200,最 小面积1000
        blobs = binary.find_blobs([(0, 0)], pixels_threshold = 600, area_threshold = 4000, merge = False)
        corners = None

        for blob in blobs:
            roundness = blob.roundness()                                    #获取色块圆度
            #print(roundness)
            if 0.38 < roundness < 0.60 and blob.area() < img.width() * img.height():        #判断其是否为矩形,并且面积是否为地图面积(按照实际情况修改)
                (x, y, w, h) = blob.rect()
                find_roi = blob.rect()
                #img.draw_string(blob.x(), blob.y()-10, f"A:{blob.area()}", color=(255, 255, 0))
                #print(f"色块位置: ({x}, {y}), 大小: {w}x{h}, 面积: {blob.area()}")
                corners = [
                    (x, y),         # 左上
                    (x + w, y),     # 右上
                    (x + w, y + h), # 右下
                    (x, y + h)      # 左下
                ]
                img.draw_rectangle(blob.rect(), color=(255, 0, 0), thickness=2)     #测试用
                #print(f"检测到色块: 面积={blob.area()}, 圆度={roundness:.3f}")
                break

        centers = None
        if corners is not None and len(corners) == 4:
            centers = find_grid_centers(corners)
            #绘制所有中心点（调试用）
            #print(f"中心点数量{len(centers)}")
            #for i, (cx, cy) in enumerate(centers):
                #img.draw_cross(cx, cy, color=(0, 255, 0), size=3)
        else:
            print("未找到符合条件的地图")
            centers = []  # 返回空列表，避免后续代码出错

        if blobs != []:
            while attempts < MAX_ATTEMPTS and total_tries < 10:
                board_state = element_init(centers, img, binary, map_game)
                if board_state == last_board_state:
                    attempts += 1
                else:
                    attempts = 0
                last_board_state = board_state
                total_tries += 1

        # 如果达到最大尝试次数，强制输出
        if attempts == MAX_ATTEMPTS or total_tries >= 10:
            for i in range(16):
                print(f"{board_state[12*i : 12*i+12]}")
            print(f"E")
            attempts = MAX_ATTEMPTS + 1
            transformed_state = map_transform(board_state)
            print(f"\n--- 地图检测与发送 ---")
            for i in range(GRID_COLS):
                print(f"{transformed_state[GRID_ROWS*i : GRID_ROWS*i+GRID_ROWS]}")

            packet = "MAP:" + transformed_state + "\n"
            uart.write(packet)
            print(f"地图已发送 (包长: {len(packet)})")

        elif attempts > MAX_ATTEMPTS:
            board_state = element_update(centers, img, binary, board_state)

            if (board_state != last_board_state):
                for i in range(16):
                    print(f"{board_state[12*i : 12*i+12]}")
                last_board_state = board_state
                print(f"E\n")
                transformed_state = map_transform(board_state)
                packet = "MAP:" + transformed_state + "\n"
                uart.write(packet)
                print(f"地图已发送 (包长: {len(packet)})")

if __name__ == '__main__':
    main()
