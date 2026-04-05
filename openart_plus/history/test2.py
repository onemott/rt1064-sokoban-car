# Untitled - By: old-wood - 周日 1月 11 2026

import sensor, image, time, math

RED_THRESHOLD = (27, 67, 52, 92, 24, 64)            #红色(TNT)
BLUE_THRESHOLD = (14, 54, 39, 79, -124, -84)        #蓝色(地面)
YELLOW_THRESHOLD = (51, 91, -7, 33, 53, 93)       #黄色(箱子)
LA_PINK_THRESHOLD = (41, 81, 70, 110, -79, -39)     #紫粉色(目的地)
LIGHT_BLUE_THRESHOLD = (60, 100, -47, -7, -33, 7)  #淡蓝(车)
LIGHT_GREEN_THRESHOLD = (34, 74, -71, -31, 9, 49) #淡绿(车)
MAX_ATTEMPTS = 3                                    #初始化检测次数
GRID_ROWS = 16                                      #地图的长
GRID_COLS = 12                                      #地图的宽
MAP_ROI = (60, 60, 190, 135)                        #地图于屏幕中的ROI区域,依照屏幕位置不同给不同值

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time = 2000)

clock = time.clock()

sensor.set_vflip(True)                              #反转摄像头获取的图象,依照摄像头位置状态决定是否启用
time.sleep_ms(100)                                  # 给硬件 100 毫秒处理寄存器
sensor.set_hmirror(True)


def _largest_blob(blobs):
    if not blobs:
        return None
    best = blobs[0]
    best_pixels = best.pixels()
    for b in blobs[1:]:
        p = b.pixels()
        if p > best_pixels:
            best = b
            best_pixels = p
    return best

def _pixel_to_continuous_inner_grid(centers, px, py, inner_rows, inner_cols):
    if not centers:
        return None

    best_idx = -1
    best_d2 = 1e18
    for i, (cx, cy) in enumerate(centers):
        dx = px - cx
        dy = py - cy
        d2 = dx * dx + dy * dy
        if d2 < best_d2:
            best_d2 = d2
            best_idx = i

    if best_idx < 0:
        return None

    base_r = best_idx // inner_cols
    base_c = best_idx % inner_cols

    def center_at(r, c):
        return centers[r * inner_cols + c]

    def solve_alpha_beta(r, c):
        c00x, c00y = center_at(r, c)
        if c < inner_cols - 1:
            c10x, c10y = center_at(r, c + 1)
        else:
            c10x, c10y = center_at(r, c) if c == 0 else center_at(r, c - 1)
            c10x, c10y = (c00x + (c00x - c10x), c00y + (c00y - c10y))

        if r < inner_rows - 1:
            c01x, c01y = center_at(r + 1, c)
        else:
            c01x, c01y = center_at(r, c) if r == 0 else center_at(r - 1, c)
            c01x, c01y = (c00x + (c00x - c01x), c00y + (c00y - c01y))

        vx_x = c10x - c00x
        vx_y = c10y - c00y
        vy_x = c01x - c00x
        vy_y = c01y - c00y

        det = (vx_x * vy_y) - (vx_y * vy_x)
        if abs(det) < 1e-6:
            return None

        dx = px - c00x
        dy = py - c00y
        alpha = (dx * vy_y - dy * vy_x) / det
        beta = (dy * vx_x - dx * vx_y) / det

        rx = c00x + alpha * vx_x + beta * vy_x
        ry = c00y + alpha * vx_y + beta * vy_y
        ex = px - rx
        ey = py - ry
        err = (ex * ex) + (ey * ey)
        return (alpha, beta, err)

    best = None
    best_err = 1e18
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            r = base_r + dr
            c = base_c + dc
            if r < 0 or r >= inner_rows or c < 0 or c >= inner_cols:
                continue
            solved = solve_alpha_beta(r, c)
            if solved is None:
                continue
            alpha, beta, err = solved
            if err < best_err:
                best_err = err
                best = (r, c, alpha, beta)

    if best is None:
        return None

    r, c, alpha, beta = best
    grid_x = (c + 0.5) + alpha
    grid_y = (r + 0.5) + beta
    return (grid_x, grid_y)

def detect_car_state(img, centers):
    inner_rows = GRID_ROWS - 2
    inner_cols = GRID_COLS - 2

    b_blobs = img.find_blobs([LIGHT_BLUE_THRESHOLD], pixels_threshold=30, area_threshold=60, merge=True)
    g_blobs = img.find_blobs([LIGHT_GREEN_THRESHOLD], pixels_threshold=30, area_threshold=60, merge=True)

    b = _largest_blob(b_blobs)
    g = _largest_blob(g_blobs)

    if (b is None) and (g is None):
        return None

    bx = by = None
    gx = gy = None
    bw = gw = 0

    if b is not None:
        bx = b.cx()
        by = b.cy()
        bw = b.pixels()
    if g is not None:
        gx = g.cx()
        gy = g.cy()
        gw = g.pixels()

    if (b is not None) and (g is not None):
        denom = (bw + gw) if (bw + gw) > 0 else 1
        cx = (bx * bw + gx * gw) / denom
        cy = (by * bw + gy * gw) / denom
    elif b is not None:
        cx = bx
        cy = by
    else:
        cx = gx
        cy = gy

    orientation = "Unknown"
    if (b is not None) and (g is not None):
        dx = bx - gx
        dy = by - gy
        if abs(dx) > abs(dy):
            orientation = "Right" if dx > 0 else "Left"
        else:
            orientation = "Down" if dy > 0 else "Up"

    inner_pos = _pixel_to_continuous_inner_grid(centers, cx, cy, inner_rows, inner_cols)
    if inner_pos is None:
        return {
            "pixel_center": (int(cx), int(cy)),
            "orientation": orientation,
            "x": None,
            "y": None,
            "x_full": None,
            "y_full": None,
        }

    x_inner, y_inner = inner_pos
    x_full = x_inner + 1.0
    y_full = y_inner + 1.0

    x_t = y_full
    y_t = (GRID_COLS - 1) - x_full

    return {
        "pixel_center": (int(cx), int(cy)),
        "orientation": orientation,
        "x": x_t,
        "y": y_t,
        "x_full": x_full,
        "y_full": y_full,
    }

def _overlay_car_on_board(board_state, car_state):
    if (board_state is None) or (car_state is None):
        return board_state
    if (car_state.get("x_full") is None) or (car_state.get("y_full") is None):
        return board_state

    col = int(math.floor(car_state["x_full"]))
    row = int(math.floor(car_state["y_full"]))
    if col < 0:
        col = 0
    if col >= GRID_COLS:
        col = GRID_COLS - 1
    if row < 0:
        row = 0
    if row >= GRID_ROWS:
        row = GRID_ROWS - 1

    s = list(board_state)
    for i in range(len(s)):
        if s[i] == '@':
            s[i] = '-'
    idx = row * GRID_COLS + col
    if 0 <= idx < len(s) and s[idx] != '#':
        s[idx] = '@'
    return ''.join(s)

def find_grid_centers(corners, rows = GRID_ROWS - 2, cols = GRID_COLS - 2):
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

    # 将内部区域对应的状态提取出来
    inner_status = []
    for i in range(1, 15):  # 第1-14行
        start_idx = i * GRID_COLS + 1  # 每行的第1列
        end_idx = i * GRID_COLS + 11   # 每行的第10列
        inner_status.extend(grid_status[start_idx:end_idx])

    #检测墙（只对内部区域）
    for i, (center_x, center_y) in enumerate(centers):
        lab_value = binary.get_statistics(roi=(center_x, center_y, 1, 1))
        l_value = lab_value.l_mean()

        #如果该点是白色（墙），在内部状态中标记为'#'
        if l_value == 255:
            inner_status[i] = '#'

    #将内部状态写回完整地图
    inner_idx = 0
    for i in range(1, 15):  # 第1-14行
        start_idx = i * GRID_COLS + 1
        for j in range(10):  # 每行的第1-10列
            grid_status[start_idx + j] = inner_status[inner_idx]
            inner_idx += 1

    return ''.join(grid_status)

def get_grid_status(centers, a_blobs, b_blobs, map_t, detection_radius = 7, init = False):
    grid_status = list(map_t)

    inner_status = []
    for i in range(1, 15):  # 第1-14行
        start_idx = i * GRID_COLS + 1  # 每行的第1列
        end_idx = i * GRID_COLS + 11   # 每行的第10列
        inner_status.extend(grid_status[start_idx:end_idx])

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
                        inner_status[closest_idx] = '$'
                elif init == False:
                    if closest_idx != -1 and grid_status[closest_idx] != '#':
                        inner_status[closest_idx] = '$'

            inner_idx = 0
            for i in range(1, 15):  # 第1-14行
                start_idx = i * GRID_COLS + 1
                for j in range(10):  # 每行的第1-10列
                    grid_status[start_idx + j] = inner_status[inner_idx]
                    inner_idx += 1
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
                    inner_status[closest_idx] = '$'
            elif init == False:
                if closest_idx != -1 and grid_status[closest_idx] != '#':
                    inner_status[closest_idx] = '$'

            inner_idx = 0
            for i in range(1, 15):  # 第1-14行
                start_idx = i * GRID_COLS + 1
                for j in range(10):  # 每行的第1-10列
                    grid_status[start_idx + j] = inner_status[inner_idx]
                    inner_idx += 1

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
                        inner_status[closest_idx] = '.'
                elif init == False:
                    if closest_idx != -1 and grid_status[closest_idx] != '#':
                        inner_status[closest_idx] = '.'

            inner_idx = 0
            for i in range(1, 15):  # 第1-14行
                start_idx = i * GRID_COLS + 1
                for j in range(10):  # 每行的第1-10列
                    grid_status[start_idx + j] = inner_status[inner_idx]
                    inner_idx += 1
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
                    inner_status[closest_idx] = '.'
            elif init == False:
                if closest_idx != -1 and grid_status[closest_idx] != '#':
                    inner_status[closest_idx] = '.'

            inner_idx = 0
            for i in range(1, 15):  # 第1-14行
                start_idx = i * GRID_COLS + 1
                for j in range(10):  # 每行的第1-10列
                    grid_status[start_idx + j] = inner_status[inner_idx]
                    inner_idx += 1

    return ''.join(grid_status)

def get_tnt_status(centers, blobs, map_state, detection_radius = 7, init = False):
    grid_status = list(map_state)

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
                if init == True:
                    if closest_idx != -1:
                        inner_status[closest_idx] = '*'
                elif init == False:
                    if closest_idx != -1 and grid_status[closest_idx] != '#':
                        inner_status[closest_idx] = '*'

            inner_idx = 0
            for i in range(1, 15):      #第1-14行
                start_idx = i * GRID_COLS + 1
                for j in range(10):     #每行的第1-10列
                    grid_status[start_idx + j] = inner_status[inner_idx]
                    inner_idx += 1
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
            if init == True:
                if closest_idx != -1:
                    inner_status[closest_idx] = '*'
            elif init == False:
                if closest_idx != -1 and grid_status[closest_idx] != '#':
                    inner_status[closest_idx] = '*'

            inner_idx = 0
            for i in range(1, 15):  # 第1-14行
                start_idx = i * GRID_COLS + 1
                for j in range(10):  # 每行的第1-10列
                    grid_status[start_idx + j] = inner_status[inner_idx]
                    inner_idx += 1

    return ''.join(grid_status)


def element_init(centers, img, binary, map_t):
    grid_status = list(map_t)
    grid_status = map_wall(centers, binary, grid_status)
    Y_blobs = img.find_blobs([YELLOW_THRESHOLD])
    P_blobs = img.find_blobs([LA_PINK_THRESHOLD])
    if Y_blobs and P_blobs:
        grid_status = get_grid_status(centers, Y_blobs, P_blobs, grid_status, init = True)
    R_blobs = img.find_blobs([RED_THRESHOLD])
    if R_blobs:
        grid_status = get_tnt_status(centers, R_blobs, grid_status, init = True)

    return ''.join(grid_status)

def element_update(centers, img, binary, map_t):
    grid_status = list(map_t)
    Y_blobs = img.find_blobs([YELLOW_THRESHOLD])
    P_blobs = img.find_blobs([LA_PINK_THRESHOLD])
    grid_status = get_grid_status(centers, Y_blobs, P_blobs, grid_status, init = False)

    return ''.join(grid_status)

def main():

    last_board_state = None
    map_game = map_init()
    total_tries = 0
    attempts = 0
    time.sleep_ms(200)
    stable_board_state = None
    map_ready = False
    map_emitted = False
    last_emit = time.ticks_ms()
    last_car = None

    while(True):
        img = sensor.snapshot().lens_corr(strength = 1.4)                   #清除鱼眼畸变
        gray = img.copy()
        gray = gray.to_grayscale()                                          #转换为灰度图象

        binary = gray.binary([(110, 255)])
        binary.dilate(2)                                                    #膨胀,内核3*3
        binary.erode(2)                                                     #侵蚀,内核3*3
        #检测色块,最小像素200,最 小面积1000
        blobs = binary.find_blobs([(0, 0)], pixels_threshold = 600, area_threshold = 4000, merge = False)
        corners = None

        for blob in blobs:
            roundness = blob.roundness()                                    #获取色块圆度
            #print(roundness)
            if 0.44 < roundness < 0.60 and blob.area() < img.width() * img.height():        #判断其是否为矩形,并且面积是否为地图面积(按照实际情况修改)
                (x, y, w, h) = blob.rect()
                img.draw_rectangle(blob.rect(), color=(255, 0, 0), thickness=2)     #测试用
                #img.draw_string(blob.x(), blob.y()-10, f"A:{blob.area()}", color=(255, 255, 0))
                #print(f"色块位置: ({x}, {y}), 大小: {w}x{h}, 面积: {blob.area()}")
                corners = [
                    (x, y),         # 左上
                    (x + w, y),     # 右上
                    (x + w, y + h), # 右下
                    (x, y + h)      # 左下
                ]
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
            stable_board_state = board_state
            map_ready = True
            attempts = MAX_ATTEMPTS + 1

        if map_ready and stable_board_state is not None:
            if not map_emitted:
                transformed_state = map_transform(stable_board_state)
                for i in range(12):
                    print("%s" % (transformed_state[16*i : 16*i+16]))
                print("E")
                map_emitted = True

            now = time.ticks_ms()
            if time.ticks_diff(now, last_emit) >= 250:
                car_state = detect_car_state(img, centers)
                emit = False
                if car_state is not None and last_car is not None:
                    dx = car_state["x"] - last_car["x"]
                    dy = car_state["y"] - last_car["y"]
                    d = math.sqrt(dx * dx + dy * dy)
                    if (d >= 0.10) or (car_state["orientation"] != last_car["orientation"]):
                        emit = True
                elif car_state is not None and last_car is None:
                    emit = True

                if emit and car_state is not None and car_state.get("x") is not None:
                    board_with_car = _overlay_car_on_board(stable_board_state, car_state)
                    transformed_state = map_transform(board_with_car)
                    print("Car: %.2f %.2f %s" % (car_state["x"], car_state["y"], car_state["orientation"]))
                    for i in range(12):
                        print("%s" % (transformed_state[16*i : 16*i+16]))
                    print("E")
                    last_car = car_state
                    last_emit = now

        #elif attempts > MAX_ATTEMPTS:
            #element_update(centers, img, binary, map_game)

        #if (board_state != last_board_state):
            #for i in range(16):
                #print(f"{board_state[12*i : 12*i+12]}")
            #last_board_state = board_state
            #print(f"E\n")

if __name__ == '__main__':
    main()
