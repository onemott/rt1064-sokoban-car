# openart_map_recognize_main_abs_always.py
# ==========================================
# ★ 当前地图端正在使用的版本（生产版本）
# ==========================================
import sensor, image, time, math, os, machine
from machine import UART

# --- sensor 曝光参数 (分阶段独立调试; 放此处因启动即用, 无法集中到顶部配置区) ---
EXPOSURE_US_INIT = 900             # 启动初始曝光 (sensor 初始化处)
EXPOSURE_US_TRACKING = 900          # TRACKING 阶段曝光 (进 TRACKING 时切)
EXPOSURE_US_FINDMAP = 900            # FIND_MAP 阶段曝光 (REMAP 退回 FIND_MAP 时切)

sensor.reset()  # 重置摄像头，恢复默认配置
sensor.set_pixformat(sensor.RGB565)  # 可改为 sensor.GRAYSCALE / sensor.BAYER / sensor.YUV422
sensor.set_framesize(sensor.QVGA)
sensor.set_framerate(60)

sensor.set_auto_whitebal(False)  # True/False；若 False 可追加 rgb_gain_db=(r,g,b) 手动设增益
sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US_INIT)  # True/False；若 False 可改 exposure_us=任意整数微秒
sensor.set_auto_gain(False)  # True/False；若 False 可追加 gain_db=任意浮点增益值
sensor.skip_frames(time=200)  # time=毫秒 或 n=帧数；可改任意正整数

uart = UART(12,baudrate=115200)

try:
    SCRIPT_NAME = __file__.replace("\\", "/").split("/")[-1]
except:
    SCRIPT_NAME = ""

IS_RELEASE_MODE = (SCRIPT_NAME == "main.py")
# 独立调试总开关。默认 False，保证时间戳版本与 main.py 使用相同的运行性能。
ENABLE_RUNTIME_DEBUG = 0
ENABLE_DEBUG_LOG = ENABLE_RUNTIME_DEBUG
ENABLE_DEBUG_DRAW = ENABLE_RUNTIME_DEBUG
ENABLE_DEBUG_DIAG = ENABLE_RUNTIME_DEBUG
ENABLE_ABS_LOG = False
# 是否在 OpenMV IDE 打印 [ABS] 逐帧定位日志
# 调试专用：True 时打印识别到的小车像素中心 cx/cy；默认关闭，不影响正常摄像头运行。
ENABLE_CAR_CENTER_PRINT = False

# --- 小车坐标换算模式（与文件名及 IS_RELEASE_MODE 无关） ---
# "REACHABLE_QUAD": 使用四个小车极限格中心建立固定坐标系。
# "MAP_CORNERS":    使用视觉识别/缓存得到的地图外框角点（原算法）。
CAR_COORDINATE_MODE = "REACHABLE_QUAD"
# REACHABLE_QUAD 下可选：
# "CALIBRATION_MESH"：外置8点标定网格，分片仿射并精确命中全部标定点（本版默认）。
# "TRIANGLE_AFFINE"：原四点分片三角形仿射。
# "HOMOGRAPHY"：透视单应性；"BILINEAR"：原双线性。
CAR_COORDINATE_TRANSFORM = "CALIBRATION_MESH"
# 调试标定文件只在启动时读取一次；缺失或无效时回退到代码内置的8点默认值。
CAR_CALIBRATION_FILE = "/sd/car_coordinate_points.txt"
# 小车参考点："BBOX_CENTER" 使用蓝绿合并外接框中心，"COLOR_MIDPOINT" 保留原蓝绿中心平均值。
CAR_REFERENCE_POINT_MODE = "BBOX_CENTER"
# 四点区域外允许的归一化误差比例；0.05 表示横纵跨度各允许约 5%。
CAR_REACHABLE_OUTSIDE_MARGIN_RATIO = 0.05

# ABS/坐标输出的小数位数。内部透视变换仍保留浮点精度，最终输出统一按此值舍入。
COORDINATE_DECIMAL_PLACES = 2
# 最终 ABS 输出偏移；仅作用于滤波后的连续坐标，不影响内部格子判断。
COORDINATE_OUTPUT_ROW_OFFSET = -0.02
COORDINATE_OUTPUT_COL_OFFSET = -0.07

# --- ABS 坐标 SD 卡日志 ---
# 仅正式 TRACKING 阶段抽样记录，并批量写卡，避免影响地图识别速度。
# True：启动时覆盖旧日志并记录；False：不清空、不创建、不写入日志。
ENABLE_ABS_SD_LOG = True
ABS_SD_LOG_FILE = "/sd/abs_position.csv"
ABS_SD_LOG_EVERY = 5
ABS_SD_LOG_FLUSH_RECORDS = 12
ABS_SD_LOG_MAX_BYTES = 5 * 1024 * 1024
ABS_SD_LOG_TRACKING_ONLY = True

# --- 启动状态选择 ---
# 可选值: "FIND_MAP"（地图识别模式）或 "TRACKING"（循迹/定位模式）。
# 此参数与文件名无关；设为 TRACKING 时，需要固定坐标模式有效，或存在有效地图角点。
START_MODE = "FIND_MAP"

# ============================================================================================
# 调参配置区 (集中放置, 调试改这里)
# 所有可调参数宏集中于此; 改参只需来这一处。注释格式: 作用 | 调试: 调参方向
# 注: sensor 曝光 (EXPOSURE_US_INIT/TRACKING/FINDMAP) 见文件顶部 import 后 — 启动即用, 无法集中本区
# ============================================================================================

# --- 地图边框方案选择 (find_map_corners 仲裁) ---
MAP_CORNER_SCHEME = "auto"             # 方案: "auto"(自动仲裁)/"gray"(强制灰度)/"blue"(强制蓝)/"fused"(强制融合)
                                        # 调试: 怀疑某方案拖累识别时强制另一方案验证; 默认 auto 零回归

# --- 方案 1: 灰度边框检测 (亮度二值化找墙体) ---
GRAY_BIN_THRESHOLD = (65, 255)        # 100对应 1500曝光 二值化亮度范围 (L 通道), 墙体浅色亮。调试: 墙体漏检(底部缺失)时降下限; 噪点多时升下限
GRAY_CLOSE_RADIUS = 2                  # 闭运算半径 (连接间隙)。调试: 墙体断裂成多块时增大; 边缘发糊时减小
GRAY_BLOB_PIXELS_THRESHOLD = 2000      # 灰度 blob 最小像素数。调试: 噪点误判为墙时增大; 真墙漏检时减小
GRAY_BLOB_AREA_THRESHOLD = 2000        # 灰度 blob 最小外接矩形面积。调试: 同上

# --- 方案 2: 蓝色地面内推法 ---
BLUE_BLOB_PIXELS_THRESHOLD = 500       # 蓝色地面 blob 最小像素数。调试: 地面漏检时减小; 干扰色块误入时增大
BLUE_BLOB_AREA_THRESHOLD = 500         # 蓝色地面 blob 最小面积。调试: 同上
BLUE_INNER_RATIO_MIN = 0.8             # 蓝色地面长宽比下限 (理论 14/10=1.4)。调试: 漏斗/长条干扰误入时增大
BLUE_INNER_RATIO_MAX = 2.0             # 蓝色地面长宽比上限。调试: 同上, 误入时减小
BLUE_INNER_MIN_SIZE = 50               # 蓝色内框最小宽/高 (像素)。调试: 防过小误检触发内推; 太小区域应跳过
BLUE_BIN_CLOSE_RADIUS = 1              # 蓝色二值化闭运算半径。调试: 蓝色地面断裂时增大
BLUE_SCHEME_SIMPLE_MAX_RECT = True     # 简化版蓝色方案: 最大 blob 外接矩形直接外推 (跳过过滤/真实轮廓)。实测优于原版, 设为默认; 不行改 False 回原版

# --- 方案 2: 灰墙包裹校验 (蓝色地面外围必须有灰墙才算数) ---
BLUE_WALL_PROBE_PAD = 10               # 向外探测灰墙的像素数。调试: 探不到墙时增大; 靠近图像边时减小
BLUE_WALL_LUMA_THRESHOLD = 50          # 外围 ROI 平均亮度下限 (>= 视为灰墙)。调试: 正常地面被卡掉时降低; 干扰放进时升高
BLUE_WALL_WRAP_MIN_EDGES = 3           # 至少 N 方向被墙包裹才采信 (共 4)。调试: 3 宽松, 4 严格(易漏检)

# --- 方案仲裁与融合 ---
QUAD_SIMILAR_TOL = 0.15                # 两方案相似性容差 (相对图像尺寸)。调试: 差异大仍融合时降低; 总不融合时升高

# --- 边框格墙体表决 (classify_border_wall_vote + border 校验救回) ---
BORDER_VOTE_STEP_RATIO = 0.22          # 表决采样步长 (相对格子尺寸)。调试: 表决不准时调采样密度
BORDER_VOTE_ROI_RATIO = 0.18           # 表决采样 ROI 边长 (相对格子尺寸)。调试: 同上
BORDER_VOTE_MIN_PX = 2                 # 采样步长/ROI 最小像素。调试: 防极小格退化, 一般不动
BORDER_RESCUE_WALL_MARGIN = 1          # 救回为墙: 墙体票需多于地面票的差。调试: 边框格误判地面时减小(更易救回)
BORDER_RESCUE_WALL_RATIO_NUM = 2       # 救回为墙: 墙体票占比分子 (2/3)。调试: 救回过严时降低占比
BORDER_RESCUE_WALL_RATIO_DEN = 3       # 救回为墙: 占比分母。调试: 同上

# --- 小车色块 find_blobs 阈值 (detect_car_blob / analyze_car_detection_failure) ---
CAR_BLOB_PIXELS_THRESHOLD = 50         # 小车蓝/绿色块最小像素数。调试: 小车漏检时减小; 噪点误判车时增大
CAR_BLOB_AREA_THRESHOLD = 50           # 小车蓝/绿色块最小面积。调试: 同上
ENABLE_CAR_GREEN_FALLBACK = True       # 主阈值配对失败后，是否启用绿色加权备用阈值
ENABLE_CAR_BLUE_FALLBACK = True        # 主阈值配对失败后，是否启用蓝色加权备用阈值

# --- 蓝绿配对 (find_best_virtual_car_blob / detect_car_blob) ---
CAR_PAIRING_MULT_DEFAULT = 1.5         # 默认配对距离乘数 (蓝绿中心距 <= max(w,h)*mult)。调试: 配对不上时增大
CAR_PAIRING_MULT_TRACKING = 3.0        # TRACKING 配对乘数。调试: TRACKING 丢车时增大; 误配时减小
CAR_PAIRING_MULT_FINDMAP = 1.5         # FIND_MAP 配对乘数。调试: FIND_MAP 误配时减小
CAR_PAIRING_SCORE_SCALE = 1000         # 配对评分放大系数 (保整数精度)。调试: 一般不动

# --- FIND_MAP 网格匹配 (process_abs_tracking_frame, allow_check_reply=False) ---
CAR_STABLE_BIAS_RATIO = 0.6            # 上一稳定格距离折扣。调试: 越小越偏好稳定格(防跳格); 过小易锁死旧位置
CAR_GRID_MATCH_RADIUS = 0.6            # 网格匹配半径 (相对格子尺寸)。调试: 越小越严(易丢); 越大越宽(易误配)

# --- 中心采样 ROI (get_center_sample_roi / diagnose_car_neighbor_cell / Phase 3 背景排除法) ---
CENTER_SAMPLE_SCALE = 0.30             # 中心采样 ROI 边长 (相对格子尺寸)。调试: 空地误判墙时减小(防邻格色块溢出污染);
                                        #   0.5 已被证实会导致"黄箱旁蓝空地→墙", 降至 0.30
CENTER_SAMPLE_MIN_PX = 2               # 中心采样 ROI 最小像素。调试: 防极小格退化, 一般不动

# --- 滑动窗口 (process_abs_tracking_frame, TRACKING) ---
SLIDING_WINDOW_MIN_SIZE = 10           # 滑动窗口最小宽/高 (像素)。调试: 窗口太小丢车时增大; 欲强制全图时设很大

# --- 调试绘制开关 (配合 ENABLE_DEBUG_DRAW 总开关; 仅自动检测帧有 quad) ---
ENABLE_GRAY_QUAD_OUTLINE = False       # 绘制灰度方案边框 (黄)。调试: 看黄线是否偏移, 验证灰度方案
GRAY_QUAD_OUTLINE_COLOR = (255, 255, 0)
ENABLE_BLUE_INNER_QUAD_OUTLINE = False # 绘制蓝色内框 (绿)。调试: 看绿线验证蓝色地面检测范围
BLUE_INNER_QUAD_OUTLINE_COLOR = (0, 255, 0)
ENABLE_BLUE_OUTER_QUAD_OUTLINE = False # 绘制蓝色外推外框 (青)。调试: 看青线是否越界, 验证蓝色外推
BLUE_OUTER_QUAD_OUTLINE_COLOR = (0, 255, 255)
ENABLE_CAR_BLOB_OUTLINE = False    # 绘制小车色块外接矩形 (白)。调试: 看白框验证小车定位
CAR_BLOB_OUTLINE_COLOR = (255, 0, 0)
ENABLE_CAR_RAW_BLOB_OUTLINE = 0  # 单独绘制小车蓝/绿原始色块轮廓 (蓝框/绿框)。调试: 诊断配对失败/色块漏检
CAR_GREEN_BLOB_COLOR = (255, 255, 0)    # 绿色色块轮廓颜色 (绿)
CAR_BLUE_BLOB_COLOR = (0, 0, 0)     # 蓝色色块轮廓颜色 (蓝)
CAR_FALLBACK_BLOB_COLOR = (255, 0, 0)   # 实际使用备用阈值时的色块轮廓颜色 (红)
CAR_RAW_BLOB_THICKNESS = 1            # 原始色块轮廓线宽
ENABLE_GRID_DRAW = False               # 绘制 12×16 网格线+行号列标 (白)。调试: 验证角点透视映射; 关掉减视觉杂乱

# --- 调试绘制线宽 (配合上方开关; 仅调试模式生效) ---
DRAW_QUAD_OUTLINE_THICKNESS = 1       # 地图四边形边框线宽。调试: 线太细看不清时增大
DRAW_GRID_LINE_THICKNESS = 1          # draw_grid 网格线线宽。调试: 同上
DRAW_CAR_BLOB_THICKNESS = 1           # 小车色块外接矩形线宽。调试: 同上

# ----- FPS UART 发送配置 -----
ENABLE_FPS_UART = False       # 是否通过 UART 向小车发送地图端帧率
FPS_SEND_EVERY  = 15         # 每 N 帧发送一次帧率

# ----- FIND_MAP 识别帧率 UART 发送配置 -----
# 统计 FIND_MAP 阶段"进入完整地图识别管线"的帧: 角点可用即计数,
# 缓存/锁定/自动检测三种角点来源都算 (与正式使用 PREFER_CACHED_MAP_CORNERS=True
# 保持一致); 每帧管线含色块检测→网格映射→border 校验→地图字符串→投票维护。
# 每累计 FINDMAP_FPS_SEND_EVERY 个识别帧发送一次 "MFPS:<fps>" (组内等效帧率
# = 识别管线吞吐率)。
# 需与小车端宏 OPENART_FINDMAP_FPS_ENABLED (project_compile_switches.h) 配套:
# 两端宏均开启时, 小车端在 IPS200PRO 帧率页 (逻辑页 14) 实时显示;
# 两端宏均关闭时零 UART 流量, 主循环仅多一次常量布尔判断, 无性能影响。
ENABLE_FINDMAP_FPS_UART = False
FINDMAP_FPS_SEND_EVERY  = 10   # 每 N 个识别帧发送一次

# ----- TRACK 复检管线 (方案 B: 抽帧叠在 TRACKING 上) -----
# 独立常量开关, 风格对齐 ENABLE_FINDMAP_FPS_UART。摄像头端无 C 预编译,
# 关闭时主循环只多一次常量判断, 不扫 5x5、不发 RCHK/RFPS、不画框、不打印。
# 需与小车端 OPENART_RECHECK_* 宏配套; 单端开启另一端零行为差异。
ENABLE_RECHECK_PIPELINE = False    # 抽帧 5x5 扫箱/TNT + 发 RCHK
RECHECK_EVERY = 4                  # 每 N 个 TRACK 帧插入一次复检; 1=每帧
RECHECK_WINDOW_SIZE_GRID = 5       # 以小车像素中心为中心的网格窗口边长
ENABLE_RECHECK_FPS_UART = False     # 复检管线吞吐帧率 RFPS:<fps>
RECHECK_FPS_SEND_EVERY = 10        # 每 N 个复检帧发一次 RFPS
ENABLE_RECHECK_ROI_DRAW = 1     # 描绘 5x5 窗口边框 (不依赖 ENABLE_DEBUG_DRAW)
ENABLE_RECHECK_IDE_PRINT = 1    # OpenMV IDE 串口打印 5x5 内元素浮点格坐标
RECHECK_ROI_DRAW_COLOR = (255, 128, 0)
RECHECK_ROI_DRAW_THICKNESS = 1
RECHECK_SPLIT_BLOB_MARGIN_RATIO = 0.30  # 粘连色块包围盒对格心的放宽比例
RECHECK_SPLIT_SAMPLE_RATIO = 0.40       # 分割后每个格心的颜色复核采样尺寸

# ----- 关卡任务完成核验 (与小车端 LEVEL_TASK_VERIFY_ENABLED 配套) -----
# 摄像头端无 C 预编译。关断时零新协议、零新分支, 仍响应既有 $REMAP$/REQ:MAP。
# 开启时: MCU 在每关 Phase 2 后原地 $REMAP$ 再 REQ:MAP; 本端按既有 FIND_MAP
# 稳定提交发图 (有箱=真图, 无箱且边框合法=空图, 发车区=NOMAP)。
# 不新加命令。单端开启另一端零行为差。
ENABLE_LEVEL_TASK_VERIFY = True


# ----- Heartbeat UART 发送配置 -----
# 2026-06-02 增加: 配合 "debug2.log 显示 9958ms 完全无任何 UART 输出" 的故障定位。
# 作用: 无论 STATE_FIND_MAP 还是 STATE_TRACKING, 每 N 帧固定发一条 ALIVE。
# 价值: 日志里 ALIVE 序列断在哪一帧, 就能定位卡死发生在主循环哪一段。
# 与 FPS 的区别: FPS 只在 TRACKING 末尾发, ALIVE 在 try 顶层发, 覆盖两种状态。
HEARTBEAT_EVERY = 0         # 每 N 帧发一次心跳 (30fps 下 ≈ 1Hz, 不会喧宾夺主)

CAR_STATUS_FOUND = 0x01
CAR_STATUS_NO_GREEN = 0x02
CAR_STATUS_NO_BLUE = 0x04
CAR_STATUS_NO_PAIR = 0x08
CAR_STATUS_OUT_OF_ROI = 0x10

# ===================== 地图角点缓存配置（仿 E:/takephotos.py 的独立配置文件机制）=====================
# 有效缓存存在时优先固定使用；缓存不存在时，首次自动检测并通过边框校验后写入该文件。
MAP_CORNERS_CACHE_FILE = "/sd/last_map_corners.txt"
MAP_CORNERS_AUDIT_LOG_FILE = "/sd/new_map_corners.log"
MAP_CORNERS_FALLBACK_THRESHOLD = 3  # PREFER_CACHED_MAP_CORNERS=False 时，连续失败多少帧后回退缓存
RESET_MAP_CORNERS_CACHE_ON_POWER_ON = False  # 手工给定的缓存角点跨上电保留
# 摄像头与屏幕固定时，缓存角点比逐帧重识别更稳定。开启后，只要缓存有效，
# FIND_MAP、NOMAP、TRACKING 和 REMAP 后的所有处理都优先使用同一组缓存角点/ROI；
# 仅在缓存不存在或格式无效时才自动识别边框并生成新缓存。
PREFER_CACHED_MAP_CORNERS = True

# P0 角点粘性锁定 (自动检测成功后跳过 find_map_corners):
# FIND_MAP/NOMAP 稳态每帧省一次全量角点检测 (灰度copy+形态学+多路find_blobs+双方案仲裁)。
# 漂移兜底: 锁定后 border 校验连续失败达 LOCKED_BORDER_FAIL_THRESHOLD 帧才解锁回自动检测。
# 烧板验证若有角点不更新/识别卡死, 置 ENABLE_FINDMAP_CORNER_LOCK=False 一键回原行为。
ENABLE_FINDMAP_CORNER_LOCK = True
LOCKED_BORDER_FAIL_THRESHOLD = 3

# 滑动窗口 ROI (TRACKING 热路径性能优化):
# 用上一帧小车像素位置算一个 WINDOW_SIZE_GRID 格的局部窗口作 find_blobs 的 roi,
# 避免每帧全图扫描小车色块。仅 TRACKING (allow_check_reply=True) 启用;
# FIND_MAP 仍用全图 (车静态 + 需要全图诊断)。
# 命中失败时自动回退全图重扫, 保证丢车诊断语义不变 (不在 "窗口内没有" 上误判 OUT_OF_ROI)。
# 烧板验证若有丢车/检测不稳, 置 ENABLE_SLIDING_WINDOW=False 一键回全图。
ENABLE_SLIDING_WINDOW = True
WINDOW_SIZE_GRID = 3     # 窗口尺寸 (网格数), 建议 3~5; 太小易丢车, 太大收益低

# 滑动窗口状态 (TRACKING 帧间复用上一帧小车像素中心)
last_car_px = None       # (cx, cy) 上一帧小车中心像素坐标
last_car_valid = False   # 是否有有效的上一帧位置

# ABS 两帧滑动平均状态。保存上一帧原始坐标，不保存滤波后的坐标。
last_abs_raw_row = None
last_abs_raw_col = None

# 颜色阈值配置 (Updated from 寻找色块 调试版.py)
# 1=TNT, 2=Box, 4=Dest, 8=Car
RED_THRESHOLD =  (21, 100, 61, 90, -43, 56)     # 红色(TNT)1500曝光(0, 100, 35, 127, -75, 61)
YELLOW_THRESHOLD = (47, 100, -53, 6, 52, 127)   # 黄色(箱子)准确的(47, 100, -53, 6, 52, 127)
LA_PINK_THRESHOLD = (0, 100, 79, 127, -88, -50)   #目的地
CAR_THRESHOLD = (70, 100, -128, -33, -128, 127)    # 小车(淡蓝/淡绿)和黄色箱子
CAR_THRESHOLD_PART1_GREEN = (40, 100, -128, -41, 5, 85)#(0, 100, -128, -51, 5, 85)
CAR_THRESHOLD_PART2_BLUE =(40, 100, -128, -12, -128, -10)#(40, 100, -128, -14, -128, -10))
ground_threshold = (15, 54, 29, 78, -107, -73) # 地面阈值 (原有)

def log_event(tag, message):
    if not ENABLE_DEBUG_LOG:
        return
    print("[%s] %s" % (tag, message))

def log_block(tag, title, body):
    if not ENABLE_DEBUG_LOG:
        return
    print("[%s] %s" % (tag, title))
    print(body)

def build_log_summary(committed_kind, real_current, real_best, nomap_current, nomap_best):
    kind = committed_kind if committed_kind else "none"
    return "kind=%s | real_current=%d | real_best=%d | nomap_current=%d | nomap_best=%d" % (
        kind, real_current, real_best, nomap_current, nomap_best
    )

def save_map_corners_to_file(corners, path=MAP_CORNERS_CACHE_FILE):
    """把四个角点（左上、右上、右下、左下）逐行写入独立配置文件。"""
    if not corners or len(corners) != 4:
        return False
    try:
        with open(path, "w") as f:
            for pt in corners:
                f.write("%d,%d\n" % (int(pt[0]), int(pt[1])))
        log_event("CORNERS", "Saved auto-detected corners to %s: %s" % (path, str(corners)))
        return True
    except Exception as e:
        log_event("CORNERS", "Failed to save corners to %s: %s" % (path, str(e)))
        return False

def append_new_map_corners_log(remap_seq, frame_count, corners, source,
                               cached_corners=None,
                               path=MAP_CORNERS_AUDIT_LOG_FILE):
    """追加记录地图修改后重新检测到的角点，不改写运行时角点缓存。"""
    try:
        if corners and len(corners) == 4:
            corners_text = ";".join(["%d,%d" % (int(pt[0]), int(pt[1])) for pt in corners])
            delta_text = "none"
            if cached_corners and len(cached_corners) == 4:
                delta_text = ";".join([
                    "%d,%d" % (int(corners[i][0]) - int(cached_corners[i][0]),
                                int(corners[i][1]) - int(cached_corners[i][1]))
                    for i in range(4)
                ])
            line = "remap=%d frame=%d status=found source=%s corners=%s delta_from_cache=%s\n" % (
                remap_seq, frame_count, source, corners_text, delta_text)
        else:
            line = "remap=%d frame=%d status=not_found source=%s\n" % (
                remap_seq, frame_count, source)

        with open(path, "a") as f:
            f.write(line)
        log_event("CORNERS_AUDIT", "Appended new-corner check to %s: %s" %
                  (path, line.strip()))
        return True
    except Exception as e:
        log_event("CORNERS_AUDIT", "Failed to append new-corner check to %s: %s" %
                  (path, str(e)))
        return False

def load_map_corners_from_file(path=MAP_CORNERS_CACHE_FILE):
    """从独立配置文件中读取上一次保存的四个角点；不可用时返回 None。"""
    try:
        with open(path, "r") as f:
            content = f.read()
    except Exception as e:
        log_event("CORNERS", "No cached corners file at %s (%s)" % (path, str(e)))
        return None
    pts = []
    for line in content.strip().split("\n"):
        line = line.strip()
        if not line:
            continue
        parts = line.split(",")
        if len(parts) != 2:
            return None
        try:
            pts.append((int(parts[0]), int(parts[1])))
        except Exception:
            return None
    if len(pts) == 4:
        log_event("CORNERS", "Loaded cached corners from %s: %s" % (path, str(pts)))
        return pts
    return None

def reset_map_corners_cache_for_boot(path=MAP_CORNERS_CACHE_FILE):
    """上电复位时删除旧角点缓存；软件复位和无法识别复位原因时保留。"""
    if not RESET_MAP_CORNERS_CACHE_ON_POWER_ON:
        return False
    try:
        reset_cause = machine.reset_cause()
        power_on_reset = machine.PWRON_RESET
    except Exception as e:
        log_event("CORNERS", "Reset cause unavailable; keeping corners cache (%s)" % str(e))
        return False

    if reset_cause != power_on_reset:
        log_event("CORNERS", "Non-power-on reset; keeping corners cache (cause=%s)" % str(reset_cause))
        return False

    try:
        os.remove(path)
        log_event("CORNERS", "Power-on reset; removed old corners cache: %s" % path)
    except Exception as e:
        # 文件不存在时也已满足“本次上电不使用旧缓存”的要求。
        log_event("CORNERS", "Power-on reset; no old corners cache to remove (%s)" % str(e))
    return True

def create_car_status_diag():
    return {
        "last_status": -1,
        "status_streak": 0,
        "failure_total": 0,
        "failure_by_status": {}
    }

def car_status_is_failure(status_flags):
    return status_flags not in (0, CAR_STATUS_FOUND)

def update_car_status_diag(diag, status_flags):
    if diag is None:
        return None
    if status_flags == diag["last_status"]:
        diag["status_streak"] += 1
        return diag

    diag["last_status"] = status_flags
    diag["status_streak"] = 1
    if car_status_is_failure(status_flags):
        failure_by_status = diag["failure_by_status"]
        diag["failure_total"] += 1
        failure_by_status[status_flags] = failure_by_status.get(status_flags, 0) + 1
    return diag

def get_car_status_reason_count(diag, status_flags):
    if diag is None or not car_status_is_failure(status_flags):
        return 0
    return diag["failure_by_status"].get(status_flags, 0)

def build_car_status_packet(status_flags, diag):
    if diag is None:
        return "CSTAT:%d\n" % status_flags
    return "CSTAT:%d;NF:%d;ST:%d;SE:%d\n" % (
        status_flags,
        diag["failure_total"],
        diag["status_streak"],
        get_car_status_reason_count(diag, status_flags)
    )

ABS_DIAG_NONE = 0
ABS_DIAG_MAP_MISSING = 1
ABS_DIAG_DIM_INVALID = 2
ABS_DIAG_CENTERS_FAIL = 3
ABS_DIAG_UV_FAIL = 4
ABS_DIAG_CONF_LOW = 5

# ABS 断流错误码（$ABSBREAK$:N 的 N）
ABSBREAK_CAR_NOT_FOUND = 0  # 小车未检测到（无色块/无配对）
ABSBREAK_MAP_MISSING  = 1  # 地图角点丢失
ABSBREAK_DIM_INVALID  = 2  # 地图边界尺寸无效
ABSBREAK_CENTERS_FAIL = 3  # 格心计算失败
ABSBREAK_UV_FAIL      = 4  # UV 坐标逆映射失败
ABSBREAK_OUT_OF_ROI   = 5  # 小车超出搜索 ROI

def create_abs_diag():
    return {
        "last_reason": ABS_DIAG_NONE,
        "reason_streak": 0,
        "failure_total": 0,
        "failure_by_reason": {},
        "last_packet": ""
    }

def update_abs_diag(diag, reason_code):
    if diag is None:
        return None
    if reason_code == ABS_DIAG_NONE:
        diag["last_reason"] = ABS_DIAG_NONE
        diag["reason_streak"] = 0
        return diag
    if reason_code == diag["last_reason"]:
        diag["reason_streak"] += 1
        return diag

    diag["last_reason"] = reason_code
    diag["reason_streak"] = 1
    failure_by_reason = diag["failure_by_reason"]
    diag["failure_total"] += 1
    failure_by_reason[reason_code] = failure_by_reason.get(reason_code, 0) + 1
    return diag

def get_abs_diag_reason_count(diag, reason_code):
    if diag is None or reason_code == ABS_DIAG_NONE:
        return 0
    return diag["failure_by_reason"].get(reason_code, 0)

def build_abs_diag_packet(diag):
    if diag is None:
        return "ADIAG:0;NF:0;ST:0;SE:0\n"
    return "ADIAG:%d;NF:%d;ST:%d;SE:%d\n" % (
        diag["last_reason"],
        diag["failure_total"],
        diag["reason_streak"],
        get_abs_diag_reason_count(diag, diag["last_reason"])
    )

def push_abs_diag(reason_code, diag):
    update_abs_diag(diag, reason_code)
    packet = build_abs_diag_packet(diag)
    if diag is not None and packet == diag["last_packet"]:
        return
    uart.write(packet)
    if diag is not None:
        diag["last_packet"] = packet

def maybe_send_car_status(last_status_flags, last_status_tick_ms, status_flags, diag=None, period_ms=500):
    now_tick_ms = time.ticks_ms()
    if (status_flags != last_status_flags or
            time.ticks_diff(now_tick_ms, last_status_tick_ms) >= period_ms):
        uart.write(build_car_status_packet(status_flags, diag))
        return status_flags, now_tick_ms
    return last_status_flags, last_status_tick_ms

def report_abs_failure(car_status_diag, last_car_status_flags, last_car_status_tick_ms,
                       break_reason_out, break_reason_code,
                       status_flags=CAR_STATUS_OUT_OF_ROI, period_ms=100):
    """ABS 失败路径统一: 更新车状态诊断 + 发 CSTAT + 写 break_reason。
    用于 map_missing/dim_invalid/uv_fail/centers_fail/out_of_roi/car_not_found 等失败分支。
    返回 (last_car_status_flags, last_car_status_tick_ms)。"""
    update_car_status_diag(car_status_diag, status_flags)
    last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
        last_car_status_flags, last_car_status_tick_ms,
        status_flags, car_status_diag, period_ms=period_ms)
    if break_reason_out is not None:
        break_reason_out[0] = break_reason_code
    return last_car_status_flags, last_car_status_tick_ms



# ----- 小车备用阈值 (2026-06-02 现场实测, 不同地图区域下的 8 组蓝/绿) -----
# 现场问题: 主阈值 (65,100,...) 在小车移到地图边缘/角落时, 因曝光和色温变化,
#          蓝/绿色块偏离主阈值 → 找不到 blob → find_best_virtual_car_blob 配对失败
#          → 报 CAR_STATUS_NO_PAIR → ABS 断流。
# 修法: 把 8 组备用阈值 union 成 1 个 "宽阈值", 跟主阈值一起传给 find_blobs。
#       1 次 find_blobs 调用内部分别按 2 个 threshold 跑, 合并 blob 返回 → 性能 ≈ 2x 主阈值,
#       但配对过滤阶段会把噪声 blob 自然筛掉, 不影响 ABS 输出。
#
# 8 个蓝 (按用户标的位置):
#  1: (64, 89, -48, -19, -34, -5)   左上
#  2: (64, 93, -51, -31, -21, -6)   右下
#  3: (62, 93, -52, -17, -32, -2)   左下
#  4: (81, 92, -57, -28, -31, 6)    中心
#  5: (83, 92, -55, -35, -30, 9)    右上
#  6: (76, 93, -58, -27, -30, 8)    右上角
#  7: (78, 93, -59, -30, -31, 3)    右下角
#  8: (83, 92, -57, -34, -24, 2)    近左上
#  8 个绿 (按用户标的位置):
#  1: (76, 90, -84, -34, 7, 84)     右上
#  2: (77, 90, -84, -34, 7, 84)     右下
#  3: (76, 90, -81, -40, 7, 84)     中心
#  4: (57, 89, -86, -26, -6, 84)    左下
#  5: (57, 91, -86, -23, -6, 84)    左下角
#  6: (68, 91, -86, -23, -6, 84)    左上角
#  7: (68, 90, -79, -22, 7, 83)     近左上
#  8: (77, 90, -80, -33, -4, 87)    右下
CAR_BLUE_ALTS = [
    (37, 100, -65, -20, -34, 16),  # 1 中心
    (48, 91, -68, -7, -85, -6),  # 2 左上
    (57, 90, -65, -6, -65, -10),  # 3 左下
    (46, 91, -65, -8, -65, -10),   # 4 右上
    (46, 91, -65, -8, -65, -10),   # 5 右下
]
CAR_GREEN_ALTS = [
    (78, 90, -128, -52, 15, 86),    # 1 中心
    (54, 90, -128, -51, 15, 90),    # 2 左上
    (48, 100, -128, -45, 25, 78),    # 3 左下
    (35, 100, -128, -46, 20, 90),   # 4 右上
    (37, 100, -128, -49, 15, 79),   # 5 右下
]

CAR_FALLBACK_MAIN_WEIGHT = 0.5
CAR_FALLBACK_POSITION_WEIGHT = 0.1

def round_threshold_value(value):
    """传统四舍五入到整数，兼容 LAB 阈值中的负数。"""
    if value >= 0:
        return int(value + 0.5)
    return int(value - 0.5)

def build_weighted_car_threshold(main_threshold, position_thresholds):
    """主阈值占 0.5，中心及四角位置各占 0.1。"""
    total_weight = (CAR_FALLBACK_MAIN_WEIGHT +
                    CAR_FALLBACK_POSITION_WEIGHT * len(position_thresholds))
    result = []
    for channel_idx in range(6):
        weighted_value = main_threshold[channel_idx] * CAR_FALLBACK_MAIN_WEIGHT
        for threshold in position_thresholds:
            weighted_value += threshold[channel_idx] * CAR_FALLBACK_POSITION_WEIGHT
        result.append(round_threshold_value(weighted_value / total_weight))
    return tuple(result)

CAR_BLUE_WEIGHTED = build_weighted_car_threshold(
    CAR_THRESHOLD_PART2_BLUE, CAR_BLUE_ALTS)
CAR_GREEN_WEIGHTED = build_weighted_car_threshold(
    CAR_THRESHOLD_PART1_GREEN, CAR_GREEN_ALTS)

# 针对不同物体设置独立的过滤阈值 {code: (min_pixels, min_area, max_pixels, max_area)}
# 放宽 max_pixels 和 max_area 以允许相邻元素粘连 (参考 寻找色块.py)
THRESHOLDS_CONFIG = {
    1: (55, 60, 10000, 10000), # TNT
    2: (60, 70, 10000, 10000), # Box
    4: (80, 80, 10000, 10000), # Dest
    8: (70, 80, 10000, 10000)  # Car
}

RawGrid_rows = 12
RawGrid_cols = 16
DEBUG_CAR_NEIGHBOR_DIAG = False
CAR_DIAG_EXPAND_RATIO = 0.18
CAR_DIAG_OFFSET_RATIO = 0.30
ENABLE_ABS_MEASUREMENT = True
ABS_MEASUREMENT_MIN_CONFIDENCE = 0.30

# --- REACHABLE_QUAD 模式的8点小车标定 ---
# 每项为 (row, col, pixel_x, pixel_y)。前四项仍按左上、右上、右下、左下排列，
# 用于搜索 ROI、边界容差和旧算法回退；后四项用于校正地图中部的局部误差。
CAR_CALIBRATION_DEFAULT_POINTS = [
    (2.0, 2.0, 53.5, 45.75),
    (2.0, 15.0, 278.25, 45.25),
    (11.0, 15.0, 276.5, 192.0),
    (11.0, 2.0, 56.0, 193.0),
    (5.0, 7.0, 139.75, 94.5),
    (5.0, 10.0, 193.0, 94.5),
    (8.0, 10.0, 193.0, 143.75),
    (8.0, 7.0, 140.0, 144.0),
]
CAR_CALIBRATION_EXPECTED_COORDS = (
    (2.0, 2.0), (2.0, 15.0), (11.0, 15.0), (11.0, 2.0),
    (5.0, 7.0), (5.0, 10.0), (8.0, 10.0), (8.0, 7.0),
)
# 外环四块各拆两个三角形，中部再拆两个；10片完整覆盖可达区域。
CAR_CALIBRATION_TRIANGLES = (
    (0, 1, 5), (0, 5, 4),
    (1, 2, 6), (1, 6, 5),
    (3, 7, 6), (3, 6, 2),
    (0, 4, 7), (0, 7, 3),
    (4, 5, 6), (4, 6, 7),
)

CAR_CALIBRATION_POINTS = list(CAR_CALIBRATION_DEFAULT_POINTS)
CAR_REACHABLE_QUAD = [
    (point[2], point[3]) for point in CAR_CALIBRATION_POINTS[:4]
]
CAR_REACHABLE_MAP_QUAD = [
    (2.0, 2.0),    # (col, row)，对应左上
    (15.0, 2.0),   # 对应右上
    (15.0, 11.0),  # 对应右下
    (2.0, 11.0),   # 对应左下
]

CAR_REACHABLE_ROI_PAD = 12  # 极限格中心向外扩展，避免车体色块被 ROI 裁掉

def validate_reachable_quad(quad):
    """检查四点是否构成按左上、右上、右下、左下排列的有效凸四边形。"""
    if not quad or len(quad) != 4:
        return False
    try:
        points = [(float(p[0]), float(p[1])) for p in quad]
    except Exception:
        return False

    cross_values = []
    for i in range(4):
        ax, ay = points[i]
        bx, by = points[(i + 1) % 4]
        cx, cy = points[(i + 2) % 4]
        cross_values.append((bx - ax) * (cy - by) - (by - ay) * (cx - bx))

    if any(abs(value) < 1e-6 for value in cross_values):
        return False
    all_positive = all(value > 0 for value in cross_values)
    all_negative = all(value < 0 for value in cross_values)
    return all_positive or all_negative

def point_in_convex_quad(point, quad):
    """判断点是否位于凸四边形内部或边界上。"""
    px, py = point
    signs = []
    for index in range(4):
        ax, ay = quad[index]
        bx, by = quad[(index + 1) % 4]
        cross = (bx - ax) * (py - ay) - (by - ay) * (px - ax)
        if abs(cross) > 1e-6:
            signs.append(cross > 0.0)
    return not signs or all(value == signs[0] for value in signs)

def validate_car_calibration_points(points):
    """校验8点顺序、外框/内框形状及全部网格三角形。"""
    if not points or len(points) != 8:
        return False
    try:
        normalized = [tuple(float(value) for value in point) for point in points]
    except Exception:
        return False

    for index, point in enumerate(normalized):
        if len(point) != 4:
            return False
        expected_row, expected_col = CAR_CALIBRATION_EXPECTED_COORDS[index]
        if (abs(point[0] - expected_row) > 1e-6 or
                abs(point[1] - expected_col) > 1e-6):
            return False

    pixel_points = [(point[2], point[3]) for point in normalized]
    outer_quad = pixel_points[:4]
    inner_quad = pixel_points[4:]
    if (not validate_reachable_quad(outer_quad) or
            not validate_reachable_quad(inner_quad)):
        return False
    for point in inner_quad:
        if not point_in_convex_quad(point, outer_quad):
            return False

    for ia, ib, ic in CAR_CALIBRATION_TRIANGLES:
        ax, ay = pixel_points[ia]
        bx, by = pixel_points[ib]
        cx, cy = pixel_points[ic]
        area_twice = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        if abs(area_twice) < 1e-6:
            return False
    return True

def load_car_calibration_points_from_file(path=CAR_CALIBRATION_FILE):
    """读取 row,col,cx,cy 格式的8点标定文件，并按固定坐标顺序整理。"""
    try:
        with open(path, "r") as calibration_file:
            content = calibration_file.read()
    except Exception as e:
        log_event("CAR_CAL", "No calibration file at %s (%s)" % (path, str(e)))
        return None

    points_by_coord = {}
    for raw_line in content.split("\n"):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split(",")
        if len(parts) != 4:
            return None
        try:
            row = float(parts[0].strip())
            col = float(parts[1].strip())
            pixel_x = float(parts[2].strip())
            pixel_y = float(parts[3].strip())
        except Exception:
            return None

        matched_coord = None
        for expected_row, expected_col in CAR_CALIBRATION_EXPECTED_COORDS:
            if (abs(row - expected_row) <= 1e-6 and
                    abs(col - expected_col) <= 1e-6):
                matched_coord = (expected_row, expected_col)
                break
        if matched_coord is None or matched_coord in points_by_coord:
            return None
        points_by_coord[matched_coord] = (
            matched_coord[0], matched_coord[1], pixel_x, pixel_y)

    if len(points_by_coord) != len(CAR_CALIBRATION_EXPECTED_COORDS):
        return None
    ordered_points = [
        points_by_coord[coord] for coord in CAR_CALIBRATION_EXPECTED_COORDS
    ]
    if not validate_car_calibration_points(ordered_points):
        return None
    return ordered_points

def apply_car_calibration_points(points):
    """替换运行时8点标定，并同步刷新外框和旧单应性缓存。"""
    global CAR_CALIBRATION_POINTS, CAR_REACHABLE_QUAD
    global CAR_REACHABLE_QUAD_VALID, _car_reachable_homography
    if not validate_car_calibration_points(points):
        return False
    CAR_CALIBRATION_POINTS = [tuple(point) for point in points]
    CAR_REACHABLE_QUAD = [
        (point[2], point[3]) for point in CAR_CALIBRATION_POINTS[:4]
    ]
    CAR_REACHABLE_QUAD_VALID = validate_reachable_quad(CAR_REACHABLE_QUAD)
    _car_reachable_homography = None
    return CAR_REACHABLE_QUAD_VALID

CAR_REACHABLE_QUAD_VALID = (
    validate_car_calibration_points(CAR_CALIBRATION_POINTS) and
    validate_reachable_quad(CAR_REACHABLE_QUAD)
)

_car_reachable_homography = None

def solve_homography(src_points, dst_points):
    """用四组对应点求 3x3 单应性矩阵，返回 8 个自由参数加末项 1。"""
    if (not src_points or not dst_points or
            len(src_points) != 4 or len(dst_points) != 4):
        return None

    matrix = []
    for index in range(4):
        sx, sy = src_points[index]
        dx, dy = dst_points[index]
        matrix.append([
            sx, sy, 1.0, 0.0, 0.0, 0.0, -dx * sx, -dx * sy, dx
        ])
        matrix.append([
            0.0, 0.0, 0.0, sx, sy, 1.0, -dy * sx, -dy * sy, dy
        ])

    # 高斯消元并选主元，避免某一列较小时数值不稳定。
    size = 8
    for column in range(size):
        pivot = column
        pivot_abs = abs(matrix[pivot][column])
        for row in range(column + 1, size):
            value_abs = abs(matrix[row][column])
            if value_abs > pivot_abs:
                pivot = row
                pivot_abs = value_abs
        if pivot_abs < 1e-9:
            return None

        if pivot != column:
            matrix[column], matrix[pivot] = matrix[pivot], matrix[column]

        divisor = matrix[column][column]
        for j in range(column, size + 1):
            matrix[column][j] /= divisor

        for row in range(size):
            if row == column:
                continue
            factor = matrix[row][column]
            if abs(factor) < 1e-12:
                continue
            for j in range(column, size + 1):
                matrix[row][j] -= factor * matrix[column][j]

    return [matrix[index][size] for index in range(size)] + [1.0]

def apply_homography(homography, px, py):
    """把像素点映射到目标坐标，返回 (col, row)。"""
    if not homography or len(homography) != 9:
        return None
    denominator = (
        homography[6] * px + homography[7] * py + homography[8]
    )
    if abs(denominator) < 1e-9:
        return None

    mapped_col = (
        homography[0] * px + homography[1] * py + homography[2]
    ) / denominator
    mapped_row = (
        homography[3] * px + homography[4] * py + homography[5]
    ) / denominator
    return (mapped_col, mapped_row)

def get_car_reachable_homography():
    """惰性计算并缓存四个极限位置到完整地图格心坐标的透视矩阵。"""
    global _car_reachable_homography
    if _car_reachable_homography is not None:
        return _car_reachable_homography
    if not CAR_REACHABLE_QUAD_VALID:
        return None

    _car_reachable_homography = solve_homography(
        CAR_REACHABLE_QUAD, CAR_REACHABLE_MAP_QUAD)
    return _car_reachable_homography

def triangle_barycentric_weights(px, py, point_a, point_b, point_c):
    """返回像素点在三角形中的三个重心权重；退化三角形返回 None。"""
    ax, ay = point_a
    bx, by = point_b
    cx, cy = point_c
    denominator = ((by - cy) * (ax - cx) +
                   (cx - bx) * (ay - cy))
    if abs(denominator) < 1e-9:
        return None

    weight_a = ((by - cy) * (px - cx) +
                (cx - bx) * (py - cy)) / denominator
    weight_b = ((cy - ay) * (px - cx) +
                (ax - cx) * (py - cy)) / denominator
    weight_c = 1.0 - weight_a - weight_b
    return (weight_a, weight_b, weight_c)

def map_car_with_triangle_affine(px, py):
    """将四边形分成两个三角形，选择最接近点所在区域的一片做仿射映射。"""
    triangle_indices = ((0, 1, 2), (0, 2, 3))
    best_result = None
    best_outside_penalty = None

    for indices in triangle_indices:
        ia, ib, ic = indices
        weights = triangle_barycentric_weights(
            px, py,
            CAR_REACHABLE_QUAD[ia],
            CAR_REACHABLE_QUAD[ib],
            CAR_REACHABLE_QUAD[ic]
        )
        if weights is None:
            continue

        # 三个权重都在 0~1 时点位于三角形内；超出时选择负权重总量更小的一片。
        outside_penalty = 0.0
        for weight in weights:
            if weight < 0.0:
                outside_penalty += -weight

        dst_a = CAR_REACHABLE_MAP_QUAD[ia]
        dst_b = CAR_REACHABLE_MAP_QUAD[ib]
        dst_c = CAR_REACHABLE_MAP_QUAD[ic]
        mapped_col = (weights[0] * dst_a[0] +
                      weights[1] * dst_b[0] +
                      weights[2] * dst_c[0])
        mapped_row = (weights[0] * dst_a[1] +
                      weights[1] * dst_b[1] +
                      weights[2] * dst_c[1])

        if (best_result is None or
                outside_penalty < best_outside_penalty):
            best_result = (mapped_col, mapped_row)
            best_outside_penalty = outside_penalty

    return best_result

def map_car_with_calibration_mesh(px, py):
    """使用外置8点组成的10片三角网格，将像素中心映射为 (col, row)。"""
    if not CAR_REACHABLE_QUAD_VALID:
        return None

    best_result = None
    best_outside_penalty = None
    for ia, ib, ic in CAR_CALIBRATION_TRIANGLES:
        point_a = CAR_CALIBRATION_POINTS[ia]
        point_b = CAR_CALIBRATION_POINTS[ib]
        point_c = CAR_CALIBRATION_POINTS[ic]
        weights = triangle_barycentric_weights(
            px, py,
            (point_a[2], point_a[3]),
            (point_b[2], point_b[3]),
            (point_c[2], point_c[3])
        )
        if weights is None:
            continue

        outside_penalty = 0.0
        for weight in weights:
            if weight < 0.0:
                outside_penalty += -weight

        mapped_row = (weights[0] * point_a[0] +
                      weights[1] * point_b[0] +
                      weights[2] * point_c[0])
        mapped_col = (weights[0] * point_a[1] +
                      weights[1] * point_b[1] +
                      weights[2] * point_c[1])
        result = (mapped_col, mapped_row)

        # 内部点命中第一片有效三角形后即可返回；共享边上的相邻片结果一致。
        if outside_penalty <= 1e-7:
            return result
        if (best_result is None or
                outside_penalty < best_outside_penalty):
            best_result = result
            best_outside_penalty = outside_penalty

    # 轻微越界时交给现有范围容差继续判断；明显越界仍会触发 ABS 保护。
    return best_result

def get_car_tracking_roi(img, map_corners):
    """根据坐标模式返回小车搜索 ROI；固定四点模式不依赖 map_corners。"""
    use_reachable_quad = (
        CAR_COORDINATE_MODE == "REACHABLE_QUAD" and
        CAR_REACHABLE_QUAD_VALID
    )
    source_quad = CAR_REACHABLE_QUAD if use_reachable_quad else map_corners
    if not source_quad or len(source_quad) != 4:
        return None

    xs = [int(point[0]) for point in source_quad]
    ys = [int(point[1]) for point in source_quad]
    x_min = min(xs)
    y_min = min(ys)
    x_max = max(xs)
    y_max = max(ys)

    pad = CAR_REACHABLE_ROI_PAD if use_reachable_quad else 0
    roi_x = max(0, x_min - pad)
    roi_y = max(0, y_min - pad)
    roi_x2 = min(img.width(), x_max + pad)
    roi_y2 = min(img.height(), y_max + pad)
    roi_w = roi_x2 - roi_x
    roi_h = roi_y2 - roi_y
    if roi_w <= 0 or roi_h <= 0:
        return None
    return (roi_x, roi_y, roi_w, roi_h)

def find_grid_centers(corners, rows=RawGrid_rows, cols=RawGrid_cols):
    """
    根据四个角点和行列数，计算每个格子的中心坐标
    corners: [(x1,y1), (x2,y2), (x3,y3), (x4,y4)] -> 左上, 右上, 右下, 左下
    """
    if not corners or not isinstance(corners, (list, tuple)) or len(corners) != 4:
        return []

    grid_points = []
    # 生成理想网格的归一化坐标 (0.0 ~ 1.0)
    for i in range(rows):     # 行索引
        for j in range(cols): # 列索引
            # 计算每个格子中心的归一化坐标
            # 格子中心在 (j+0.5)/cols, (i+0.5)/rows
            u = (j + 0.5) / cols
            v = (i + 0.5) / rows
            grid_points.append((u, v))

    # 目标区域的四个角点 (用户传入的屏幕坐标)
    dst_points = corners

    # 透视变换/双线性插值函数
    def perspective_transform(point):
        u, v = point # u是横向比例，v是纵向比例

        x1, y1 = dst_points[0] # 左上
        x2, y2 = dst_points[1] # 右上
        x3, y3 = dst_points[2] # 右下
        x4, y4 = dst_points[3] # 左下

        # 双线性插值公式
        # 上边的点
        top_x = x1 + (x2 - x1) * u
        top_y = y1 + (y2 - y1) * u
        # 下边的点
        bottom_x = x4 + (x3 - x4) * u
        bottom_y = y4 + (y3 - y4) * u

        # 最终点在上下两点连线上，由 v 决定位置
        mapped_x = top_x + (bottom_x - top_x) * v
        mapped_y = top_y + (bottom_y - top_y) * v

        return (int(mapped_x), int(mapped_y))

    # 计算所有中心点的实际屏幕坐标
    centers = [perspective_transform(p) for p in grid_points]
    return centers

# 格心缓存: map_corners 变化频率极低 (尤其 corners_locked 后), 且同一帧内
# FIND_MAP 主流程与 NOMAP 分支的 process_abs_tracking_frame(allow_check_reply=False)
# 会用同一 map_corners 各算一次 192 点双线性。按 4 角点元组值比较命中, 命中率极高。
# centers 返回 (int,int) tuple 列表 (不可变), 调用方只读, 缓存共享安全。
_grid_centers_cache_key = None
_grid_centers_cache_val = None

def get_grid_centers(corners, rows=RawGrid_rows, cols=RawGrid_cols):
    """find_grid_centers 的值缓存包装: corners 不变时直接复用上一次结果。"""
    global _grid_centers_cache_key, _grid_centers_cache_val
    key = None
    if corners and len(corners) == 4:
        key = (tuple(corners[0]), tuple(corners[1]), tuple(corners[2]), tuple(corners[3]))
    if key is not None and key == _grid_centers_cache_key and _grid_centers_cache_val is not None:
        return _grid_centers_cache_val
    val = find_grid_centers(corners, rows, cols)
    if key is not None:
        _grid_centers_cache_key = key
        _grid_centers_cache_val = val
    return val

def clamp01(value):
    if value < 0.0:
        return 0.0
    if value > 1.0:
        return 1.0
    return value

def bilinear_map_point(corners, u, v):
    """
    与 find_grid_centers() 同源的双线性映射。
    给定归一化坐标 (u, v)，返回其在图像中的浮点位置。
    """
    x1, y1 = corners[0] # 左上
    x2, y2 = corners[1] # 右上
    x3, y3 = corners[2] # 右下
    x4, y4 = corners[3] # 左下

    top_x = x1 + (x2 - x1) * u
    top_y = y1 + (y2 - y1) * u
    bottom_x = x4 + (x3 - x4) * u
    bottom_y = y4 + (y3 - y4) * u

    mapped_x = top_x + (bottom_x - top_x) * v
    mapped_y = top_y + (bottom_y - top_y) * v
    return (mapped_x, mapped_y)

def invert_bilinear_uv(corners, px, py, clamp_result=True):
    """
    将图像点反解到 find_grid_centers() 使用的归一化坐标系。
    使用牛顿迭代，失败时返回 None。
    """
    if not corners or len(corners) != 4:
        return None

    bounds = quad_bounds(corners)
    if not bounds:
        return None

    x_min, y_min, w, h = bounds
    if w <= 0 or h <= 0:
        return None

    x1, y1 = corners[0]
    x2, y2 = corners[1]
    x3, y3 = corners[2]
    x4, y4 = corners[3]

    ax = x2 - x1
    ay = y2 - y1
    bx = x4 - x1
    by = y4 - y1
    cx = x1 - x2 + x3 - x4
    cy = y1 - y2 + y3 - y4

    # 用包围盒归一化结果作为初值，足够接近时迭代很快收敛。
    u = (px - x_min) / float(w)
    v = (py - y_min) / float(h)
    if clamp_result:
        u = clamp01(u)
        v = clamp01(v)

    for _ in range(8):
        mapped_x, mapped_y = bilinear_map_point(corners, u, v)
        err_x = mapped_x - px
        err_y = mapped_y - py

        if err_x * err_x + err_y * err_y < 0.25:
            if clamp_result:
                return (clamp01(u), clamp01(v))
            return (u, v)

        dx_du = ax + cx * v
        dy_du = ay + cy * v
        dx_dv = bx + cx * u
        dy_dv = by + cy * u

        det = dx_du * dy_dv - dx_dv * dy_du
        if abs(det) < 1e-6:
            return None

        du = (err_x * dy_dv - err_y * dx_dv) / det
        dv = (dx_du * err_y - dy_du * err_x) / det

        u = u - du
        v = v - dv
        if clamp_result:
            u = clamp01(u)
            v = clamp01(v)

    mapped_x, mapped_y = bilinear_map_point(corners, u, v)
    err_x = mapped_x - px
    err_y = mapped_y - py
    if err_x * err_x + err_y * err_y > 4.0:
        return None
    if clamp_result:
        return (clamp01(u), clamp01(v))
    return (u, v)

def point_to_center_grid_coords(px, py, corners, rows=RawGrid_rows, cols=RawGrid_cols):
    """
    将图像中的小车参考点换算到“格中心坐标系”：
    - row 对应图像 y 方向
    - col 对应图像 x 方向
    - 第 0 行/列中心分别记为 1.0，和 MCU 的 (row + 1)/(col + 1) 语义一致
    """
    uv = invert_bilinear_uv(corners, px, py)
    if uv is None:
        bounds = quad_bounds(corners)
        if not bounds:
            return None
        x_min, y_min, w, h = bounds
        if w <= 0 or h <= 0:
            return None
        u = clamp01((px - x_min) / float(w))
        v = clamp01((py - y_min) / float(h))
    else:
        u, v = uv

    center_row = v * rows + 0.5
    center_col = u * cols + 0.5
    return (center_row, center_col)

def measure_car_global_center(best_blob_cx, best_blob_cy, map_corners):
    center = point_to_center_grid_coords(best_blob_cx, best_blob_cy, map_corners)
    if not center:
        return None
    car_center_row, car_center_col = center
    return (car_center_row, car_center_col)

def measure_pixel_to_abs_center(px, py, map_corners):
    """像素点换算到与 ABS 同一套 1 基浮点格心坐标系。"""
    if CAR_COORDINATE_MODE == "REACHABLE_QUAD" and CAR_REACHABLE_QUAD_VALID:
        return measure_car_center_from_reachable_quad(px, py)
    if map_corners:
        return measure_car_global_center(px, py, map_corners)
    return None

def apply_abs_output_format(row, col):
    """与 ABS 输出同一套偏置 + 小数位, 但不走两帧滑动平均。"""
    return (
        round_coordinate_for_output(row + COORDINATE_OUTPUT_ROW_OFFSET),
        round_coordinate_for_output(col + COORDINATE_OUTPUT_COL_OFFSET)
    )

def measure_car_center_from_reachable_quad(best_blob_cx, best_blob_cy):
    """
    根据所选标定算法，反算小车在完整地图中的连续 ABS 坐标。

    CALIBRATION_MESH 使用外置8点分成10个三角形；旧算法继续使用外部四点。
    返回值保持现有 ABS 的一基格心语义，可继续交给滤波、离散格索引和
    UART 输出逻辑使用。
    """
    if CAR_COORDINATE_TRANSFORM in (
            "CALIBRATION_MESH", "TRIANGLE_AFFINE", "HOMOGRAPHY"):
        if CAR_COORDINATE_TRANSFORM == "CALIBRATION_MESH":
            mapped = map_car_with_calibration_mesh(
                best_blob_cx, best_blob_cy)
        elif CAR_COORDINATE_TRANSFORM == "TRIANGLE_AFFINE":
            mapped = map_car_with_triangle_affine(
                best_blob_cx, best_blob_cy)
        else:
            homography = get_car_reachable_homography()
            mapped = apply_homography(
                homography, best_blob_cx, best_blob_cy)
        if mapped is None:
            return None
        car_center_col, car_center_row = mapped

        # 与双线性分支统一使用“整个可达跨度的比例”作为容差，而不是 0.05 个格子。
        row_min = 2.0
        row_max = RawGrid_rows - 1.0
        col_min = 2.0
        col_max = RawGrid_cols - 1.0
        row_margin = (row_max - row_min) * CAR_REACHABLE_OUTSIDE_MARGIN_RATIO
        col_margin = (col_max - col_min) * CAR_REACHABLE_OUTSIDE_MARGIN_RATIO
        if (car_center_row < row_min - row_margin or
                car_center_row > row_max + row_margin or
                car_center_col < col_min - col_margin or
                car_center_col > col_max + col_margin):
            return None
        # 容差内视为边缘测量抖动，夹回有效坐标，避免产生不必要的 ABS 断流。
        car_center_row = max(row_min, min(row_max, car_center_row))
        car_center_col = max(col_min, min(col_max, car_center_col))
        return (car_center_row, car_center_col)

    # BILINEAR：保留原双线性算法，方便现场对比两种变换结果。
    uv = invert_bilinear_uv(
        CAR_REACHABLE_QUAD, best_blob_cx, best_blob_cy, clamp_result=False)
    if uv is None:
        return None

    u, v = uv
    margin = CAR_REACHABLE_OUTSIDE_MARGIN_RATIO
    if u < -margin or u > 1.0 + margin or v < -margin or v > 1.0 + margin:
        return None
    u = clamp01(u)
    v = clamp01(v)
    car_center_row = 2.0 + v * (RawGrid_rows - 3)
    car_center_col = 2.0 + u * (RawGrid_cols - 3)
    return (car_center_row, car_center_col)

def estimate_global_measurement_confidence(car_blob_rect, map_corners, car_center_row, car_center_col):
    conf = 1.0
    if not car_blob_rect:
        return 0.0
    if not map_corners or len(map_corners) != 4:
        return 0.0
    if car_center_row < 0.5 or car_center_row > RawGrid_rows + 0.5:
        conf *= 0.5
    if car_center_col < 0.5 or car_center_col > RawGrid_cols + 0.5:
        conf *= 0.5
    return conf

def round_coordinate_for_output(value):
    """按 COORDINATE_DECIMAL_PLACES 做非负坐标的传统四舍五入。"""
    scale = 10 ** COORDINATE_DECIMAL_PLACES
    return math.floor(value * scale + 0.5) / float(scale)

def format_coordinate_for_output(value):
    """按 COORDINATE_DECIMAL_PLACES 格式化坐标文本。"""
    format_spec = "%%.%df" % COORDINATE_DECIMAL_PLACES
    return format_spec % value

def maybe_log_abs_measurement(last_abs_log_msg, last_abs_log_tick_ms,
                              car_center_row, car_center_col,
                              car_final_row, car_final_col, abs_conf):
    if not ENABLE_ABS_LOG:
        return last_abs_log_msg, last_abs_log_tick_ms
    abs_log_msg = "row=%s col=%s conf=%.2f car=(%d,%d)" % (
        format_coordinate_for_output(car_center_row),
        format_coordinate_for_output(car_center_col),
        abs_conf, car_final_row, car_final_col
    )
    now_tick_ms = time.ticks_ms()
    if (abs_log_msg != last_abs_log_msg or
            time.ticks_diff(now_tick_ms, last_abs_log_tick_ms) >= 500):
        # 用 print() 直出而非 log_event(), 因 log_event() 被 ENABLE_DEBUG_LOG 二次拦截,
        # 导致 ENABLE_ABS_LOG=True 时 ABS 日志仍被静默吞掉。
        print("[ABS] %s" % abs_log_msg)
        return abs_log_msg, now_tick_ms
    return last_abs_log_msg, last_abs_log_tick_ms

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

def build_abs_output(car_center_row, car_center_col):
    body = "ABS:%s,%s" % (
        format_coordinate_for_output(car_center_row),
        format_coordinate_for_output(car_center_col)
    )
    return "%s;CRC:%02X\n" % (body, calc_crc8(body))

_abs_sd_log_buffer = []
_abs_sd_log_stopped = False
_abs_sd_log_initialized = False

def initialize_abs_sd_log():
    """启动时清空 ABS 日志并重建表头；本次运行后续批量追加。"""
    global _abs_sd_log_buffer, _abs_sd_log_stopped, _abs_sd_log_initialized
    if not ENABLE_ABS_SD_LOG:
        return True
    try:
        with open(ABS_SD_LOG_FILE, "w") as log_file:
            log_file.write("ticks_ms,frame,row,col\n")
        _abs_sd_log_buffer = []
        _abs_sd_log_stopped = False
        _abs_sd_log_initialized = True
        log_event("SDLOG", "ABS log reset at boot: %s" % ABS_SD_LOG_FILE)
        return True
    except Exception as e:
        _abs_sd_log_stopped = True
        log_event("SDLOG", "ABS log reset failed: %s" % str(e))
        return False

def flush_abs_sd_log_buffer():
    """立即写入已缓存的 ABS 记录，保证地图分段表头的前后顺序正确。"""
    global _abs_sd_log_buffer, _abs_sd_log_stopped
    if (not ENABLE_ABS_SD_LOG or _abs_sd_log_stopped or
            not _abs_sd_log_buffer):
        return not _abs_sd_log_stopped

    try:
        file_size = 0
        try:
            file_size = os.stat(ABS_SD_LOG_FILE)[6]
        except Exception:
            file_size = 0

        if ABS_SD_LOG_MAX_BYTES > 0 and file_size >= ABS_SD_LOG_MAX_BYTES:
            _abs_sd_log_buffer = []
            _abs_sd_log_stopped = True
            log_event("SDLOG", "ABS log reached size limit; logging stopped.")
            return False

        with open(ABS_SD_LOG_FILE, "a") as log_file:
            log_file.write("".join(_abs_sd_log_buffer))
        _abs_sd_log_buffer = []
        return True
    except Exception as e:
        # 防止 SD 缺失、写保护或空间不足导致视觉主流程异常和断流。
        _abs_sd_log_buffer = []
        _abs_sd_log_stopped = True
        log_event("SDLOG", "ABS log write failed: %s" % str(e))
        return False

def append_abs_sd_map_header():
    """地图发送后追加新表头，将后续 ABS 坐标划入新的地图段。"""
    global _abs_sd_log_stopped
    if not ENABLE_ABS_SD_LOG or _abs_sd_log_stopped:
        return False
    if not _abs_sd_log_initialized:
        if not initialize_abs_sd_log():
            return False
    if not flush_abs_sd_log_buffer():
        return False
    try:
        with open(ABS_SD_LOG_FILE, "a") as log_file:
            log_file.write("ticks_ms,frame,row,col\n")
        return True
    except Exception as e:
        _abs_sd_log_stopped = True
        log_event("SDLOG", "ABS map header write failed: %s" % str(e))
        return False

def maybe_log_abs_position_to_sd(frame_count, car_center_row, car_center_col):
    """抽样缓存 ABS 坐标并批量写入 SD；任何文件错误都不影响视觉主流程。"""
    global _abs_sd_log_buffer, _abs_sd_log_stopped, _abs_sd_log_initialized
    if (not ENABLE_ABS_SD_LOG or _abs_sd_log_stopped or
            ABS_SD_LOG_EVERY <= 0 or
            frame_count % ABS_SD_LOG_EVERY != 0):
        return

    # 防止函数被单独调用时沿用上一轮运行的旧文件；正常主程序启动时已初始化。
    if not _abs_sd_log_initialized:
        if not initialize_abs_sd_log():
            return

    line = "%d,%d,%s,%s\n" % (
        time.ticks_ms(),
        frame_count,
        format_coordinate_for_output(car_center_row),
        format_coordinate_for_output(car_center_col)
    )
    _abs_sd_log_buffer.append(line)
    if len(_abs_sd_log_buffer) < ABS_SD_LOG_FLUSH_RECORDS:
        return
    flush_abs_sd_log_buffer()

def reset_abs_coordinate_filter():
    global last_abs_raw_row, last_abs_raw_col
    last_abs_raw_row = None
    last_abs_raw_col = None

def filter_abs_coordinates(current_row, current_col):
    """相邻两帧原始坐标取平均；首帧只采样，返回 None。"""
    global last_abs_raw_row, last_abs_raw_col
    if last_abs_raw_row is None or last_abs_raw_col is None:
        last_abs_raw_row = current_row
        last_abs_raw_col = current_col
        return None

    filtered_row = (last_abs_raw_row + current_row) / 2.0
    filtered_col = (last_abs_raw_col + current_col) / 2.0
    last_abs_raw_row = current_row
    last_abs_raw_col = current_col

    filtered_row += COORDINATE_OUTPUT_ROW_OFFSET
    filtered_col += COORDINATE_OUTPUT_COL_OFFSET
    filtered_row = round_coordinate_for_output(filtered_row)
    filtered_col = round_coordinate_for_output(filtered_col)
    return (filtered_row, filtered_col)

def center_coords_to_grid_index(center_row, center_col, rows=RawGrid_rows, cols=RawGrid_cols):
    """
    将连续格心坐标回退为最近的 0-based 离散格坐标。
    TRACKING 下优先保证 ABS 连续输出，CAR 仅作为兼容字段兜底。
    """
    row = int(math.floor(center_row - 0.5))
    col = int(math.floor(center_col - 0.5))
    if row < 0:
        row = 0
    elif row >= rows:
        row = rows - 1
    if col < 0:
        col = 0
    elif col >= cols:
        col = cols - 1
    return row, col

def check_color_in_threshold(l, a, b, threshold):
    """检查 LAB 值是否在阈值范围内"""
    # OpenMV 阈值格式: (L_min, L_max, A_min, A_max, B_min, B_max)
    if not threshold or len(threshold) != 6:
        return False
    l_min, l_max, a_min, a_max, b_min, b_max = threshold

    # 2026-06-02 加注释: 下面的 swap 不要去掉!
    # 现状: YELLOW_THRESHOLD = (65, 100, 127, -50, 38, 127) 的 A 通道写反了
    # (a_min=127, a_max=-50), swap 自动兜成 [-50, 127] 才工作。
    # 其它 threshold 都是 min<max, 不会触发 swap, 行为等价。
    # 如果以后改 YELLOW 阈值, 要么写成 a_min < a_max 顺序, 要么保留这个 swap。
    if l_min > l_max: l_min, l_max = l_max, l_min
    if a_min > a_max: a_min, a_max = a_max, a_min
    if b_min > b_max: b_min, b_max = b_max, b_min

    return (l_min <= l <= l_max) and (a_min <= a <= a_max) and (b_min <= b <= b_max)

def rect_to_corners(rect):
    """将 (x, y, w, h) 转成四角点。"""
    if not rect:
        return None
    x, y, w, h = rect
    return [
        (int(x), int(y)),
        (int(x + w), int(y)),
        (int(x + w), int(y + h)),
        (int(x), int(y + h))
    ]

def clip_quad(corners, img_w, img_h):
    """将四边形角点限制在图像范围内。"""
    if not corners or len(corners) != 4:
        return None
    clipped = []
    for x, y in corners:
        cx = min(max(int(x), 0), img_w - 1)
        cy = min(max(int(y), 0), img_h - 1)
        clipped.append((cx, cy))
    return clipped

def quad_bounds(corners):
    """计算四边形的包围盒 (x, y, w, h)。"""
    if not corners or len(corners) != 4:
        return None
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    x_min = min(xs)
    y_min = min(ys)
    x_max = max(xs)
    y_max = max(ys)
    return (x_min, y_min, x_max - x_min, y_max - y_min)

def quad_ratio(corners):
    """估算四边形的宽高比，用于仲裁。"""
    if not corners or len(corners) != 4:
        return 0
    top_len = math.sqrt((corners[1][0] - corners[0][0]) ** 2 + (corners[1][1] - corners[0][1]) ** 2)
    bottom_len = math.sqrt((corners[2][0] - corners[3][0]) ** 2 + (corners[2][1] - corners[3][1]) ** 2)
    left_len = math.sqrt((corners[3][0] - corners[0][0]) ** 2 + (corners[3][1] - corners[0][1]) ** 2)
    right_len = math.sqrt((corners[2][0] - corners[1][0]) ** 2 + (corners[2][1] - corners[1][1]) ** 2)
    avg_w = (top_len + bottom_len) * 0.5
    avg_h = (left_len + right_len) * 0.5
    if avg_h < 1:
        return 0
    return avg_w / avg_h

def average_quads(quad_a, quad_b):
    """按角点位置对两个四边形做均值融合。"""
    if not quad_a or not quad_b:
        return None
    return [
        ((quad_a[i][0] + quad_b[i][0]) // 2, (quad_a[i][1] + quad_b[i][1]) // 2)
        for i in range(4)
    ]

def draw_quad_outline(img, quad, color, thickness=DRAW_QUAD_OUTLINE_THICKNESS):
    """按顺序连接四边形角点，绘制细线轮廓。"""
    if not quad or len(quad) != 4:
        return
    for i in range(4):
        x1, y1 = quad[i]
        x2, y2 = quad[(i + 1) % 4]
        img.draw_line(int(x1), int(y1), int(x2), int(y2), color=color, thickness=thickness)

def draw_map_debug_overlays(img, gray_quad, inner_quad, blue_outer_quad, final_quad):
    """在本帧所有识别流程结束后，再统一绘制地图调试边框。"""
    if not ENABLE_DEBUG_DRAW:
        return
    if ENABLE_GRAY_QUAD_OUTLINE:
        draw_quad_outline(img, gray_quad, color=GRAY_QUAD_OUTLINE_COLOR, thickness=DRAW_QUAD_OUTLINE_THICKNESS)
    if ENABLE_BLUE_INNER_QUAD_OUTLINE:
        draw_quad_outline(img, inner_quad, color=BLUE_INNER_QUAD_OUTLINE_COLOR, thickness=DRAW_QUAD_OUTLINE_THICKNESS)
    if ENABLE_BLUE_OUTER_QUAD_OUTLINE:
        draw_quad_outline(img, blue_outer_quad, color=BLUE_OUTER_QUAD_OUTLINE_COLOR, thickness=DRAW_QUAD_OUTLINE_THICKNESS)
    draw_quad_outline(img, final_quad, color=(255, 255, 255), thickness=DRAW_QUAD_OUTLINE_THICKNESS)

class VirtualCarBlob:
    """唯一小车候选的轻量包装，兼容 blob 接口。"""
    def __init__(self, cx, cy, x, y, w, h):
        self._cx = cx
        self._cy = cy
        self._x = x
        self._y = y
        self._w = w
        self._h = h
        self.code_value = 8

    def cx(self): return self._cx
    def cy(self): return self._cy
    def x(self): return self._x
    def y(self): return self._y
    def w(self): return self._w
    def h(self): return self._h
    def rect(self): return (self._x, self._y, self._w, self._h)
    def code(self): return 8

def build_virtual_car_blob(blue_blob, green_blob):
    """将一对蓝/绿候选合成为一个小车候选。"""
    car_x = min(blue_blob.x(), green_blob.x())
    car_y = min(blue_blob.y(), green_blob.y())
    car_w = max(blue_blob.x() + blue_blob.w(), green_blob.x() + green_blob.w()) - car_x
    car_h = max(blue_blob.y() + blue_blob.h(), green_blob.y() + green_blob.h()) - car_y

    if CAR_REFERENCE_POINT_MODE == "BBOX_CENTER":
        # 蓝绿标记面积不对称时，颜色中心平均值会偏向某一侧；合并框中心更接近车体几何中心。
        car_cx = car_x + car_w / 2.0
        car_cy = car_y + car_h / 2.0
    else:
        # 兼容旧算法：蓝色和绿色 blob 中心的平均值。
        car_cx = (blue_blob.cx() + green_blob.cx()) / 2.0
        car_cy = (blue_blob.cy() + green_blob.cy()) / 2.0
    return VirtualCarBlob(car_cx, car_cy, car_x, car_y, car_w, car_h)

def find_best_virtual_car_blob(blue_blobs, green_blobs, pairing_mult=CAR_PAIRING_MULT_DEFAULT):
    """
    在所有有效蓝/绿配对中只保留一个最佳小车候选。
    先比较归一化中心距，再用合并面积做平局仲裁。
    pairing_mult: 配对距离乘数，TRACKING 阶段可放宽以增强鲁棒性。
    """
    best_blob = None
    best_score = None

    for bb in blue_blobs:
        for gb in green_blobs:
            dist_sq = (bb.cx() - gb.cx())**2 + (bb.cy() - gb.cy())**2
            limit_dist_sq = (max(bb.w(), bb.h()) * pairing_mult) ** 2
            if dist_sq >= limit_dist_sq:
                continue

            candidate = build_virtual_car_blob(bb, gb)
            combined_area = candidate.w() * candidate.h()
            # 更小的归一化距离更可信；距离近似时优先更完整的目标。
            score = (dist_sq * CAR_PAIRING_SCORE_SCALE) // max(1, limit_dist_sq)

            if (best_blob is None or
                    score < best_score[0] or
                    (score == best_score[0] and combined_area > best_score[1])):
                best_blob = candidate
                best_score = (score, combined_area)

    return best_blob

def detect_car_blob(img, roi, pairing_mult=CAR_PAIRING_MULT_DEFAULT):
    """
    在 roi 内用主阈值(绿/蓝)配对小车; 主阈值配对失败时切到加权备用阈值。
    返回 (best_car_blob, green_blobs, blue_blobs,
          green_used_fallback, blue_used_fallback):
      - best_car_blob: 最佳小车候选 (VirtualCarBlob) 或 None
      - green_blobs / blue_blobs: 最后一次 find_blobs 的色块列表 (供失败诊断复用,
        与原内联逻辑一致: 主配对失败跑加权备用阈值后, 这里返回的是备用结果)
      - green_used_fallback / blue_used_fallback: 对应颜色是否实际执行了备用检测
    """
    green_blobs = img.find_blobs([CAR_THRESHOLD_PART1_GREEN], roi=roi, pixels_threshold=CAR_BLOB_PIXELS_THRESHOLD, area_threshold=CAR_BLOB_AREA_THRESHOLD, merge=False)
    blue_blobs = img.find_blobs([CAR_THRESHOLD_PART2_BLUE], roi=roi, pixels_threshold=CAR_BLOB_PIXELS_THRESHOLD, area_threshold=CAR_BLOB_AREA_THRESHOLD, merge=False)
    green_used_fallback = False
    blue_used_fallback = False

    best_car_blob = find_best_virtual_car_blob(blue_blobs, green_blobs, pairing_mult)
    if (not best_car_blob and
            (ENABLE_CAR_GREEN_FALLBACK or ENABLE_CAR_BLUE_FALLBACK)):
        log_event("WARN", "main car thresholds pair failed, trying weighted fallback")
        if ENABLE_CAR_GREEN_FALLBACK:
            green_blobs = img.find_blobs([CAR_GREEN_WEIGHTED], roi=roi, pixels_threshold=CAR_BLOB_PIXELS_THRESHOLD, area_threshold=CAR_BLOB_AREA_THRESHOLD, merge=False)
            green_used_fallback = True
        if ENABLE_CAR_BLUE_FALLBACK:
            blue_blobs = img.find_blobs([CAR_BLUE_WEIGHTED], roi=roi, pixels_threshold=CAR_BLOB_PIXELS_THRESHOLD, area_threshold=CAR_BLOB_AREA_THRESHOLD, merge=False)
            blue_used_fallback = True
        best_car_blob = find_best_virtual_car_blob(blue_blobs, green_blobs, pairing_mult)
        if best_car_blob:
            log_event("WARN", "weighted fallback succeeded for car detection")
    return (best_car_blob, green_blobs, blue_blobs,
            green_used_fallback, blue_used_fallback)

def build_recheck_window_roi(full_roi, car_px, cell_w, cell_h,
                             window_grids=RECHECK_WINDOW_SIZE_GRID):
    """以小车像素中心裁一块 window_grids x window_grids 的像素 ROI, 夹在地图 ROI 内。"""
    if not full_roi or car_px is None:
        return None
    x_min, y_min, w, h = full_roi
    if w <= 0 or h <= 0 or cell_w <= 0 or cell_h <= 0:
        return None
    win_w = int(window_grids * cell_w)
    win_h = int(window_grids * cell_h)
    if win_w < SLIDING_WINDOW_MIN_SIZE or win_h < SLIDING_WINDOW_MIN_SIZE:
        return None
    cx, cy = car_px
    x_max = x_min + w
    y_max = y_min + h
    win_x = int(cx - win_w // 2)
    win_y = int(cy - win_h // 2)
    win_x = max(int(x_min), min(int(x_max) - win_w, win_x))
    win_y = max(int(y_min), min(int(y_max) - win_h, win_y))
    win_w = min(win_w, int(x_max) - win_x)
    win_h = min(win_h, int(y_max) - win_y)
    if win_w < SLIDING_WINDOW_MIN_SIZE or win_h < SLIDING_WINDOW_MIN_SIZE:
        return None
    return (max(0, win_x), max(0, win_y), win_w, win_h)

def map_recheck_point_to_abs(px, py, map_corners):
    """复检像素点换算到 ABS 坐标系; 失败返回 None。"""
    center = measure_pixel_to_abs_center(px, py, map_corners)
    if center is None:
        return None
    return apply_abs_output_format(center[0], center[1])

def map_recheck_blob_to_abs(blob, map_corners):
    """复检色块中心换算到 ABS 坐标系; 失败返回 None。"""
    if blob is None:
        return None
    return map_recheck_point_to_abs(blob.cx(), blob.cy(), map_corners)

def estimate_recheck_grid_cell_size(map_corners, full_roi):
    """估算完整地图单格像素尺寸，优先使用地图四边形的平均边长。"""
    if map_corners and len(map_corners) == 4:
        top_w = math.sqrt(
            (map_corners[1][0] - map_corners[0][0]) ** 2 +
            (map_corners[1][1] - map_corners[0][1]) ** 2)
        bottom_w = math.sqrt(
            (map_corners[2][0] - map_corners[3][0]) ** 2 +
            (map_corners[2][1] - map_corners[3][1]) ** 2)
        left_h = math.sqrt(
            (map_corners[3][0] - map_corners[0][0]) ** 2 +
            (map_corners[3][1] - map_corners[0][1]) ** 2)
        right_h = math.sqrt(
            (map_corners[2][0] - map_corners[1][0]) ** 2 +
            (map_corners[2][1] - map_corners[1][1]) ** 2)
        cell_w = (top_w + bottom_w) * 0.5 / RawGrid_cols
        cell_h = (left_h + right_h) * 0.5 / RawGrid_rows
        if cell_w > 0 and cell_h > 0:
            return cell_w, cell_h

    if (CAR_COORDINATE_MODE == "REACHABLE_QUAD" and
            CAR_REACHABLE_QUAD_VALID):
        top_w = math.sqrt(
            (CAR_REACHABLE_QUAD[1][0] - CAR_REACHABLE_QUAD[0][0]) ** 2 +
            (CAR_REACHABLE_QUAD[1][1] - CAR_REACHABLE_QUAD[0][1]) ** 2)
        bottom_w = math.sqrt(
            (CAR_REACHABLE_QUAD[2][0] - CAR_REACHABLE_QUAD[3][0]) ** 2 +
            (CAR_REACHABLE_QUAD[2][1] - CAR_REACHABLE_QUAD[3][1]) ** 2)
        left_h = math.sqrt(
            (CAR_REACHABLE_QUAD[3][0] - CAR_REACHABLE_QUAD[0][0]) ** 2 +
            (CAR_REACHABLE_QUAD[3][1] - CAR_REACHABLE_QUAD[0][1]) ** 2)
        right_h = math.sqrt(
            (CAR_REACHABLE_QUAD[2][0] - CAR_REACHABLE_QUAD[1][0]) ** 2 +
            (CAR_REACHABLE_QUAD[2][1] - CAR_REACHABLE_QUAD[1][1]) ** 2)
        reachable_col_spans = RawGrid_cols - 3
        reachable_row_spans = RawGrid_rows - 3
        cell_w = (top_w + bottom_w) * 0.5 / reachable_col_spans
        cell_h = (left_h + right_h) * 0.5 / reachable_row_spans
        if cell_w > 0 and cell_h > 0:
            return cell_w, cell_h

    if not full_roi:
        return None
    _, _, roi_w, roi_h = full_roi
    if roi_w <= 0 or roi_h <= 0:
        return None
    return (roi_w / float(RawGrid_cols),
            roi_h / float(RawGrid_rows))

def map_recheck_abs_to_calibration_pixel(row, col):
    """把可达区域格心坐标正向映射到像素，用于无地图角点时的粘连分割。"""
    if not CAR_REACHABLE_QUAD_VALID:
        return None

    if CAR_COORDINATE_TRANSFORM == "CALIBRATION_MESH":
        best_result = None
        best_outside_penalty = None
        for ia, ib, ic in CAR_CALIBRATION_TRIANGLES:
            point_a = CAR_CALIBRATION_POINTS[ia]
            point_b = CAR_CALIBRATION_POINTS[ib]
            point_c = CAR_CALIBRATION_POINTS[ic]
            weights = triangle_barycentric_weights(
                col, row,
                (point_a[1], point_a[0]),
                (point_b[1], point_b[0]),
                (point_c[1], point_c[0]))
            if weights is None:
                continue

            outside_penalty = 0.0
            for weight in weights:
                if weight < 0.0:
                    outside_penalty += -weight
            pixel_x = (weights[0] * point_a[2] +
                       weights[1] * point_b[2] +
                       weights[2] * point_c[2])
            pixel_y = (weights[0] * point_a[3] +
                       weights[1] * point_b[3] +
                       weights[2] * point_c[3])
            result = (pixel_x, pixel_y)
            if outside_penalty <= 1e-7:
                return result
            if (best_result is None or
                    outside_penalty < best_outside_penalty):
                best_result = result
                best_outside_penalty = outside_penalty
        return best_result

    # 旧四点算法的正向映射；足以为格心颜色复核提供采样位置。
    u = (col - 2.0) / float(RawGrid_cols - 3)
    v = (row - 2.0) / float(RawGrid_rows - 3)
    return bilinear_map_point(CAR_REACHABLE_QUAD, u, v)

def get_recheck_split_grid_centers(map_corners):
    """返回用于粘连分割的格心；无地图角点时使用固定8点标定网格。"""
    if map_corners:
        return get_grid_centers(map_corners)
    if (CAR_COORDINATE_MODE != "REACHABLE_QUAD" or
            not CAR_REACHABLE_QUAD_VALID):
        return []

    centers = []
    for row in range(2, RawGrid_rows):
        for col in range(2, RawGrid_cols):
            pixel = map_recheck_abs_to_calibration_pixel(row, col)
            if pixel is not None:
                centers.append(pixel)
    return centers

def append_recheck_blob_center(elements, kind, blob, map_corners):
    """按原复检行为追加单个 blob 中心，返回是否成功。"""
    mapped = map_recheck_blob_to_abs(blob, map_corners)
    if mapped is None:
        return False
    elements.append((kind, mapped[0], mapped[1]))
    return True

def append_split_recheck_blob(img, elements, kind, blob, target_threshold,
                              map_corners, grid_centers, scan_roi,
                              cell_w, cell_h,
                              emitted_cells):
    """把跨格粘连 blob 按地图格心和中心颜色复核展开为多个元素。"""
    bx, by, bw, bh = blob.rect()
    roi_x, roi_y, roi_w, roi_h = scan_roi
    roi_x2 = roi_x + roi_w
    roi_y2 = roi_y + roi_h
    margin_x = cell_w * RECHECK_SPLIT_BLOB_MARGIN_RATIO
    margin_y = cell_h * RECHECK_SPLIT_BLOB_MARGIN_RATIO
    sample_w = max(2, int(cell_w * RECHECK_SPLIT_SAMPLE_RATIO))
    sample_h = max(2, int(cell_h * RECHECK_SPLIT_SAMPLE_RATIO))
    split_count = 0

    for grid_idx, (cx, cy) in enumerate(grid_centers):
        if not (roi_x <= cx < roi_x2 and roi_y <= cy < roi_y2):
            continue
        if not (bx - margin_x <= cx <= bx + bw + margin_x and
                by - margin_y <= cy <= by + bh + margin_y):
            continue

        sample_x = max(roi_x, min(roi_x2 - sample_w,
                                  int(cx - sample_w // 2)))
        sample_y = max(roi_y, min(roi_y2 - sample_h,
                                  int(cy - sample_h // 2)))
        if sample_w <= 0 or sample_h <= 0:
            continue

        stats = img.get_statistics(
            roi=(sample_x, sample_y, sample_w, sample_h))
        if not check_color_in_threshold(
                stats.l_mode(), stats.a_mode(), stats.b_mode(),
                target_threshold):
            continue

        cell_key = (kind, grid_idx)
        if cell_key in emitted_cells:
            continue
        mapped = map_recheck_point_to_abs(cx, cy, map_corners)
        if mapped is None:
            continue
        elements.append((kind, mapped[0], mapped[1]))
        emitted_cells.add(cell_key)
        split_count += 1

    return split_count

def scan_recheck_window(img, map_corners, car_px, car_abs, full_roi):
    """
    在以小车为中心的 5x5 网格窗口内扫描箱子(黄)和 TNT(红)。
    相邻同色色块粘连成大 blob 时，复用完整地图识别的格心采样思路，
    将其展开为多个 B/T 元素。
    返回 (roi, elements): elements 为 (kind, row, col) 列表, kind 为 C/B/T。
    车坐标直接使用本帧已算出的 ABS, 不再二次反变换。
    """
    if not car_px or not car_abs or not full_roi:
        return None, []
    x_min, y_min, w, h = full_roi
    if w <= 0 or h <= 0:
        return None, []
    cell_w = w / float(RawGrid_cols)
    cell_h = h / float(RawGrid_rows)
    roi = build_recheck_window_roi(full_roi, car_px, cell_w, cell_h)
    if not roi:
        return None, []

    elements = [("C", car_abs[0], car_abs[1])]
    grid_centers = get_recheck_split_grid_centers(map_corners)
    split_cell_size = estimate_recheck_grid_cell_size(
        map_corners, full_roi)
    emitted_cells = set()
    blobs = img.find_blobs([RED_THRESHOLD, YELLOW_THRESHOLD],
                           roi=roi, pixels_threshold=20, area_threshold=20,
                           merge=False)
    for blob in blobs:
        min_p, min_a, max_p, max_a = THRESHOLDS_CONFIG.get(
            blob.code(), (30, 30, 200, 200))
        if (blob.pixels() < min_p or blob.area() < min_a or
                blob.pixels() > max_p or blob.area() > max_a):
            continue
        if blob.code() == 1:
            kind = "T"
            target_threshold = RED_THRESHOLD
        elif blob.code() == 2:
            kind = "B"
            target_threshold = YELLOW_THRESHOLD
        else:
            continue

        if not split_cell_size or not grid_centers:
            append_recheck_blob_center(elements, kind, blob, map_corners)
            continue

        cell_w, cell_h = split_cell_size
        span_cols = max(1, round(blob.w() / cell_w))
        span_rows = max(1, round(blob.h() / cell_h))
        if span_cols == 1 and span_rows == 1:
            append_recheck_blob_center(elements, kind, blob, map_corners)
            continue

        split_count = append_split_recheck_blob(
            img, elements, kind, blob, target_threshold,
            map_corners, grid_centers, roi,
            cell_w, cell_h, emitted_cells)
        if split_count == 0:
            # 光照或格心偏移导致逐格复核全失败时，保留原来的中心结果。
            append_recheck_blob_center(elements, kind, blob, map_corners)
    return roi, elements

def build_recheck_output(elements):
    """RCHK:C:r,c;B:r,c;T:r,c;CRC:XX\\n — CRC 覆盖 RCHK: 主体, 对齐 ABS。"""
    parts = []
    for kind, row, col in elements:
        parts.append("%s:%s,%s" % (
            kind,
            format_coordinate_for_output(row),
            format_coordinate_for_output(col)))
    body = "RCHK:" + ";".join(parts)
    return "%s;CRC:%02X\n" % (body, calc_crc8(body))

def maybe_send_recheck_fps(recheck_fps_state):
    """按复检帧计数发送 RFPS:<fps>, 统计口径 = 实际跑完 scan_recheck_window 的帧。"""
    if not ENABLE_RECHECK_FPS_UART:
        return
    recheck_fps_state["count"] += 1
    now_ms = time.ticks_ms()
    if recheck_fps_state["last_ms"] is None:
        recheck_fps_state["last_ms"] = now_ms
        return
    if recheck_fps_state["count"] < RECHECK_FPS_SEND_EVERY:
        return
    elapsed_ms = time.ticks_diff(now_ms, recheck_fps_state["last_ms"])
    if elapsed_ms > 0:
        uart.write("RFPS:%.1f\n" % (
            recheck_fps_state["count"] * 1000.0 / elapsed_ms))
    recheck_fps_state["count"] = 0
    recheck_fps_state["last_ms"] = now_ms

def print_recheck_elements(elements):
    if not ENABLE_RECHECK_IDE_PRINT:
        return
    if not elements:
        print("[RCHK] empty")
        return
    parts = []
    for kind, row, col in elements:
        parts.append("%s(%s,%s)" % (
            kind,
            format_coordinate_for_output(row),
            format_coordinate_for_output(col)))
    print("[RCHK] %s" % " ".join(parts))

def blob_center_in_roi(blob, roi):
    """判断 blob 中心是否位于给定 ROI 内。"""
    if not blob or not roi:
        return False
    rx, ry, rw, rh = roi
    if rw <= 0 or rh <= 0:
        return False
    return (rx <= blob.cx() < rx + rw) and (ry <= blob.cy() < ry + rh)

def count_blobs_outside_roi(blobs, roi):
    """统计中心点落在 ROI 外的 blob 数量。"""
    if not blobs:
        return 0
    count = 0
    for blob in blobs:
        if not blob_center_in_roi(blob, roi):
            count += 1
    return count

def analyze_car_detection_failure(img, roi, roi_green_blobs, roi_blue_blobs):
    """
    将“本帧没形成小车候选”细分成更明确的 4 类：
    - 没找到绿
    - 没找到蓝
    - 找到了但没配对
    - 找到了但超出 ROI
    """
    roi_green_count = len(roi_green_blobs)
    roi_blue_count = len(roi_blue_blobs)

    if roi_green_count > 0 and roi_blue_count > 0:
        return (CAR_STATUS_NO_PAIR,
                "No car blobs detected [找到但没配对]. "
                "roi_green=%d roi_blue=%d" % (roi_green_count, roi_blue_count))

    full_green_blobs = img.find_blobs([CAR_THRESHOLD_PART1_GREEN], pixels_threshold=CAR_BLOB_PIXELS_THRESHOLD, area_threshold=CAR_BLOB_AREA_THRESHOLD, merge=False)
    full_blue_blobs = img.find_blobs([CAR_THRESHOLD_PART2_BLUE], pixels_threshold=CAR_BLOB_PIXELS_THRESHOLD, area_threshold=CAR_BLOB_AREA_THRESHOLD, merge=False)
    full_green_count = len(full_green_blobs)
    full_blue_count = len(full_blue_blobs)
    outside_green_count = count_blobs_outside_roi(full_green_blobs, roi)
    outside_blue_count = count_blobs_outside_roi(full_blue_blobs, roi)

    if outside_green_count > 0 or outside_blue_count > 0:
        return (CAR_STATUS_OUT_OF_ROI,
                "No car blobs detected [找到了但超出ROI]. "
                "roi=%s roi_green=%d roi_blue=%d full_green=%d full_blue=%d out_green=%d out_blue=%d" % (
                    str(roi), roi_green_count, roi_blue_count,
                    full_green_count, full_blue_count,
                    outside_green_count, outside_blue_count))

    status_flags = 0
    if full_green_count == 0:
        status_flags |= CAR_STATUS_NO_GREEN
    if full_blue_count == 0:
        status_flags |= CAR_STATUS_NO_BLUE
    if roi_green_count == 0 and roi_blue_count == 0:
        return (status_flags,
                "No car blobs detected [没找到绿][没找到蓝]. "
                "roi_green=0 roi_blue=0 full_green=%d full_blue=%d" % (
                    full_green_count, full_blue_count))
    if roi_green_count == 0:
        return (status_flags if status_flags else CAR_STATUS_NO_GREEN,
                "No car blobs detected [没找到绿]. "
                "roi_green=0 roi_blue=%d full_green=%d full_blue=%d" % (
                    roi_blue_count, full_green_count, full_blue_count))
    return (status_flags if status_flags else CAR_STATUS_NO_BLUE,
            "No car blobs detected [没找到蓝]. "
            "roi_green=%d roi_blue=0 full_green=%d full_blue=%d" % (
                roi_green_count, full_green_count, full_blue_count))

def process_abs_tracking_frame(img, map_corners, tracking_pos_history,
                               active_track_target, pending_check_target,
                               last_abs_log_msg, last_abs_log_tick_ms,
                               last_car_status_flags, last_car_status_tick_ms,
                               car_status_diag, abs_diag, frame_capture_ms,
                               allow_check_reply,
                               abs_sent_out=None,
                               break_reason_out=None,
                               car_blob_rect_out=None,
                               car_green_blobs_out=None,
                               car_blue_blobs_out=None,
                               car_green_fallback_out=None,
                               car_blue_fallback_out=None,
                               frame_count=0,
                               car_px_out=None,
                               car_abs_out=None,
                               tracking_roi_out=None):
    """
    复用同一套小车检测 + ABS/VEC 输出逻辑。
    - 正常 TRACKING 模式：allow_check_reply=True
    - FIND_MAP 下的临时发车区定位：allow_check_reply=False
    """
    global last_car_px, last_car_valid  # 函数内对这两个全局变量有读写, 必须声明 global
    if abs_sent_out is not None:
        abs_sent_out[0] = False
    if break_reason_out is not None:
        break_reason_out[0] = -1
    if car_blob_rect_out is not None:
        car_blob_rect_out[0] = None
    if car_green_blobs_out is not None:
        car_green_blobs_out.clear()
    if car_blue_blobs_out is not None:
        car_blue_blobs_out.clear()
    if car_green_fallback_out is not None:
        car_green_fallback_out[0] = False
    if car_blue_fallback_out is not None:
        car_blue_fallback_out[0] = False
    if car_px_out is not None:
        car_px_out[0] = None
    if car_abs_out is not None:
        car_abs_out[0] = None
    if tracking_roi_out is not None:
        tracking_roi_out[0] = None

    use_reachable_quad = (
        CAR_COORDINATE_MODE == "REACHABLE_QUAD" and
        CAR_REACHABLE_QUAD_VALID
    )
    if not map_corners and not use_reachable_quad:
        reset_abs_coordinate_filter()
        log_event("WARN", "Map corners missing.")
        push_abs_diag(ABS_DIAG_MAP_MISSING, abs_diag)
        # 2026-06-02 补: 失败路径也发 CSTAT, 让 MCU 知道"OpenART 在工作但无 ABS"。
        # 用 OUT_OF_ROI 表达"地图都没,自然不在 ROI"。period_ms=100 避免默认 500ms
        # 的沉默窗口, 让断流期 MCU 仍能持续看到状态。
        last_car_status_flags, last_car_status_tick_ms = report_abs_failure(
            car_status_diag, last_car_status_flags, last_car_status_tick_ms,
            break_reason_out, ABSBREAK_MAP_MISSING)
        return (tracking_pos_history, pending_check_target,
                last_abs_log_msg, last_abs_log_tick_ms,
                last_car_status_flags, last_car_status_tick_ms)

    roi = get_car_tracking_roi(img, map_corners)
    if not roi:
        reset_abs_coordinate_filter()
        log_event("WARN", "Invalid car tracking ROI or calibration points.")
        push_abs_diag(ABS_DIAG_DIM_INVALID, abs_diag)
        # 2026-06-02 补: 失败路径也发 CSTAT, period_ms=100 (同 map_corners missing 注释)。
        last_car_status_flags, last_car_status_tick_ms = report_abs_failure(
            car_status_diag, last_car_status_flags, last_car_status_tick_ms,
            break_reason_out, ABSBREAK_DIM_INVALID)
        return (tracking_pos_history, pending_check_target,
                last_abs_log_msg, last_abs_log_tick_ms,
                last_car_status_flags, last_car_status_tick_ms)

    x_min, y_min, w, h = roi
    x_max = x_min + w
    y_max = y_min + h
    if tracking_roi_out is not None:
        tracking_roi_out[0] = roi

    # 滑动窗口 ROI: TRACKING 下用上一帧小车像素位置算局部窗口, 缩小 find_blobs 扫描区。
    # 仅 allow_check_reply=True (TRACKING) 启用; FIND_MAP (allow_check_reply=False) 用全图 roi。
    # 命中失败时回退全图重扫, 保证丢车诊断语义不变。
    search_roi = roi
    used_sliding_window = False
    if (allow_check_reply and ENABLE_SLIDING_WINDOW
            and last_car_valid and last_car_px is not None):
        est_cell_w = w / RawGrid_cols
        est_cell_h = h / RawGrid_rows
        win_w = int(WINDOW_SIZE_GRID * est_cell_w)
        win_h = int(WINDOW_SIZE_GRID * est_cell_h)
        cx, cy = last_car_px
        win_x = int(cx - win_w // 2)
        win_y = int(cy - win_h // 2)
        # 限制窗口不超出地图边界
        win_x = max(int(x_min), min(int(x_max) - win_w, win_x))
        win_y = max(int(y_min), min(int(y_max) - win_h, win_y))
        win_w = min(win_w, int(x_max) - win_x)
        win_h = min(win_h, int(y_max) - win_y)
        if win_w > SLIDING_WINDOW_MIN_SIZE and win_h > SLIDING_WINDOW_MIN_SIZE:
            search_roi = (max(0, win_x), max(0, win_y), win_w, win_h)
            used_sliding_window = True

    detected_blobs = []
    pairing_mult = CAR_PAIRING_MULT_TRACKING if allow_check_reply else CAR_PAIRING_MULT_FINDMAP
    best_car_blob, green_blobs, blue_blobs, \
    green_used_fallback, blue_used_fallback = detect_car_blob(
        img, search_roi, pairing_mult)

    # 滑动窗口未命中 → 回退全图重扫一次 (保证不因窗口跟丢车; 诊断用全图 blobs)
    if not best_car_blob and used_sliding_window:
        log_event("WARN", "sliding window miss, retry full roi")
        best_car_blob, green_blobs, blue_blobs, \
        green_used_fallback, blue_used_fallback = detect_car_blob(
            img, roi, pairing_mult)

    # 将最终使用的蓝/绿色块列表写入出参 (供外部绘制双色原始色块)
    if car_green_blobs_out is not None:
        car_green_blobs_out.extend(green_blobs)
    if car_blue_blobs_out is not None:
        car_blue_blobs_out.extend(blue_blobs)
    if car_green_fallback_out is not None:
        car_green_fallback_out[0] = green_used_fallback
    if car_blue_fallback_out is not None:
        car_blue_fallback_out[0] = blue_used_fallback

    if best_car_blob:
        detected_blobs.append(best_car_blob)
        # Bug1 修复: 所有成功路径 (主阈值 + 加权备用阈值 + 回退全图) 都更新上一帧位置,
        # 让滑动窗口能跟上小车移动。仅 TRACKING 维护 (FIND_MAP 车静态, 不维护)。
        if allow_check_reply:
            last_car_px = (best_car_blob.cx(), best_car_blob.cy())
            last_car_valid = True
    elif allow_check_reply:
        # TRACKING 下连续丢车 → 清空上一帧位置, 下一帧直接全图搜索重新锁定
        last_car_valid = False

    if not detected_blobs:
        reset_abs_coordinate_filter()
        car_status_flags, car_status_msg = analyze_car_detection_failure(img, roi, green_blobs, blue_blobs)
        last_car_status_flags, last_car_status_tick_ms = report_abs_failure(
            car_status_diag, last_car_status_flags, last_car_status_tick_ms,
            break_reason_out, ABSBREAK_CAR_NOT_FOUND,
            status_flags=car_status_flags, period_ms=500)
        if ENABLE_DEBUG_DIAG:
            log_event("WARN", car_status_msg)
        tracking_pos_history = []
        return (tracking_pos_history, pending_check_target,
                last_abs_log_msg, last_abs_log_tick_ms,
                last_car_status_flags, last_car_status_tick_ms)

    best_blob = detected_blobs[0]
    best_blob_cx = best_blob.cx()
    best_blob_cy = best_blob.cy()
    best_blob_rect = best_blob.rect()
    if ENABLE_CAR_CENTER_PRINT:
        print("[CAR_CENTER] cx=%.2f, cy=%.2f" % (best_blob_cx, best_blob_cy))
    if car_blob_rect_out is not None:
        car_blob_rect_out[0] = best_blob_rect

    # 坐标算法仅由 CAR_COORDINATE_MODE 决定，与脚本是否命名为 main.py 无关。
    if CAR_COORDINATE_MODE == "REACHABLE_QUAD" and CAR_REACHABLE_QUAD_VALID:
        measured_center = measure_car_center_from_reachable_quad(
            best_blob_cx, best_blob_cy)
    else:
        measured_center = measure_car_global_center(
            best_blob_cx, best_blob_cy, map_corners)
    if not measured_center:
        reset_abs_coordinate_filter()
        push_abs_diag(ABS_DIAG_UV_FAIL, abs_diag)
        # 2026-06-02 补: 失败路径也发 CSTAT, period_ms=100。
        last_car_status_flags, last_car_status_tick_ms = report_abs_failure(
            car_status_diag, last_car_status_flags, last_car_status_tick_ms,
            break_reason_out, ABSBREAK_UV_FAIL)
        tracking_pos_history = []
        return (tracking_pos_history, pending_check_target,
                last_abs_log_msg, last_abs_log_tick_ms,
                last_car_status_flags, last_car_status_tick_ms)

    car_center_row, car_center_col = measured_center

    if allow_check_reply:
        car_final_row, car_final_col = center_coords_to_grid_index(
            car_center_row, car_center_col)
    else:
        centers = get_grid_centers(map_corners)
        if not centers:
            reset_abs_coordinate_filter()
            log_event("WARN", "Grid centers calculation failed.")
            push_abs_diag(ABS_DIAG_CENTERS_FAIL, abs_diag)
            # 2026-06-02 补: 失败路径也发 CSTAT, period_ms=100。
            last_car_status_flags, last_car_status_tick_ms = report_abs_failure(
                car_status_diag, last_car_status_flags, last_car_status_tick_ms,
                break_reason_out, ABSBREAK_CENTERS_FAIL)
            return (tracking_pos_history, pending_check_target,
                    last_abs_log_msg, last_abs_log_tick_ms,
                    last_car_status_flags, last_car_status_tick_ms)

        est_cell_w = w / RawGrid_cols
        est_cell_h = h / RawGrid_rows
        car_final_row = -1
        car_final_col = -1
        min_dist_sq = float('inf')

        last_stable_idx = -1
        if len(tracking_pos_history) > 0:
            last_r, last_c = tracking_pos_history[-1]
            last_stable_idx = last_r * RawGrid_cols + last_c

        for idx, (cx, cy) in enumerate(centers):
            dist_sq = (best_blob_cx - cx)**2 + (best_blob_cy - cy)**2
            if idx == last_stable_idx:
                dist_sq = dist_sq * CAR_STABLE_BIAS_RATIO

            limit_dist_sq = (est_cell_w * CAR_GRID_MATCH_RADIUS)**2 + (est_cell_h * CAR_GRID_MATCH_RADIUS)**2
            if dist_sq < limit_dist_sq and dist_sq < min_dist_sq:
                min_dist_sq = dist_sq
                car_final_row = idx // RawGrid_cols
                car_final_col = idx % RawGrid_cols

        if car_final_row < 0 or car_final_col < 0:
            reset_abs_coordinate_filter()
            last_car_status_flags, last_car_status_tick_ms = report_abs_failure(
                car_status_diag, last_car_status_flags, last_car_status_tick_ms,
                break_reason_out, ABSBREAK_OUT_OF_ROI, period_ms=500)
            tracking_pos_history = []
            return (tracking_pos_history, pending_check_target,
                    last_abs_log_msg, last_abs_log_tick_ms,
                    last_car_status_flags, last_car_status_tick_ms)

    update_car_status_diag(car_status_diag, CAR_STATUS_FOUND)
    last_car_status_flags, last_car_status_tick_ms = maybe_send_car_status(
        last_car_status_flags, last_car_status_tick_ms, CAR_STATUS_FOUND, car_status_diag)

    confidence_corners = (
        CAR_REACHABLE_QUAD if use_reachable_quad else map_corners
    )
    abs_conf = estimate_global_measurement_confidence(
        best_blob_rect, confidence_corners, car_center_row, car_center_col)
    target_tag_row = -1
    target_tag_col = -1
    if active_track_target is not None:
        target_row, target_col = active_track_target
        target_tag_row = target_row
        target_tag_col = target_col
    elif pending_check_target is not None:
        target_row, target_col = pending_check_target
        target_tag_row = target_row
        target_tag_col = target_col
    else:
        target_row, target_col = car_final_row, car_final_col

    target_center_row = target_row + 1.0
    target_center_col = target_col + 1.0
    err_row = target_center_row - car_center_row
    err_col = target_center_col - car_center_col

    frame_dt_raw_ms = time.ticks_diff(time.ticks_ms(), frame_capture_ms)
    if frame_dt_raw_ms < 0:
        frame_dt_raw_ms = 0

    filtered_center = filter_abs_coordinates(car_center_row, car_center_col)
    uart_output_str = ""
    if filtered_center is not None:
        output_row, output_col = filtered_center
        if ENABLE_ABS_LOG and abs_conf > 0.0:
            last_abs_log_msg, last_abs_log_tick_ms = maybe_log_abs_measurement(
                last_abs_log_msg, last_abs_log_tick_ms,
                output_row, output_col,
                car_final_row, car_final_col, abs_conf)

    if ENABLE_ABS_MEASUREMENT and filtered_center is not None:
        uart_output_str = build_abs_output(output_row, output_col)
        if car_px_out is not None:
            car_px_out[0] = (best_blob_cx, best_blob_cy)
        if car_abs_out is not None:
            car_abs_out[0] = (output_row, output_col)
        if abs_conf >= ABS_MEASUREMENT_MIN_CONFIDENCE:
            push_abs_diag(ABS_DIAG_NONE, abs_diag)
        else:
            push_abs_diag(ABS_DIAG_CONF_LOW, abs_diag)
    else:
        push_abs_diag(ABS_DIAG_NONE, abs_diag)
    if uart_output_str:
        uart.write(uart_output_str)
        if not ABS_SD_LOG_TRACKING_ONLY or allow_check_reply:
            maybe_log_abs_position_to_sd(frame_count, output_row, output_col)
        # print(uart_output_str)
        if abs_sent_out is not None:
            abs_sent_out[0] = True

    current_pos = (car_final_row, car_final_col)
    if len(tracking_pos_history) > 0 and tracking_pos_history[-1] == current_pos:
        tracking_pos_history.append(current_pos)
        if len(tracking_pos_history) > 10:
            tracking_pos_history = tracking_pos_history[-10:]
    else:
        tracking_pos_history = [current_pos]

    if allow_check_reply and len(tracking_pos_history) >= 3 and pending_check_target is not None:
        expected_r, expected_c = pending_check_target
        if car_final_row == expected_r and car_final_col == expected_c:
            uart.write("$MATCH$\n")
            log_event("CHECK", "Position MATCH: (%d,%d)" % (expected_r, expected_c))
        else:
            uart.write("$MISMATCH$%d,%d\n" % (car_final_row, car_final_col))
            log_event("CHECK", "Position MISMATCH: expected(%d,%d) stable(%d,%d)" %
                      (expected_r, expected_c, car_final_row, car_final_col))
        pending_check_target = None

    return (tracking_pos_history, pending_check_target,
            last_abs_log_msg, last_abs_log_tick_ms,
            last_car_status_flags, last_car_status_tick_ms)

def read_binary_pixel(bin_img, x, y):
    """兼容二值图/灰度图的像素读取。"""
    try:
        value = bin_img.get_pixel(x, y)
        if isinstance(value, tuple):
            return value[0]
        return value
    except:
        return 0

def scan_binary_corner(bin_img, rect, corner_name):
    """
    从候选区域的某个角向内部按对角线扫描，找到该方向上最先命中的前景边界。
    这样得到的是实际轮廓角，而不是外接矩形角。
    """
    if not rect:
        return None

    x, y, w, h = rect
    if w <= 1 or h <= 1:
        return None

    max_d = (w - 1) + (h - 1)
    for d in range(max_d + 1):
        hits_x = 0
        hits_y = 0
        hit_count = 0

        start_ix = max(0, d - (h - 1))
        end_ix = min(w - 1, d)

        for ix in range(start_ix, end_ix + 1):
            iy = d - ix

            if corner_name == "tl":
                px = x + ix
                py = y + iy
            elif corner_name == "tr":
                px = x + (w - 1 - ix)
                py = y + iy
            elif corner_name == "br":
                px = x + (w - 1 - ix)
                py = y + (h - 1 - iy)
            else:  # "bl"
                px = x + ix
                py = y + (h - 1 - iy)

            if read_binary_pixel(bin_img, px, py):
                hits_x += px
                hits_y += py
                hit_count += 1

        if hit_count > 0:
            return (hits_x // hit_count, hits_y // hit_count)

    return None

def extract_quad_from_binary(bin_img, rect):
    """从二值图候选区域提取真实四边形角点，失败时回退为矩形角点。"""
    if not rect:
        return None

    fallback = rect_to_corners(rect)
    tl = scan_binary_corner(bin_img, rect, "tl")
    tr = scan_binary_corner(bin_img, rect, "tr")
    br = scan_binary_corner(bin_img, rect, "br")
    bl = scan_binary_corner(bin_img, rect, "bl")

    if tl and tr and br and bl:
        return [tl, tr, br, bl]
    return fallback

def expand_inner_quad_to_outer(inner_quad, cols_inner, rows_inner, img_w, img_h):
    """
    将内部蓝色地面的四边形外推一圈墙体，恢复成完整地图外框。
    内部区域对应 14x10，外框对应 16x12。
    """
    if not inner_quad or len(inner_quad) != 4 or cols_inner <= 0 or rows_inner <= 0:
        return None

    tl, tr, br, bl = inner_quad

    top_step = ((tr[0] - tl[0]) / cols_inner, (tr[1] - tl[1]) / cols_inner)
    bottom_step = ((br[0] - bl[0]) / cols_inner, (br[1] - bl[1]) / cols_inner)
    left_step = ((bl[0] - tl[0]) / rows_inner, (bl[1] - tl[1]) / rows_inner)
    right_step = ((br[0] - tr[0]) / rows_inner, (br[1] - tr[1]) / rows_inner)

    outer_quad = [
        (tl[0] - top_step[0] - left_step[0], tl[1] - top_step[1] - left_step[1]),
        (tr[0] + top_step[0] - right_step[0], tr[1] + top_step[1] - right_step[1]),
        (br[0] + bottom_step[0] + right_step[0], br[1] + bottom_step[1] + right_step[1]),
        (bl[0] - bottom_step[0] + left_step[0], bl[1] - bottom_step[1] + left_step[1])
    ]
    return clip_quad(outer_quad, img_w, img_h)

def classify_border_wall_vote(img, center, cell_w, cell_h):
    """
    对边框格做多点表决。
    只有当大多数采样点明显不是蓝地面时，才把该格视为墙体。
    """
    cx, cy = center
    step_x = max(BORDER_VOTE_MIN_PX, int(cell_w * BORDER_VOTE_STEP_RATIO))
    step_y = max(BORDER_VOTE_MIN_PX, int(cell_h * BORDER_VOTE_STEP_RATIO))
    roi_w = max(BORDER_VOTE_MIN_PX, int(cell_w * BORDER_VOTE_ROI_RATIO))
    roi_h = max(BORDER_VOTE_MIN_PX, int(cell_h * BORDER_VOTE_ROI_RATIO))

    ground_votes = 0
    wall_votes = 0
    sample_count = 0

    for oy in (-1, 0, 1):
        for ox in (-1, 0, 1):
            sx = int(cx + ox * step_x)
            sy = int(cy + oy * step_y)
            roi_x = max(0, min(img.width() - roi_w, sx - roi_w // 2))
            roi_y = max(0, min(img.height() - roi_h, sy - roi_h // 2))

            stats = img.get_statistics(roi=(roi_x, roi_y, roi_w, roi_h))
            l_val = stats.l_mode()
            a_val = stats.a_mode()
            b_val = stats.b_mode()

            if check_color_in_threshold(l_val, a_val, b_val, ground_threshold):
                ground_votes += 1
            else:
                wall_votes += 1
            sample_count += 1

    return wall_votes, ground_votes, sample_count

def get_center_sample_roi(img, center, cell_w, cell_h, scale=CENTER_SAMPLE_SCALE):
    """复用普通格子的中心采样 ROI 规则。"""
    cx, cy = center
    roi_w = max(CENTER_SAMPLE_MIN_PX, int(cell_w * scale))
    roi_h = max(CENTER_SAMPLE_MIN_PX, int(cell_h * scale))
    roi_x = max(0, int(cx - roi_w // 2))
    roi_y = max(0, int(cy - roi_h // 2))
    roi_w = min(img.width() - roi_x, roi_w)
    roi_h = min(img.height() - roi_y, roi_h)
    return (roi_x, roi_y, roi_w, roi_h)

def expand_rect(rect, pad_x, pad_y, img_w, img_h):
    if not rect:
        return None
    x, y, w, h = rect
    ex = max(0, int(x - pad_x))
    ey = max(0, int(y - pad_y))
    ex2 = min(img_w, int(x + w + pad_x))
    ey2 = min(img_h, int(y + h + pad_y))
    return (ex, ey, max(0, ex2 - ex), max(0, ey2 - ey))

def rect_intersection_area(rect_a, rect_b):
    if not rect_a or not rect_b:
        return 0
    ax1, ay1, aw, ah = rect_a
    bx1, by1, bw, bh = rect_b
    ax2, ay2 = ax1 + aw, ay1 + ah
    bx2, by2 = bx1 + bw, by1 + bh
    ix1 = max(ax1, bx1)
    iy1 = max(ay1, by1)
    ix2 = min(ax2, bx2)
    iy2 = min(ay2, by2)
    if ix2 <= ix1 or iy2 <= iy1:
        return 0
    return (ix2 - ix1) * (iy2 - iy1)

def diagnose_car_neighbor_cell(img, center, cell_w, cell_h, cell_char, direction_name,
                               car_cell_center, car_blob_rect, car_blob_center):
    """
    复用普通格子的中心采样规则，给 @ 周围 3x3 受车影响区提供解释性诊断。
    """
    roi = get_center_sample_roi(img, center, cell_w, cell_h, scale=CENTER_SAMPLE_SCALE)
    roi_x, roi_y, roi_w, roi_h = roi

    stats = img.get_statistics(roi=roi)
    l_val = stats.l_mode()
    a_val = stats.a_mode()
    b_val = stats.b_mode()
    is_ground = check_color_in_threshold(l_val, a_val, b_val, ground_threshold)

    overlap_area = rect_intersection_area(roi, car_blob_rect)
    expand_pad_x = max(CENTER_SAMPLE_MIN_PX, int(cell_w * CAR_DIAG_EXPAND_RATIO))
    expand_pad_y = max(CENTER_SAMPLE_MIN_PX, int(cell_h * CAR_DIAG_EXPAND_RATIO))
    expanded_car_rect = expand_rect(car_blob_rect, expand_pad_x, expand_pad_y, img.width(), img.height())
    near_overlap_area = rect_intersection_area(roi, expanded_car_rect)

    offset_x = 0.0
    offset_y = 0.0
    direction_bias = False
    if car_blob_center and car_cell_center:
        offset_x = (car_blob_center[0] - car_cell_center[0]) / max(1.0, cell_w)
        offset_y = (car_blob_center[1] - car_cell_center[1]) / max(1.0, cell_h)
        if direction_name == "RIGHT" and offset_x > CAR_DIAG_OFFSET_RATIO:
            direction_bias = True
        elif direction_name == "LEFT" and offset_x < -CAR_DIAG_OFFSET_RATIO:
            direction_bias = True
        elif direction_name == "DOWN" and offset_y > CAR_DIAG_OFFSET_RATIO:
            direction_bias = True
        elif direction_name == "UP" and offset_y < -CAR_DIAG_OFFSET_RATIO:
            direction_bias = True

    if cell_char == '#':
        if overlap_area > 0:
            reason = "更像车体遮挡"
        elif near_overlap_area > 0 and direction_bias:
            reason = "更像车体边缘+网格中心偏移"
        elif near_overlap_area > 0:
            reason = "更像车体边缘或阴影"
        elif direction_bias:
            reason = "更像网格中心偏移"
        else:
            reason = "更像阴影/非蓝背景"
    elif cell_char == '-':
        if overlap_area > 0 or near_overlap_area > 0:
            reason = "虽靠近车体但中心采样仍判蓝地面"
        else:
            reason = "中心采样命中蓝地面"
    else:
        reason = "该格已被高优先级目标占据"

    return {
        "roi": roi,
        "lab": (l_val, a_val, b_val),
        "is_ground": is_ground,
        "overlap_area": overlap_area,
        "near_overlap_area": near_overlap_area,
        "offset_x": offset_x,
        "offset_y": offset_y,
        "direction_bias": direction_bias,
        "reason": reason
    }

def should_rescue_car_influence_cell(info, is_border, zone_type):
    """
    统一版：保护 @ 周围 3x3 受车影响区。
    十字方向较强保护，对角方向更严格，边框格保持保守。
    """
    if is_border:
        return False
    if not info:
        return False

    if zone_type == "cross":
        if info["overlap_area"] > 0:
            return True
        if info["near_overlap_area"] > 0 and info["direction_bias"]:
            return True
        if info["is_ground"]:
            return True
        return False

    if zone_type == "diag":
        # 对角格不直接沿用方向偏置，要求更强的“靠近车体”证据。
        if info["overlap_area"] > 0 and info["near_overlap_area"] > 0:
            return True
        if info["is_ground"] and info["near_overlap_area"] > 0:
            return True
        return False

    return False

def find_map_corners(img):
    """
    寻找地图的最大边框，并返回四个角点坐标
    综合使用“灰度边框检测”和“蓝色地面内推”，互相校验并取可信结果。
    返回: (corners, debug_info)
    corners: [(x1,y1), (x2,y2), (x3,y3), (x4,y4)] (左上, 右上, 右下, 左下)
    """
    gray_rect = None
    gray_quad = None
    blue_rect = None
    blue_quad = None
    blue_inner_quad = None
    decision_source = "none"

    # ==========================================================
    # 方案 1：灰度边框检测 (作为基准和干扰过滤器)
    # ==========================================================
    img_gray = img.copy()
    img_gray = img_gray.to_grayscale(True)
    THRESHOLD = [GRAY_BIN_THRESHOLD]
    img_gray.binary(THRESHOLD)
    img_gray.close(GRAY_CLOSE_RADIUS)
    #img_gray.erode(1)
    gray_blobs = img_gray.find_blobs([(255, 255)], pixels_threshold=GRAY_BLOB_PIXELS_THRESHOLD, area_threshold=GRAY_BLOB_AREA_THRESHOLD, merge=True)
    if gray_blobs:
        max_gray_blob = max(gray_blobs, key=lambda b: b.rect()[2] * b.rect()[3])
        gray_rect = max_gray_blob.rect()
        gray_quad = clip_quad(extract_quad_from_binary(img_gray, gray_rect), img.width(), img.height())

    # ==========================================================
    # 方案 2：蓝色地面内推法 (鲁棒性高，并基于“灰墙包裹”进行严苛过滤)
    # ==========================================================
    blue_blobs = img.find_blobs([ground_threshold], pixels_threshold=BLUE_BLOB_PIXELS_THRESHOLD, area_threshold=BLUE_BLOB_AREA_THRESHOLD, merge=True)
    if blue_blobs and BLUE_SCHEME_SIMPLE_MAX_RECT:
        # 简化版: 最大蓝色 blob 外接矩形 → 外推一圈作边框
        # 跳过过滤(长宽比/灰墙包裹)和真实轮廓提取(extract_quad_from_binary)
        max_blob = max(blue_blobs, key=lambda b: b.rect()[2] * b.rect()[3])
        bx, by, bw, bh = max_blob.rect()
        cols_inner = RawGrid_cols - 2
        rows_inner = RawGrid_rows - 2
        inner_w = bw
        inner_h = bh
        if inner_w > BLUE_INNER_MIN_SIZE and inner_h > BLUE_INNER_MIN_SIZE:
            cell_w = inner_w / cols_inner
            cell_h = inner_h / rows_inner
            blue_rect = (int(bx - cell_w), int(by - cell_h),
                         int(inner_w + 2 * cell_w), int(inner_h + 2 * cell_h))
            blue_inner_quad = [(bx, by), (bx + bw, by), (bx + bw, by + bh), (bx, by + bh)]
            blue_quad = expand_inner_quad_to_outer(
                blue_inner_quad, cols_inner, rows_inner, img.width(), img.height())

    if blue_blobs and blue_quad is None:
        valid_blue_blobs = []

        for b in blue_blobs:
            bx, by, bw, bh = b.rect()

            # 条件 A：长宽比必须接近内部地图理论比例 (14:10 = 1.4)
            # 允许一定误差，避免把漏斗（倒三角）或者长条干扰算进来
            ratio = bw / bh if bh > 0 else 0
            if ratio < BLUE_INNER_RATIO_MIN or ratio > BLUE_INNER_RATIO_MAX:
                continue

            # 条件 B：”灰墙包裹校验”
            # 既然它是地图的蓝色地面，它的外围（上下左右边缘之外）必定存在灰墙
            # 向外探测一圈 (BLUE_WALL_PROBE_PAD 像素)，检查外围的亮度分布是否符合灰墙特征
            pad = BLUE_WALL_PROBE_PAD

            # 构造四个方向的外围探测 ROI
            top_roi = (max(0, bx), max(0, by - pad), min(img.width()-bx, bw), pad)
            bottom_roi = (max(0, bx), min(img.height()-pad, by + bh), min(img.width()-bx, bw), pad)
            left_roi = (max(0, bx - pad), max(0, by), pad, min(img.height()-by, bh))
            right_roi = (min(img.width()-pad, bx + bw), max(0, by), pad, min(img.height()-by, bh))

            valid_edges = 0

            # 辅助函数: ROI 平均亮度达 BLUE_WALL_LUMA_THRESHOLD 即视为灰墙
            def check_wall_in_roi(roi):
                stats = img.get_statistics(roi=roi)
                # l_mean() 为该边缘 ROI 平均亮度; 灰墙应明显大于背景/暗色漏斗
                return stats.l_mean() > BLUE_WALL_LUMA_THRESHOLD

            if check_wall_in_roi(top_roi): valid_edges += 1
            if check_wall_in_roi(bottom_roi): valid_edges += 1
            if check_wall_in_roi(left_roi): valid_edges += 1
            if check_wall_in_roi(right_roi): valid_edges += 1

            # 只要有至少 BLUE_WALL_WRAP_MIN_EDGES 个方向被灰墙包裹，就认为是真正的地图中心地面
            if valid_edges >= BLUE_WALL_WRAP_MIN_EDGES:
                valid_blue_blobs.append(b)

        # 如果没有找到完美包裹的，且存在灰度大框，使用大框进行后备过滤
        if not valid_blue_blobs and gray_rect:
            gx, gy, gw, gh = gray_rect
            for b in blue_blobs:
                if gx <= b.cx() <= gx + gw and gy <= b.cy() <= gy + gh:
                    valid_blue_blobs.append(b)

        # 兜底：如果还是没有，只能取最大的（风险最高，但必须有个结果）
        if not valid_blue_blobs and blue_blobs:
             valid_blue_blobs.append(max(blue_blobs, key=lambda b: b.pixels()))

        if valid_blue_blobs:
            # 获取所有有效蓝色区域的最大外接矩形
            x_min = min([b.x() for b in valid_blue_blobs])
            y_min = min([b.y() for b in valid_blue_blobs])
            x_max = max([b.x() + b.w() for b in valid_blue_blobs])
            y_max = max([b.y() + b.h() for b in valid_blue_blobs])

            inner_w = x_max - x_min
            inner_h = y_max - y_min

            cols_inner = RawGrid_cols - 2
            rows_inner = RawGrid_rows - 2

            if inner_w > BLUE_INNER_MIN_SIZE and inner_h > BLUE_INNER_MIN_SIZE:
                cell_w = inner_w / cols_inner
                cell_h = inner_h / rows_inner

                out_x = int(x_min - cell_w)
                out_y = int(y_min - cell_h)
                out_w = int(inner_w + 2 * cell_w)
                out_h = int(inner_h + 2 * cell_h)

                blue_rect = (out_x, out_y, out_w, out_h)

                img_blue = img.copy()
                img_blue.binary([ground_threshold])
                img_blue.close(BLUE_BIN_CLOSE_RADIUS)
                inner_rect = (x_min, y_min, inner_w, inner_h)
                inner_quad = extract_quad_from_binary(img_blue, inner_rect)
                blue_inner_quad = clip_quad(inner_quad, img.width(), img.height())
                blue_quad = expand_inner_quad_to_outer(
                    blue_inner_quad,
                    cols_inner,
                    rows_inner,
                    img.width(),
                    img.height()
                )

    # ==========================================================
    # 方案仲裁与融合
    # ==========================================================
    final_quad = None
    final_rect = None
    TARGET_RATIO = RawGrid_cols / RawGrid_rows  # 16/12 = 1.333

    # 真实四边形优先，缺失时退回原矩形四角。
    if not gray_quad and gray_rect:
        gray_quad = rect_to_corners(gray_rect)
    if not blue_quad and blue_rect:
        blue_quad = rect_to_corners(blue_rect)

    if MAP_CORNER_SCHEME == "gray":
        # 强制灰度方案; 缺失时退回蓝色
        if gray_quad:
            final_quad = gray_quad
            decision_source = "gray_quad_forced"
        elif blue_quad:
            final_quad = blue_quad
            decision_source = "blue_quad(gray_fallback)"
    elif MAP_CORNER_SCHEME == "blue":
        # 强制蓝色内推方案; 缺失时退回灰度
        if blue_quad:
            final_quad = blue_quad
            decision_source = "blue_quad_forced"
        elif gray_quad:
            final_quad = gray_quad
            decision_source = "gray_quad(blue_fallback)"
    elif MAP_CORNER_SCHEME == "fused":
        # 强制融合; 缺一方时退回单方案
        if gray_quad and blue_quad:
            final_quad = average_quads(gray_quad, blue_quad)
            decision_source = "fused_quad_forced"
        elif gray_quad:
            final_quad = gray_quad
            decision_source = "gray_quad(fused_fallback)"
        elif blue_quad:
            final_quad = blue_quad
            decision_source = "blue_quad(fused_fallback)"
    else:
        # auto: 自动仲裁 (相近融合, 差异大选比例优者)
        if gray_quad and blue_quad:
            gray_box = quad_bounds(gray_quad)
            blue_box = quad_bounds(blue_quad)
            gx, gy, gw, gh = gray_box
            bx, by, bw, bh = blue_box

            g_ratio = quad_ratio(gray_quad)
            b_ratio = quad_ratio(blue_quad)
            g_diff = abs(g_ratio - TARGET_RATIO)
            b_diff = abs(b_ratio - TARGET_RATIO)

            # 检查两者差异是否在合理范围内 (位置和尺寸相差不超过 QUAD_SIMILAR_TOL)
            dx = abs(gx - bx)
            dy = abs(gy - by)
            dw = abs(gw - bw)
            dh = abs(gh - bh)

            is_similar = (dx < img.width()*QUAD_SIMILAR_TOL) and (dy < img.height()*QUAD_SIMILAR_TOL) and (dw < img.width()*QUAD_SIMILAR_TOL) and (dh < img.height()*QUAD_SIMILAR_TOL)

            if is_similar:
                # 两者相近时做角点级融合，保留透视形变信息。
                final_quad = average_quads(gray_quad, blue_quad)
                decision_source = "fused_quad"
            else:
                # 差异较大时，谁更接近理论比例就选谁。
                if g_diff < b_diff:
                    final_quad = gray_quad
                    decision_source = "gray_quad"
                else:
                    final_quad = blue_quad
                    decision_source = "blue_quad"
        elif gray_quad:
            final_quad = gray_quad
            decision_source = "gray_quad"
        elif blue_quad:
            final_quad = blue_quad
            decision_source = "blue_quad"

    if final_quad:
        final_quad = clip_quad(final_quad, img.width(), img.height())
        final_rect = quad_bounds(final_quad)

    debug_info = {
        "gray_rect": gray_rect,
        "gray_quad": gray_quad,
        "blue_rect": blue_rect,
        "blue_inner_quad": blue_inner_quad,
        "blue_quad": blue_quad,
        "final_rect": final_rect,
        "final_quad": final_quad,
        "source": decision_source
    }

    # ==========================================================
    # 转换为角点输出
    # ==========================================================
    if final_quad:
        return (final_quad, debug_info)

    return ([], debug_info)

def draw_grid(img, corners, rows=RawGrid_rows, cols=RawGrid_cols):
    """
    在图像上绘制网格线 (仅用于显示，不影响识别)
    """
    if not corners or len(corners) != 4:
        return

    # 提取四个角点
    x1, y1 = corners[0] # TL
    x2, y2 = corners[1] # TR
    x3, y3 = corners[2] # BR
    x4, y4 = corners[3] # BL

    def transform(u, v):
        # 双线性插值
        top_x = x1 + (x2 - x1) * u
        top_y = y1 + (y2 - y1) * u
        bottom_x = x4 + (x3 - x4) * u
        bottom_y = y4 + (y3 - y4) * u

        mapped_x = top_x + (bottom_x - top_x) * v
        mapped_y = top_y + (bottom_y - top_y) * v
        return int(mapped_x), int(mapped_y)

    dx = x2 - x1
    dy = y2 - y1
    len_h = math.sqrt(dx * dx + dy * dy)
    vdx = x4 - x1
    vdy = y4 - y1
    len_v = math.sqrt(vdx * vdx + vdy * vdy)
    if len_h < 1 or len_v < 1:
        return
    hx = dx / len_h
    hy = dy / len_h
    vx = vdx / len_v
    vy = vdy / len_v
    cell_w = len_h / cols
    cell_h = len_v / rows
    offset = int(min(cell_w, cell_h) * 0.4)
    if offset < 6:
        offset = 6

    # 画横线
    for i in range(rows + 1):
        v = i / rows
        p1 = transform(0, v)
        p2 = transform(1, v)
        img.draw_line(p1[0], p1[1], p2[0], p2[1], color=(255, 255, 255), thickness=DRAW_GRID_LINE_THICKNESS)

    # 画竖线
    for j in range(cols + 1):
        u = j / cols
        p1 = transform(u, 0)
        p2 = transform(u, 1)
        img.draw_line(p1[0], p1[1], p2[0], p2[1], color=(255, 255, 255), thickness=DRAW_GRID_LINE_THICKNESS)

    for r in range(rows):
        v = (r + 0.5) / rows
        p = transform(0, v)
        lx = int(p[0] - hx * offset)
        ly = int(p[1] - hy * offset)
        img.draw_string(lx, ly, str((r+1) % 10), color=(255, 255, 255))

    for c in range(cols):
        u = (c + 0.5) / cols
        p = transform(u, 1)
        lx = int(p[0] + vx * offset)
        ly = int(p[1] + vy * offset)
        img.draw_string(lx, ly, str((c+1) % 10), color=(255, 255, 255))

# ==========================================================
# 主程序
# ==========================================================
if __name__ == "__main__":
    clock = time.clock()

    # ABS 日志按“每次上电覆盖、单次运行内追加”的策略保存。
    initialize_abs_sd_log()

    # 与地图角点缓存一致，只在启动时读取一次外置标定；运行热路径不访问 SD。
    loaded_car_calibration = load_car_calibration_points_from_file()
    if (loaded_car_calibration is not None and
            apply_car_calibration_points(loaded_car_calibration)):
        log_event("CAR_CAL", "Loaded 8-point calibration from %s" %
                  CAR_CALIBRATION_FILE)
    else:
        log_event("CAR_CAL", "Using built-in 8-point calibration fallback")

    # 状态机变量
    STATE_FIND_MAP = 0
    STATE_TRACKING = 1
    FIND_MAP_MODE_NORMAL = 0
    FIND_MAP_MODE_STARTZONE = 1

    # 调试启动状态由 START_MODE 决定，并同步切换该模式的曝光参数。
    # 正常状态机中的 MAP 确认与 REMAP 仍保留各自的曝光切换逻辑。
    if (isinstance(START_MODE, str) and
            START_MODE.upper() == "TRACKING"):
        current_state = STATE_TRACKING
        startup_exposure_us = EXPOSURE_US_TRACKING
    else:
        current_state = STATE_FIND_MAP
        startup_exposure_us = EXPOSURE_US_FINDMAP
    sensor.set_auto_exposure(False, exposure_us=startup_exposure_us)
    # 曝光切换后等待传感器输出稳定帧，避免首帧仍使用旧曝光。
    sensor.skip_frames(time=100)
    find_map_mode = FIND_MAP_MODE_NORMAL

    # 状态数据
    map_history = []
    stable_map = ""
    map_corners = None
    map_inner_corners = None
    map_gray_corners = None
    map_blue_outer_corners = None
    rx_buf = ""
    pending_check_target = None
    active_track_target = None
    tracking_pos_history = []
    last_car_neighbor_diag = ""
    last_abs_log_msg = ""
    last_abs_log_tick_ms = 0
    last_car_status_flags = -1
    last_car_status_tick_ms = 0
    car_status_diag = create_car_status_diag()
    abs_diag = create_abs_diag()
    abs_was_flowing = False
    abs_break_frame = 0
    abs_break_reason = 0

    # 真实地图专用稳定缓存
    best_map = ""
    best_map_score = 0
    current_map_score = 0

    # NOMAP 专用稳定计分，避免与真实地图共用一套分数/缓存
    nomap_current_score = 0
    nomap_best_score = 0
    nomap_ready = False
    committed_result_kind = ""  # "", "map", "nomap"
    committed_map_payload = ""

    # 角点缓存（仿 E:/takephotos.py 的独立配置文件机制）：
    # 摄像头与屏幕固定时优先使用缓存角点；缓存缺失/无效时才自动检测，
    # 首次自动检测成功且通过边框校验后写入 MAP_CORNERS_CACHE_FILE。
    reset_map_corners_cache_for_boot()
    cached_corners_fallback = load_map_corners_from_file()
    if PREFER_CACHED_MAP_CORNERS and cached_corners_fallback is not None:
        map_corners = list(cached_corners_fallback)
    first_auto_corners_saved = False
    auto_detect_fail_streak = 0
    using_fallback_corners = False
    # 粘性锁定：自动识别出的角点通过校验后也可锁定；缓存优先开关开启时，
    # 有效缓存本身就是固定角点来源，$REMAP$ 只重置地图状态，不会触发重新识别角点。
    corners_locked = False
    auto_locked_corners = None       # P0: 自动检测成功后粘性锁定的角点 (无需缓存文件)
    locked_border_fail_streak = 0    # P0: 锁定态 border 连续失败计数 (漂移兜底)
    pending_corner_audit = False     # 收到 REMAP 后，仅额外检测一次新角点供日志审计
    corner_audit_seq = 0

    frame_count = 0
    # FIND_MAP 识别帧率统计 (ENABLE_FINDMAP_FPS_UART):
    # 角点可用即进入完整识别管线的帧 (缓存/锁定/自动检测来源均计, 与正式使用一致)。
    findmap_fps_frame_count = 0     # 距上次上报累计的识别帧数
    findmap_fps_last_ms = None      # 上次上报时刻 (time.ticks_ms)
    # TRACK 复检吞吐帧率 (ENABLE_RECHECK_FPS_UART): 只计实际跑完 5x5 扫描的帧
    recheck_fps_state = {"count": 0, "last_ms": None}
    recheck_track_stride = 0        # 距上次复检的 TRACK 帧计数
    last_recheck_roi = None
    while True:
        try:
            clock.tick()
            img = sensor.snapshot()#.lens_corr(strength = 1.3) # 获取当前图像
            frame_capture_ms = time.ticks_ms()
            frame_count += 1

            # 手工缓存是所有阶段的主角点来源。任何阶段曾临时清空或改写 map_corners，
            # 都在处理当前帧前恢复缓存；只有缓存不可用时才沿用自动检测结果。
            if PREFER_CACHED_MAP_CORNERS and cached_corners_fallback is not None:
                map_corners = list(cached_corners_fallback)

            # ==========================================================
            # 统一处理 UART 接收缓冲区
            # ==========================================================
            if uart.any():
                data = uart.read()
                try:
                    rx_buf += data.decode()
                except Exception as e:
                    # 2026-06-02 改: 原来 except: pass 吞噬所有解码异常。
                    # 噪声脉冲 / 半字符 / 错位都会让 decode() 抛 UnicodeError,
                    # 静默吞掉导致 UART 层故障无法溯源。改为留痕到 IDE 串口日志。
                    log_event("UART", "decode err: %s" % str(e))

            while True:
                idx = rx_buf.find("MODE:")
                if idx == -1:
                    break
                end_idx = rx_buf.find("\n", idx)
                if end_idx == -1:
                    break
                payload = rx_buf[idx+5:end_idx].strip()
                if payload == "STARTZONE":
                    find_map_mode = FIND_MAP_MODE_STARTZONE
                    log_event("MODE", "Find-map mode -> STARTZONE")
                    uart.write("MODE_ACK:STARTZONE\n")
                elif payload == "NORMAL_FINDMAP":
                    find_map_mode = FIND_MAP_MODE_NORMAL
                    corners_locked = False
                    auto_locked_corners = None
                    locked_border_fail_streak = 0
                    auto_detect_fail_streak = 0
                    log_event("MODE", "Find-map mode -> NORMAL_FINDMAP")
                    uart.write("MODE_ACK:NORMAL_FINDMAP\n")
                else:
                    log_event("WARN", "Unknown MODE command: %s" % payload)
                rx_buf = rx_buf[end_idx+1:]  # 2026-06-02 优化: 直接截到 end_idx 之后, 节省一次字符串拼接

            if current_state == STATE_FIND_MAP:
                # 接收并处理强制重置寻图指令
                if "$REMAP$" in rx_buf:
                    idx = rx_buf.find("$REMAP$")
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx != -1:
                        map_corners = (list(cached_corners_fallback)
                                       if PREFER_CACHED_MAP_CORNERS and cached_corners_fallback is not None
                                       else None)
                        map_inner_corners = None
                        map_gray_corners = None
                        map_blue_outer_corners = None
                        map_history = []
                        best_map = ""
                        best_map_score = 0
                        current_map_score = 0
                        nomap_current_score = 0
                        nomap_best_score = 0
                        nomap_ready = False
                        committed_result_kind = ""
                        committed_map_payload = ""
                        last_car_neighbor_diag = ""
                        pending_check_target = None
                        active_track_target = None
                        tracking_pos_history = []
                        last_abs_log_msg = ""
                        last_abs_log_tick_ms = 0
                        last_car_status_flags = -1
                        last_car_status_tick_ms = 0
                        car_status_diag = create_car_status_diag()
                        abs_diag = create_abs_diag()
                        abs_was_flowing = False
                        abs_break_frame = 0
                        uart.write("CSTAT:0;NF:0;ST:0;SE:0\n")
                        push_abs_diag(ABS_DIAG_NONE, abs_diag)
                        # 解除粘性锁定并重置回退计数（保留缓存文件）
                        corners_locked = False
                        auto_locked_corners = None
                        locked_border_fail_streak = 0
                        auto_detect_fail_streak = 0
                        using_fallback_corners = False
                        corner_audit_seq += 1
                        pending_corner_audit = True
                        # 清滑动窗口状态 (FIND_MAP 不用, 但避免残留到下次 TRACKING)
                        last_car_px = None
                        last_car_valid = False
                        reset_abs_coordinate_filter()
                        uart.write("$REMAP_ACK$\n")
                        rx_buf = rx_buf[end_idx+1:]
                        log_event("RESET", "REMAP requested by MCU. Resetting Find Map Mode.")
                        if ENABLE_LEVEL_TASK_VERIFY:
                            log_event("VERIFY", "Level-task verify remap in FIND_MAP; next REQ:MAP uses a fresh commit.")
                        continue

                # 解析 MCU 的地图请求和确认指令
                req_map = False
                while True:
                    idx = rx_buf.find("REQ:MAP")
                    if idx != -1:
                        end_idx = rx_buf.find("\n", idx)
                        if end_idx != -1:
                            req_map = True
                            rx_buf = rx_buf[end_idx+1:]  # 2026-06-02 优化: 直接截到 end_idx 之后, 节省一次字符串拼接
                            continue
                    break

                while True:
                    idx = rx_buf.find("ACK:NOMAP")
                    if idx != -1:
                        end_idx = rx_buf.find("\n", idx)
                        if end_idx != -1:
                            log_event("STATE", "MCU acknowledged NOMAP. Staying in Find Map Mode.")
                            rx_buf = rx_buf[end_idx+1:]  # 2026-06-02 优化: 直接截到 end_idx 之后, 节省一次字符串拼接
                            continue
                    break

                while True:
                    idx = rx_buf.find("OK:MAP")
                    if idx != -1:
                        end_idx = rx_buf.find("\n", idx)
                        if end_idx != -1:
                            if committed_result_kind == "map" and committed_map_payload != "":
                                current_state = STATE_TRACKING
                                req_map = False
                                sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US_TRACKING)
                                # 2026-06-02 补: exposure 切换后立即取下一帧,色块全丢 → ABS 缺失。
                                # skip 100ms 让 sensor 用新 exposure 重新出 1~2 帧再继续。
                                sensor.skip_frames(time=100)
                                # 切入 TRACKING: 清滑动窗口状态, 首帧用全图锁定小车
                                last_car_px = None
                                last_car_valid = False
                                reset_abs_coordinate_filter()
                                log_event("STATE", "Map confirmed by MCU via OK:MAP. Switching to Tracking Mode.")
                            else:
                                log_event("WARN", "Received OK:MAP without committed map. Ignored.")
                            rx_buf = rx_buf[end_idx+1:]  # 2026-06-02 优化: 直接截到 end_idx 之后, 节省一次字符串拼接
                            continue
                    break

                # 防止缓冲区堆积导致溢出或处理变慢
                if len(rx_buf) > 512:
                    last_newline = rx_buf.rfind("\n")
                    if last_newline != -1:
                        rx_buf = rx_buf[last_newline+1:]
                    else:
                        rx_buf = rx_buf[-128:]

                # 1. 寻找地图边框
                using_fallback_corners = False
                using_locked_corners = False  # P0: 本帧是否复用自动检测锁定角点
                use_cached_corners_first = (
                    PREFER_CACHED_MAP_CORNERS and
                    cached_corners_fallback is not None
                )

                # 地图修改后额外检查一次当前画面的新角点并追加到独立日志。
                # 检测结果只用于审计；有缓存时，主流程下面仍固定使用缓存角点。
                audited_corners = None
                audited_corners_debug = None
                corner_audit_ran = pending_corner_audit
                if corner_audit_ran:
                    audited_corners, audited_corners_debug = find_map_corners(img)
                    audited_source = audited_corners_debug.get("source", "none")
                    append_new_map_corners_log(
                        corner_audit_seq,
                        frame_count,
                        audited_corners,
                        audited_source,
                        cached_corners_fallback
                    )
                    pending_corner_audit = False

                if use_cached_corners_first:
                    # 摄像头和屏幕固定：缓存角点是地图边框与所有色块识别的首选坐标系。
                    # 后面的 search_roi、网格中心和小车蓝绿配对都由 corners 统一派生，
                    # 因而不会因逐帧重识别边框产生脚点/格点漂移。
                    corners = list(cached_corners_fallback)
                    corners_debug = {
                        "gray_rect": None,
                        "gray_quad": None,
                        "blue_rect": None,
                        "blue_inner_quad": None,
                        "blue_quad": None,
                        "final_rect": quad_bounds(corners),
                        "final_quad": corners,
                        "source": "cached_primary"
                    }
                    using_fallback_corners = True
                elif corners_locked and auto_locked_corners is not None:
                    # P0: 自动检测成功后粘性锁定, 跳过 find_map_corners (省全量角点检测:
                    #     灰度copy+形态学+多路find_blobs+双方案仲裁)。漂移由 border 连续失败兜底。
                    corners = list(auto_locked_corners)
                    corners_debug = {
                        "gray_rect": None,
                        "gray_quad": None,
                        "blue_rect": None,
                        "blue_inner_quad": None,
                        "blue_quad": None,
                        "final_rect": quad_bounds(corners),
                        "final_quad": corners,
                        "source": "auto_locked"
                    }
                    using_locked_corners = True
                elif corners_locked and cached_corners_fallback is not None:
                    # 粘性锁定态：完全跳过自动检测，直接复用缓存角点
                    # （先验：环境物理固定 → 反复跑 find_map_corners 无意义且耗 CPU）
                    corners = list(cached_corners_fallback)
                    corners_debug = {
                        "gray_rect": None,
                        "gray_quad": None,
                        "blue_rect": None,
                        "blue_inner_quad": None,
                        "blue_quad": None,
                        "final_rect": quad_bounds(corners),
                        "final_quad": corners,
                        "source": "cached_locked"
                    }
                    using_fallback_corners = True
                else:
                    # 正常流程：自动检测
                    if corner_audit_ran:
                        # 无缓存时复用本帧审计检测结果，避免重复执行昂贵的角点检测。
                        corners, corners_debug = audited_corners, audited_corners_debug
                    else:
                        corners, corners_debug = find_map_corners(img)

                    # 方案A：此处仅处理“角点完全缺失”的情况并累加失败计数；
                    # “自动检测返回了角点但后续 border 校验失败”的情况，由 border 失败分支单独累加。
                    if not (corners and len(corners) == 4):
                        auto_detect_fail_streak += 1
                        corners = None

                    # 达到阈值且存在缓存时，强制使用缓存角点替换本帧的识别输入。
                    if (cached_corners_fallback is not None and
                            auto_detect_fail_streak >= MAP_CORNERS_FALLBACK_THRESHOLD):
                        corners = list(cached_corners_fallback)
                        corners_debug = {
                            "gray_rect": None,
                            "gray_quad": None,
                            "blue_rect": None,
                            "blue_inner_quad": None,
                            "blue_quad": None,
                            "final_rect": quad_bounds(corners),
                            "final_quad": corners,
                            "source": "cached_fallback"
                        }
                        using_fallback_corners = True
                        if auto_detect_fail_streak == MAP_CORNERS_FALLBACK_THRESHOLD:
                            log_event("CORNERS",
                                      "Auto detection failed %d frames; fall back to cached corners %s"
                                      % (auto_detect_fail_streak, str(corners)))

                # 每帧重置小车色块变量 (if corners: 内更新; 绘制时在外部安全引用)
                car_blob_rect = None
                car_green_blobs = []
                car_blue_blobs = []
                car_green_used_fallback = False
                car_blue_used_fallback = False

                if corners:
                    if ENABLE_FINDMAP_FPS_UART:
                        # 本帧进入完整地图识别管线 (角点来源不限: 缓存/锁定/自动检测,
                        # 与正式使用一致): 识别帧计数, 每 FINDMAP_FPS_SEND_EVERY 帧发
                        # 一次组内等效帧率 (识别管线吞吐率) MFPS:<fps>
                        findmap_fps_frame_count += 1
                        if findmap_fps_last_ms is None:
                            findmap_fps_last_ms = time.ticks_ms()
                        elif findmap_fps_frame_count >= FINDMAP_FPS_SEND_EVERY:
                            findmap_fps_now_ms = time.ticks_ms()
                            findmap_fps_elapsed_ms = time.ticks_diff(findmap_fps_now_ms,
                                                                     findmap_fps_last_ms)
                            if findmap_fps_elapsed_ms > 0:
                                uart.write("MFPS:%.1f\n"
                                           % (findmap_fps_frame_count * 1000.0
                                              / findmap_fps_elapsed_ms))
                            findmap_fps_frame_count = 0
                            findmap_fps_last_ms = findmap_fps_now_ms
                    map_corners = corners # 保存边框供后续使用
                    map_gray_corners = corners_debug.get("gray_quad")
                    map_inner_corners = corners_debug.get("blue_inner_quad")
                    map_blue_outer_corners = corners_debug.get("blue_quad")

                    # --- 全局检测色块 (TNT, Box, Dest) ---
                    detected_blobs = []

                    # 1. 确定搜索区域
                    xs = [c[0] for c in corners]
                    ys = [c[1] for c in corners]
                    x_min, x_max = min(xs), max(xs)
                    y_min, y_max = min(ys), max(ys)

                    # 边界保护
                    x_min = max(0, int(x_min))
                    y_min = max(0, int(y_min))
                    w = int(x_max - x_min)
                    h = int(y_max - y_min)

                    search_roi = (x_min, y_min, w, h)

                    # 2. 查找普通色块 (不再包含 CAR_THRESHOLD)
                    blobs = img.find_blobs([RED_THRESHOLD, YELLOW_THRESHOLD, LA_PINK_THRESHOLD],
                                        roi=search_roi, pixels_threshold=20, area_threshold=20, merge=False)

                    # 3. 过滤普通色块
                    for blob in blobs:
                        min_p, min_a, max_p, max_a = THRESHOLDS_CONFIG.get(blob.code(), (30, 30, 200, 200))
                        if blob.pixels() < min_p or blob.area() < min_a or blob.pixels() > max_p or blob.area() > max_a:
                            continue
                        detected_blobs.append(blob)

                    # --- 单独查找小车色块 (双色距离组合) ---
                    best_car_blob, car_green_blobs, car_blue_blobs, \
                    car_green_used_fallback, car_blue_used_fallback = detect_car_blob(
                        img, search_roi)
                    if best_car_blob:
                        detected_blobs.append(best_car_blob)

                    # 4. 计算网格中心并识别
                    centers = get_grid_centers(map_corners)
                    if centers:
                        cols_count = RawGrid_cols
                        rows_count = RawGrid_rows
                        car_raw_r = -1
                        car_raw_c = -1

                        # 预估网格大小
                        est_cell_w = w / cols_count
                        est_cell_h = h / rows_count

                        # 初始化网格
                        grid_map = [None] * (cols_count * rows_count)
                        # 记录映射到该格子的 blob 到中心点的距离平方，用于冲突处理
                        grid_dist = [float('inf')] * (cols_count * rows_count)
                        car_blob_rect = None
                        car_blob_center = None

                        # 第一步：高对比度色块优先（色块找格子 + 大色块多格映射）
                        for blob in detected_blobs:
                            blob_cx, blob_cy = blob.cx(), blob.cy()
                            blob_w, blob_h = blob.w(), blob.h()
                            code = getattr(blob, 'code_value', blob.code())

                            # 业务约束：小车永远是唯一单体目标，绝不允许按大色块多格写入。
                            if code == 8:
                                car_center_coords = measure_car_global_center(
                                    blob_cx, blob_cy, map_corners)
                                if car_center_coords is not None:
                                    car_grid_row, car_grid_col = center_coords_to_grid_index(
                                        car_center_coords[0], car_center_coords[1],
                                        rows_count, cols_count)
                                    best_idx = car_grid_row * cols_count + car_grid_col

                                    cx, cy = centers[best_idx]
                                    dist_sq = (blob_cx - cx)**2 + (blob_cy - cy)**2
                                    if dist_sq < grid_dist[best_idx]:
                                        grid_map[best_idx] = '@'
                                        grid_dist[best_idx] = dist_sq
                                        car_raw_r = car_grid_row
                                        car_raw_c = car_grid_col
                                        car_blob_rect = blob.rect()
                                        car_blob_center = (blob_cx, blob_cy)
                                continue

                            # 估算该色块应该占据几个格子 (至少1个)
                            # 如果色块宽度/高度超过了预估格子的1.5倍，说明它是连续色块
                            span_cols = max(1, round(blob_w / est_cell_w))
                            span_rows = max(1, round(blob_h / est_cell_h))

                            # 如果是单体色块 (span_cols==1 且 span_rows==1)
                            if span_cols == 1 and span_rows == 1:
                                # 寻找距离该 blob 最近的网格中心点
                                min_dist_sq = float('inf')
                                best_idx = -1

                                for idx, (cx, cy) in enumerate(centers):
                                    dist_sq = (blob_cx - cx)**2 + (blob_cy - cy)**2
                                    if dist_sq < min_dist_sq:
                                        min_dist_sq = dist_sq
                                        best_idx = idx

                                if best_idx != -1:
                                    # 冲突处理：如果该格子已经被其他更近的 blob 占据，则不覆盖
                                    if min_dist_sq < grid_dist[best_idx]:
                                        char = '#'
                                        if code == 1: char = '*'
                                        elif code == 2: char = '$'
                                        elif code == 4: char = '.'
                                        elif code == 8: char = '@'

                                        grid_map[best_idx] = char
                                        grid_dist[best_idx] = min_dist_sq

                                        if char == '@':
                                            car_raw_r = best_idx // cols_count
                                            car_raw_c = best_idx % cols_count
                                            car_blob_rect = blob.rect()
                                            car_blob_center = (blob_cx, blob_cy)
                            else:
                                # 对于连续大色块，遍历所有网格中心点
                                # 如果中心点落在这个大色块的包围盒内（或者距离足够近），就将其标记
                                for idx, (cx, cy) in enumerate(centers):
                                    # 判断中心点是否在 blob 的矩形范围内 (适当放宽容差)
                                    bx, by, bw, bh = blob.rect()
                                    if (bx - est_cell_w*0.3 <= cx <= bx + bw + est_cell_w*0.3) and \
                                       (by - est_cell_h*0.3 <= cy <= by + bh + est_cell_h*0.3):

                                        # 检查该格子中心点的实际颜色是否符合该色块的阈值，防止把包围盒内的虚空也算进去
                                        safe_w, safe_h = max(2, int(est_cell_w * 0.4)), max(2, int(est_cell_h * 0.4))
                                        safe_x = max(0, min(img.width() - safe_w, int(cx - safe_w // 2)))
                                        safe_y = max(0, min(img.height() - safe_h, int(cy - safe_h // 2)))

                                        veto_roi = (safe_x, safe_y, safe_w, safe_h)
                                        center_stats = img.get_statistics(roi=veto_roi)
                                        l, a, b = center_stats.l_mode(), center_stats.a_mode(), center_stats.b_mode()

                                        # 根据 blob code 获取对应阈值进行二次确认
                                        target_threshold = None
                                        if blob.code() == 1: target_threshold = RED_THRESHOLD
                                        elif blob.code() == 2: target_threshold = YELLOW_THRESHOLD
                                        elif blob.code() == 4: target_threshold = LA_PINK_THRESHOLD
                                        elif blob.code() == 8: target_threshold = CAR_THRESHOLD

                                        if target_threshold and check_color_in_threshold(l, a, b, target_threshold):
                                            # 计算距离用于冲突处理
                                            dist_sq = (blob_cx - cx)**2 + (blob_cy - cy)**2
                                            if dist_sq < grid_dist[idx]:
                                                char = '#'
                                                if code == 1: char = '*'
                                                elif code == 2: char = '$'
                                                elif code == 4: char = '.'
                                                elif code == 8: char = '@'

                                                grid_map[idx] = char
                                                grid_dist[idx] = dist_sq

                                                if char == '@':
                                                    car_raw_r = idx // cols_count
                                                    car_raw_c = idx % cols_count
                                                    car_blob_rect = blob.rect()
                                                    car_blob_center = (blob_cx, blob_cy)

                        # 第二步：排除法识别背景和墙体
                        for idx, (cx, cy) in enumerate(centers):
                            if grid_map[idx] is None:
                                # 对未锚定的格子进行中心区域颜色采样
                                # 使用 CENTER_SAMPLE_SCALE 而非硬编码 0.5:
                                #   Phase 2 大色块二次校验用 0.4, 此处若用 0.5 比 Phase 2 还大,
                                #   邻格色块溢出像素会污染 l_mode() 致空地误判墙 (#).
                                safe_w = int(est_cell_w * CENTER_SAMPLE_SCALE)
                                safe_h = int(est_cell_h * CENTER_SAMPLE_SCALE)
                                # 保证最小采样区域
                                safe_w = max(safe_w, CENTER_SAMPLE_MIN_PX)
                                safe_h = max(safe_h, CENTER_SAMPLE_MIN_PX)

                                safe_x = max(0, int(cx - safe_w // 2))
                                safe_y = max(0, int(cy - safe_h // 2))
                                safe_w = min(img.width() - safe_x, safe_w)
                                safe_h = min(img.height() - safe_y, safe_h)

                                if safe_w > 0 and safe_h > 0:
                                    veto_roi = (safe_x, safe_y, safe_w, safe_h)
                                    center_stats = img.get_statistics(roi=veto_roi)
                                    cl, ca, cb = center_stats.l_mode(), center_stats.a_mode(), center_stats.b_mode()

                                    # 判断是否是纯蓝色背景
                                    if check_color_in_threshold(cl, ca, cb, ground_threshold):
                                        grid_map[idx] = '-'
                                    else:
                                        # 不是高对比度色块，不是纯蓝色背景，则是墙体
                                        grid_map[idx] = '#'
                                else:
                                    # 异常情况，兜底为墙体
                                    grid_map[idx] = '#'

                        rescued_car_neighbors = []
                        if car_raw_r >= 0 and car_raw_c >= 0 and car_blob_rect:
                            car_idx = car_raw_r * cols_count + car_raw_c
                            car_center = centers[car_idx]
                            car_neighbor_specs = [
                                (-1, -1, "UP_LEFT", "diag"),
                                (-1, 0, "UP", "cross"),
                                (-1, 1, "UP_RIGHT", "diag"),
                                (0, -1, "LEFT", "cross"),
                                (0, 1, "RIGHT", "cross"),
                                (1, -1, "DOWN_LEFT", "diag"),
                                (1, 0, "DOWN", "cross"),
                                (1, 1, "DOWN_RIGHT", "diag"),
                            ]

                            for dr, dc, direction_name, zone_type in car_neighbor_specs:
                                nr = car_raw_r + dr
                                nc = car_raw_c + dc
                                if not (0 <= nr < rows_count and 0 <= nc < cols_count):
                                    continue

                                nidx = nr * cols_count + nc
                                if grid_map[nidx] != '#':
                                    continue

                                is_border = (nr == 0 or nr == rows_count - 1 or nc == 0 or nc == cols_count - 1)
                                info = diagnose_car_neighbor_cell(
                                    img, centers[nidx], est_cell_w, est_cell_h, grid_map[nidx], direction_name,
                                    car_center, car_blob_rect, car_blob_center
                                )
                                if should_rescue_car_influence_cell(info, is_border, zone_type):
                                    grid_map[nidx] = '-'
                                    rescued_car_neighbors.append((direction_name, nr, nc, zone_type, info["reason"]))


                        if ENABLE_DEBUG_DIAG and DEBUG_CAR_NEIGHBOR_DIAG and car_raw_r >= 0 and car_raw_c >= 0:
                            car_idx = car_raw_r * cols_count + car_raw_c
                            car_center = centers[car_idx]

                            neighbor_specs = [
                                (-1, -1, "UP_LEFT", "UL", "diag", (180, 255, 255)),
                                (-1, 0, "UP", "U", "cross", (255, 255, 255)),
                                (-1, 1, "UP_RIGHT", "UR", "diag", (180, 255, 255)),
                                (0, -1, "LEFT", "L", "cross", (255, 255, 255)),
                                (0, 1, "RIGHT", "R", "cross", (255, 255, 255)),
                                (1, -1, "DOWN_LEFT", "DL", "diag", (180, 255, 255)),
                                (1, 0, "DOWN", "D", "cross", (255, 255, 255)),
                                (1, 1, "DOWN_RIGHT", "DR", "diag", (180, 255, 255)),
                            ]
                            diag_lines = []
                            diag_lines.append("Car 3x3 diag: @=(%d,%d) center=(%d,%d) blob_center=%s blob_rect=%s" %
                                              (car_raw_r, car_raw_c, car_center[0], car_center[1],
                                               str(car_blob_center), str(car_blob_rect)))
                            if rescued_car_neighbors:
                                diag_lines.append("  rescued=%s" % str(rescued_car_neighbors))
                            for dr, dc, direction_name, tag, zone_type, draw_color in neighbor_specs:
                                nr = car_raw_r + dr
                                nc = car_raw_c + dc
                                if 0 <= nr < rows_count and 0 <= nc < cols_count:
                                    nidx = nr * cols_count + nc
                                    rescue_flag = False
                                    for item in rescued_car_neighbors:
                                        if item[1] == nr and item[2] == nc:
                                            rescue_flag = True
                                            break
                                    info = diagnose_car_neighbor_cell(
                                        img, centers[nidx], est_cell_w, est_cell_h, grid_map[nidx], direction_name,
                                        car_center, car_blob_rect, car_blob_center
                                    )
                                    roi = info["roi"]
                                    lab = info["lab"]
                                    diag_lines.append(
                                        "  %s[%s] (%d,%d) -> %s | reason=%s | ROI=%s | LAB=(%d,%d,%d) | ground=%s | overlap=%d | near=%d | offset=(%.2f,%.2f) | bias=%s | rescue=%s" %
                                        (direction_name, zone_type, nr, nc, grid_map[nidx], info["reason"], str(roi),
                                         lab[0], lab[1], lab[2], str(info["is_ground"]),
                                         info["overlap_area"], info["near_overlap_area"],
                                         info["offset_x"], info["offset_y"], str(info["direction_bias"]),
                                         str(rescue_flag))
                                    )
                                else:
                                    diag_lines.append("  %s -> OOB" % direction_name)

                            diag_text = "\n".join(diag_lines)
                            if diag_text != last_car_neighbor_diag:
                                log_block("CAR-DIAG", "Car Neighbor Diagnosis", diag_text)
                                last_car_neighbor_diag = diag_text

                        # 缓存角点路径：外圈保底填充
                        # 缓存角点已是被信任的地图边界，若仍让外圈像素分类 (反光/压边/阴影等) 否决整帧，
                        # 将陷入“角点明明对、border 却年年失败”的死循环。此处对外圈非 '#' 非 '@'
                        # 的格子直接强填 '#'（保留小车标识，避免破坏 NOMAP 的 car_count 判定）。
                        forced_border_fills = []
                        if using_fallback_corners and find_map_mode != FIND_MAP_MODE_STARTZONE:
                            for r in range(rows_count):
                                for c in range(cols_count):
                                    if r == 0 or r == rows_count - 1 or c == 0 or c == cols_count - 1:
                                        idx = r * cols_count + c
                                        if grid_map[idx] not in ['#', '@']:
                                            forced_border_fills.append((r, c, grid_map[idx]))
                                            grid_map[idx] = '#'
                            if forced_border_fills:
                                log_event("BORDER",
                                          "Forced %d border cells to '#' (using_fallback_corners): %s"
                                          % (len(forced_border_fills), str(forced_border_fills)))

                        # 第三步：地图外围边框校验逻辑
                        # 外围一圈（第0行，最后一行，第0列，最后一列）应该都是墙体 '#'
                        # 如果不是，说明透视变换找错边框了，丢弃此帧
                        border_valid = True
                        border_total = 0
                        border_hash_count = 0
                        border_wall_like_count = 0
                        failed_border_cells = []
                        rescued_border_cells = []
                        for r in range(rows_count):
                            for c in range(cols_count):
                                if r == 0 or r == rows_count - 1 or c == 0 or c == cols_count - 1:
                                    border_total += 1
                                    idx = r * cols_count + c
                                    cell_char = grid_map[idx]

                                    # 边框格若初判为蓝地面，再做一次多点表决复核。
                                    if cell_char == '-':
                                        wall_votes, ground_votes, sample_count = classify_border_wall_vote(
                                            img,
                                            centers[idx],
                                            est_cell_w,
                                            est_cell_h
                                        )
                                        if wall_votes >= ground_votes + BORDER_RESCUE_WALL_MARGIN and wall_votes >= (sample_count * BORDER_RESCUE_WALL_RATIO_NUM) // BORDER_RESCUE_WALL_RATIO_DEN:
                                            cell_char = '#'
                                            grid_map[idx] = '#'
                                            rescued_border_cells.append((r, c, wall_votes, ground_votes))

                                    if cell_char == '#':
                                        border_hash_count += 1
                                    if cell_char in ['#', '@']:
                                        border_wall_like_count += 1
                                    # 允许小车('@')在视觉上遮挡外墙
                                    if cell_char not in ['#', '@']:
                                        border_valid = False
                                        failed_border_cells.append((r, c, cell_char))

                        if border_total > 0:
                            border_hash_ratio = border_hash_count * 100 / border_total
                            border_wall_like_ratio = border_wall_like_count * 100 / border_total
                        else:
                            border_hash_ratio = 0
                            border_wall_like_ratio = 0

                        if not border_valid:
                            log_event("BORDER", "corner source=%s | gray_rect=%s | blue_rect=%s | final_rect=%s | final_quad=%s" %
                                      (corners_debug["source"], str(corners_debug["gray_rect"]),
                                       str(corners_debug["blue_rect"]), str(corners_debug["final_rect"]),
                                       str(corners_debug["final_quad"])))
                            log_event("BORDER", "stats: #=%d/%d (%.1f%%), wall_like(#/@)=%d/%d (%.1f%%)" %
                                      (border_hash_count, border_total, border_hash_ratio,
                                       border_wall_like_count, border_total, border_wall_like_ratio))
                            if rescued_border_cells:
                                log_event("BORDER", "rescued cells=%s" % str(rescued_border_cells))
                            if failed_border_cells:
                                log_event("BORDER", "failed cells=%s" % str(failed_border_cells))
                            log_event("SCORE", "before reset: real_current=%d, real_best=%d, nomap_current=%d, nomap_best=%d, committed_kind=%s" %
                                      (current_map_score, best_map_score, nomap_current_score, nomap_best_score,
                                       committed_result_kind if committed_result_kind else "none"))

                            # 检查是否为发车区（无地图状态）
                            other_count = grid_map.count('*') + grid_map.count('$') + grid_map.count('.')
                            car_count = grid_map.count('@')

                            if car_count > 0 and other_count == 0:
                                log_event("STATE", "No map candidate detected (start zone).")
                                # NOMAP 与真实地图的稳定度独立计分，避免互相污染。
                                nomap_current_score += 1
                                map_history = []
                                current_map_score = 0
                                # 方案A：NOMAP 意味着角点位置合理（车在发车区），视为第一阶段有效输出，清零失败计数。
                                auto_detect_fail_streak = 0
                                # 粘性锁定：缓存角点 or 自动检测角点, NOMAP 成功 → 锁定, 后续帧跳过自动检测
                                if not corners_locked:
                                    if using_fallback_corners:
                                        corners_locked = True
                                        log_event("CORNERS",
                                                  "Locked to cached corners after NOMAP success: %s"
                                                  % str(map_corners))
                                    elif ENABLE_FINDMAP_CORNER_LOCK:
                                        corners_locked = True
                                        auto_locked_corners = list(map_corners)
                                        locked_border_fail_streak = 0
                                        log_event("CORNERS",
                                                  "Auto-detected corners locked after NOMAP success: %s"
                                                  % str(map_corners))
                                # 锁定态 NOMAP → 角点对发车区仍有效, 重置漂移计数
                                if using_locked_corners:
                                    locked_border_fail_streak = 0

                                if nomap_current_score >= 2:
                                    if nomap_current_score > nomap_best_score:
                                        nomap_best_score = nomap_current_score
                                        log_event("BEST", "Best No Map Score Updated: %d" % nomap_best_score)
                                    nomap_ready = True
                                    if committed_result_kind != "nomap" or committed_map_payload != "":
                                        committed_result_kind = "nomap"
                                        committed_map_payload = ""
                                        log_event("COMMIT", "Committed No Map Updated. %s" %
                                                  build_log_summary(committed_result_kind, current_map_score,
                                                                    best_map_score, nomap_current_score, nomap_best_score))
                                        log_event("COMMIT", "Stable No Map State: NOMAP")

                                if nomap_ready and map_corners is not None:
                                    abs_sent = [False]
                                    break_reason_nomap = [-1]
                                    tracking_pos_history, pending_check_target, \
                                    last_abs_log_msg, last_abs_log_tick_ms, \
                                    last_car_status_flags, last_car_status_tick_ms = process_abs_tracking_frame(
                                        img, map_corners, tracking_pos_history,
                                        None, None,
                                        last_abs_log_msg, last_abs_log_tick_ms,
                                        last_car_status_flags, last_car_status_tick_ms,
                                        car_status_diag, abs_diag, frame_capture_ms,
                                        False, abs_sent, break_reason_nomap,
                                        frame_count=frame_count)

                                    if abs_sent[0]:
                                        abs_was_flowing = True
                                        abs_break_frame = 0
                                    elif abs_was_flowing:
                                        abs_break_reason = break_reason_nomap[0] if break_reason_nomap[0] >= 0 else ABSBREAK_CAR_NOT_FOUND
                                        uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                                        log_event("ABSBREAK", "ABS flow break detected (NOMAP) code=%d" % abs_break_reason)
                                        abs_was_flowing = False
                                        abs_break_frame = 1
                                    elif abs_break_frame > 0:
                                        abs_break_frame += 1
                                        if abs_break_frame % 10 == 0:
                                            uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                                elif abs_was_flowing:
                                    abs_break_reason = ABSBREAK_MAP_MISSING
                                    uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                                    log_event("ABSBREAK", "ABS flow break detected (map lost) code=%d" % abs_break_reason)
                                    abs_was_flowing = False
                                    abs_break_frame = 1
                                elif abs_break_frame > 0:
                                    abs_break_frame += 1
                                    if abs_break_frame % 10 == 0:
                                        uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                            else:
                                if using_locked_corners:
                                    # P0: 锁定态 border 失败 — 可能角点漂移, 累计计数, 不立即解锁。
                                    # 偶发噪声一帧不清锁; committed map 保留, 仅本轮不提交新地图。
                                    locked_border_fail_streak += 1
                                    log_event("BORDER", "Locked corners border fail streak=%d/%d" %
                                              (locked_border_fail_streak, LOCKED_BORDER_FAIL_THRESHOLD))
                                    if locked_border_fail_streak >= LOCKED_BORDER_FAIL_THRESHOLD:
                                        corners_locked = False
                                        auto_locked_corners = None
                                        log_event("CORNERS", "Auto-locked corners drift (border fail %d frames). Unlocking." %
                                                  locked_border_fail_streak)
                                    # 不累加 auto_detect_fail_streak: 锁定态不走缓存回退路径
                                    map_corners = (list(cached_corners_fallback)
                                                   if PREFER_CACHED_MAP_CORNERS and cached_corners_fallback is not None
                                                   else None)
                                    map_history = []
                                    current_map_score = 0
                                    nomap_current_score = 0
                                    nomap_ready = False
                                else:
                                    log_event("WARN", "Border validation failed (not all '#'). Resetting corners.")
                                    # 缓存有效时保留手工角点；否则丢弃自动角点并在下一帧重新寻找。
                                    map_corners = (list(cached_corners_fallback)
                                                   if PREFER_CACHED_MAP_CORNERS and cached_corners_fallback is not None
                                                   else None)
                                    map_history = []
                                    current_map_score = 0
                                    nomap_current_score = 0
                                    nomap_ready = False
                                    # 方案A：自动检测返回了角点但 border 校验失败——视同“未能完成第一阶段识别”，
                                    # 累加失败计数以便后续启用缓存回退；使用缓存角点的那一帧若仍失败则不重复累加，避免计数无限增长。
                                    if not using_fallback_corners:
                                        auto_detect_fail_streak += 1
                        else:
                            # 生成地图字符串
                            map_string = ""
                            for r in range(rows_count):
                                row_start = r * cols_count
                                row_end = row_start + cols_count
                                map_string += "".join(grid_map[row_start:row_end]) + "\n"

                            # 一旦确认出现有效地图，就退出 NOMAP 连续计分状态。
                            nomap_current_score = 0
                            nomap_ready = False

                            # 方案A：只有 border 校验通过才算真正完成第一阶段识别，此时才清零失败计数。
                            auto_detect_fail_streak = 0

                            # 粘性锁定：缓存角点 or 自动检测角点, border 校验通过 → 锁定, 后续帧跳过自动检测
                            if not corners_locked:
                                if using_fallback_corners:
                                    corners_locked = True
                                    log_event("CORNERS",
                                              "Locked to cached corners after border validation success: %s"
                                              % str(map_corners))
                                elif ENABLE_FINDMAP_CORNER_LOCK:
                                    corners_locked = True
                                    auto_locked_corners = list(map_corners)
                                    locked_border_fail_streak = 0
                                    log_event("CORNERS",
                                              "Auto-detected corners locked after border valid: %s"
                                              % str(map_corners))
                            # 锁定态 border 通过 → 角点仍有效, 重置漂移计数
                            if using_locked_corners:
                                locked_border_fail_streak = 0

                            # 首次自动检测并通过边框校验后，把角点写入独立配置文件（只保存来自自动检测的结果）
                            if (not first_auto_corners_saved
                                    and not using_fallback_corners
                                    and map_corners is not None):
                                if save_map_corners_to_file(map_corners):
                                    first_auto_corners_saved = True
                                    cached_corners_fallback = list(map_corners)

                            # 5. 稳定性检测与缓存最佳地图
                            if len(map_history) > 0 and map_history[-1] == map_string:
                                current_map_score += 1
                            else:
                                current_map_score = 1

                            map_history.append(map_string)
                            if len(map_history) > 10:
                                map_history.pop(0)

                            # 记录"最安全的"地图（连续帧数最多的地图）
                            if current_map_score >= 3:
                                if current_map_score > best_map_score:
                                        best_map = map_string
                                        best_map_score = current_map_score
                                        log_event("BEST", "Best Map Score Updated: %d" % best_map_score)
                                        log_block("BEST", "Best Map Snapshot", map_string)
                                if committed_result_kind != "map" or committed_map_payload != map_string:
                                    committed_result_kind = "map"
                                    committed_map_payload = map_string
                                    log_event("COMMIT", "Committed Map Updated. %s" %
                                              build_log_summary(committed_result_kind, current_map_score,
                                                                best_map_score, nomap_current_score, nomap_best_score))
                                    log_block("COMMIT", "Stable 12x16 Map", map_string)

                # 小车色块边框 (独立开关, 白色): 画车体外接矩形, 直观确认小车定位。
                # 放在所有识别(色块检测+网格映射+border校验+NOMAP ABS)完成之后,
                # 确保 draw_rectangle 不会污染后续 img.get_statistics / find_blobs 的像素数据。
                if ENABLE_CAR_BLOB_OUTLINE and car_blob_rect:
                    img.draw_rectangle(car_blob_rect[0], car_blob_rect[1], car_blob_rect[2], car_blob_rect[3],
                                       color=CAR_BLOB_OUTLINE_COLOR, thickness=DRAW_CAR_BLOB_THICKNESS)

                # 在没有有效 corners 或者处理完 corners 之后，如果有请求，则发送地图
                if req_map:
                    if committed_result_kind == "nomap":
                        uart.write("MAP:NOMAP\n")
                        append_abs_sd_map_header()
                        log_event("SEND", "Sent committed no-map state to MCU. %s" %
                                  build_log_summary(committed_result_kind, current_map_score,
                                                    best_map_score, nomap_current_score, nomap_best_score))
                    elif committed_result_kind == "map" and committed_map_payload != "":
                        # 发送当前已提交的稳定地图，而不是历史最高分地图。
                        lines = committed_map_payload.replace("\r", "").split("\n")
                        payload_chars = []
                        for r in range(RawGrid_rows):
                            for c in range(RawGrid_cols):
                                ch = '-' if r >= len(lines) or c >= len(lines[r]) else lines[r][c]
                                payload_chars.append(ch)
                        map_payload = "".join(payload_chars)
                        packet = "MAP:" + map_payload + "\n"
                        uart.write(packet)
                        append_abs_sd_map_header()
                        log_event("SEND", "Sent committed map to MCU. %s" %
                                  build_log_summary(committed_result_kind, current_map_score,
                                                    best_map_score, nomap_current_score, nomap_best_score))
                    else:
                        uart.write("MAP:NONE\n")
                        log_event("SEND", "Map requested but no committed result is ready yet. %s" %
                                  build_log_summary(committed_result_kind, current_map_score,
                                                    best_map_score, nomap_current_score, nomap_best_score))

                if ENABLE_DEBUG_DRAW:
                    draw_map_debug_overlays(
                        img,
                        map_gray_corners,
                        map_inner_corners,
                        map_blue_outer_corners,
                        map_corners
                    )
                    # 单独绘制小车蓝/绿原始色块轮廓 (诊断配对失败/色块漏检)
                    if ENABLE_CAR_RAW_BLOB_OUTLINE:
                        green_outline_color = (CAR_FALLBACK_BLOB_COLOR
                                               if car_green_used_fallback
                                               else CAR_GREEN_BLOB_COLOR)
                        blue_outline_color = (CAR_FALLBACK_BLOB_COLOR
                                              if car_blue_used_fallback
                                              else CAR_BLUE_BLOB_COLOR)
                        for b in car_green_blobs:
                            img.draw_rectangle(b.rect(), color=green_outline_color, thickness=CAR_RAW_BLOB_THICKNESS)
                        for b in car_blue_blobs:
                            img.draw_rectangle(b.rect(), color=blue_outline_color, thickness=CAR_RAW_BLOB_THICKNESS)

                if ENABLE_GRID_DRAW and map_corners and len(map_corners) == 4:
                    try:
                        draw_grid(img, map_corners, RawGrid_rows, RawGrid_cols)
                    except Exception:
                        pass

            elif current_state == STATE_TRACKING:
                # 检查是否有重置指令
                if "$REMAP$" in rx_buf:
                    idx = rx_buf.find("$REMAP$")
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx != -1:
                        current_state = STATE_FIND_MAP
                        sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US_FINDMAP)
                        # 2026-06-02 补: exposure 切回 500 后,色块识别阈值跟之前不同,
                        # 不 skip 会拿到过渡帧导致 border 校验失败。
                        sensor.skip_frames(time=100)
                        map_corners = (list(cached_corners_fallback)
                                       if PREFER_CACHED_MAP_CORNERS and cached_corners_fallback is not None
                                       else None)
                        map_inner_corners = None
                        map_gray_corners = None
                        map_blue_outer_corners = None
                        map_history = []
                        best_map = ""
                        best_map_score = 0
                        current_map_score = 0
                        nomap_current_score = 0
                        nomap_best_score = 0
                        nomap_ready = False
                        committed_result_kind = ""
                        committed_map_payload = ""
                        last_car_neighbor_diag = ""
                        pending_check_target = None
                        active_track_target = None
                        tracking_pos_history = []
                        last_abs_log_msg = ""
                        last_abs_log_tick_ms = 0
                        last_car_status_flags = -1
                        last_car_status_tick_ms = 0
                        car_status_diag = create_car_status_diag()
                        abs_diag = create_abs_diag()
                        abs_was_flowing = False
                        abs_break_frame = 0
                        uart.write("CSTAT:0;NF:0;ST:0;SE:0\n")
                        push_abs_diag(ABS_DIAG_NONE, abs_diag)
                        # 解除粘性锁定并重置回退计数（保留缓存文件）
                        corners_locked = False
                        auto_locked_corners = None
                        locked_border_fail_streak = 0
                        auto_detect_fail_streak = 0
                        using_fallback_corners = False
                        corner_audit_seq += 1
                        pending_corner_audit = True
                        # 清滑动窗口状态 (退回 FIND_MAP, 下次进 TRACKING 重新锁定)
                        last_car_px = None
                        last_car_valid = False
                        recheck_track_stride = 0
                        last_recheck_roi = None
                        reset_abs_coordinate_filter()
                        uart.write("$REMAP_ACK$\n")
                        log_event("RESET", "REMAP requested by MCU. Switching to Find Map Mode.")
                        if ENABLE_LEVEL_TASK_VERIFY:
                            log_event("VERIFY", "Level-task verify remap from TRACKING; next REQ:MAP uses a fresh commit.")
                        rx_buf = rx_buf[end_idx+1:]
                        continue

                while "TRACK:" in rx_buf:
                    idx = rx_buf.find("TRACK:")
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx == -1:
                        break
                    payload = rx_buf[idx+6:end_idx]
                    try:
                        parts = payload.split(",")
                        track_r = int(parts[0])
                        track_c = int(parts[1])
                        active_track_target = (track_r, track_c)
                        tracking_pos_history = []
                        log_event("TRACK", "Start: (%d,%d)" % (track_r, track_c))
                    except Exception as e:
                        log_event("ERROR", "Parsing TRACK failed: %s" % str(e))
                    rx_buf = rx_buf[end_idx+1:]  # 2026-06-02 优化: 直接截到 end_idx 之后, 节省一次字符串拼接

                while "CHECK:" in rx_buf:
                    idx = rx_buf.find("CHECK:")
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx == -1:
                        break
                    payload = rx_buf[idx+6:end_idx]
                    try:
                        parts = payload.split(",")
                        check_r = int(parts[0])
                        check_c = int(parts[1])
                        pending_check_target = (check_r, check_c)
                        tracking_pos_history = []
                        log_event("CHECK", "Request: (%d,%d)" % (check_r, check_c))
                    except Exception as e:
                        log_event("ERROR", "Parsing CHECK failed: %s" % str(e))
                    rx_buf = rx_buf[end_idx+1:]  # 2026-06-02 优化: 直接截到 end_idx 之后, 节省一次字符串拼接

                while "$CHECK$" in rx_buf:
                    idx = rx_buf.find("$CHECK$")
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx == -1:
                        break
                    payload = rx_buf[idx+7:end_idx]
                    try:
                        parts = payload.split(",")
                        check_r = int(parts[0])
                        check_c = int(parts[1])
                        pending_check_target = (check_r, check_c)
                        tracking_pos_history = []
                        log_event("CHECK", "Legacy Request: (%d,%d)" % (check_r, check_c))
                    except Exception as e:
                        log_event("ERROR", "Parsing legacy CHECK failed: %s" % str(e))
                    rx_buf = rx_buf[end_idx+1:]  # 2026-06-02 优化: 直接截到 end_idx 之后, 节省一次字符串拼接

                while "CLEAR_TARGET" in rx_buf:
                    idx = rx_buf.find("CLEAR_TARGET")
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx == -1:
                        break
                    active_track_target = None
                    tracking_pos_history = []
                    log_event("TRACK", "Clear active target.")
                    rx_buf = rx_buf[end_idx+1:]  # 2026-06-02 优化: 直接截到 end_idx 之后, 节省一次字符串拼接

                while "$DONE$" in rx_buf:
                    idx = rx_buf.find("$DONE$")
                    end_idx = rx_buf.find("\n", idx)
                    if end_idx != -1:
                        pending_check_target = None
                        active_track_target = None
                        tracking_pos_history = []
                        log_event("CHECK", "Legacy Done. Waiting next request.")
                        rx_buf = rx_buf[end_idx+1:]  # 2026-06-02 优化: 直接截到 end_idx 之后, 节省一次字符串拼接
                    else:
                        break

                if len(rx_buf) > 256:
                    last_newline = rx_buf.rfind("\n")
                    if last_newline != -1:
                        rx_buf = rx_buf[last_newline+1:]
                    else:
                        rx_buf = rx_buf[-128:]

                # --- 移除 pending_check_target is None 时的 continue 拦截 ---
                # 让视觉端持续寻找小车，时刻维护 tracking_pos_history

                abs_sent = [False]
                break_reason = [-1]
                car_blob_rect = [None]
                car_green_blobs = []
                car_blue_blobs = []
                car_green_used_fallback = [False]
                car_blue_used_fallback = [False]
                car_px_out = [None]
                car_abs_out = [None]
                tracking_roi_out = [None]
                tracking_pos_history, pending_check_target, \
                last_abs_log_msg, last_abs_log_tick_ms, \
                last_car_status_flags, last_car_status_tick_ms = process_abs_tracking_frame(
                    img, map_corners, tracking_pos_history,
                    active_track_target, pending_check_target,
                    last_abs_log_msg, last_abs_log_tick_ms,
                    last_car_status_flags, last_car_status_tick_ms,
                    car_status_diag, abs_diag, frame_capture_ms,
                    True, abs_sent, break_reason,
                    car_blob_rect_out=car_blob_rect,
                    car_green_blobs_out=car_green_blobs,
                    car_blue_blobs_out=car_blue_blobs,
                    car_green_fallback_out=car_green_used_fallback,
                    car_blue_fallback_out=car_blue_used_fallback,
                    frame_count=frame_count,
                    car_px_out=car_px_out,
                    car_abs_out=car_abs_out,
                    tracking_roi_out=tracking_roi_out)

                if ENABLE_RECHECK_PIPELINE:
                    if abs_sent[0] and car_px_out[0] is not None and car_abs_out[0] is not None:
                        recheck_track_stride += 1
                        if recheck_track_stride >= RECHECK_EVERY:
                            recheck_track_stride = 0
                            recheck_roi, recheck_elements = scan_recheck_window(
                                img, map_corners, car_px_out[0], car_abs_out[0],
                                tracking_roi_out[0])
                            last_recheck_roi = recheck_roi
                            if recheck_roi is not None:
                                uart.write(build_recheck_output(recheck_elements))
                                print_recheck_elements(recheck_elements)
                                maybe_send_recheck_fps(recheck_fps_state)
                    else:
                        recheck_track_stride = 0
                        last_recheck_roi = None

                if abs_sent[0]:
                    abs_was_flowing = True
                    abs_break_frame = 0
                    abs_break_reason = 0
                elif abs_was_flowing:
                    abs_break_reason = break_reason[0] if break_reason[0] >= 0 else ABSBREAK_CAR_NOT_FOUND
                    uart.write("$ABSBREAK$:%d\n" % abs_break_reason)
                    log_event("ABSBREAK", "ABS flow break detected code=%d" % abs_break_reason)
                    abs_was_flowing = False
                    abs_break_frame = 1
                elif abs_break_frame > 0:
                    abs_break_frame += 1
                    if abs_break_frame % 10 == 0:
                        uart.write("$ABSBREAK$:%d\n" % abs_break_reason)

                if ENABLE_RECHECK_ROI_DRAW and last_recheck_roi:
                    img.draw_rectangle(last_recheck_roi,
                                       color=RECHECK_ROI_DRAW_COLOR,
                                       thickness=RECHECK_ROI_DRAW_THICKNESS)

                if ENABLE_DEBUG_DRAW:
                    if ENABLE_GRID_DRAW and map_corners and len(map_corners) == 4:
                        # draw_grid 绘制网格+行号列标; 封装 try 避免负坐标 draw_string 抛异常
                        try:
                            draw_grid(img, map_corners, RawGrid_rows, RawGrid_cols)
                        except Exception:
                            pass
                    draw_map_debug_overlays(
                        img,
                        map_gray_corners,
                        map_inner_corners,
                        map_blue_outer_corners,
                        map_corners
                    )
                    if ENABLE_CAR_BLOB_OUTLINE and car_blob_rect[0]:
                        rect = car_blob_rect[0]
                        img.draw_rectangle(rect[0], rect[1], rect[2], rect[3],
                                           color=CAR_BLOB_OUTLINE_COLOR, thickness=DRAW_CAR_BLOB_THICKNESS)
                    # 单独绘制小车蓝/绿原始色块轮廓 (诊断配对失败/色块漏检)
                    if ENABLE_CAR_RAW_BLOB_OUTLINE:
                        green_outline_color = (CAR_FALLBACK_BLOB_COLOR
                                               if car_green_used_fallback[0]
                                               else CAR_GREEN_BLOB_COLOR)
                        blue_outline_color = (CAR_FALLBACK_BLOB_COLOR
                                              if car_blue_used_fallback[0]
                                              else CAR_BLUE_BLOB_COLOR)
                        for b in car_green_blobs:
                            img.draw_rectangle(b.rect(), color=green_outline_color, thickness=CAR_RAW_BLOB_THICKNESS)
                        for b in car_blue_blobs:
                            img.draw_rectangle(b.rect(), color=blue_outline_color, thickness=CAR_RAW_BLOB_THICKNESS)

                if ENABLE_FPS_UART and FPS_SEND_EVERY > 0 and frame_count % FPS_SEND_EVERY == 0:
                    uart.write("FPS:%.1f\n" % clock.fps())

            # Heartbeat: 跨 STATE_FIND_MAP / STATE_TRACKING 两种状态,
            # 每 HEARTBEAT_EVERY 帧固定发一次 ALIVE。配合 FPS, 给串口日志
            # 一个"OpenART 端还活着"的最底线证据。一旦 ALIVE 序列断掉,
            # 就能立刻把卡死范围缩到 "上一条 ALIVE 之后 → 当前" 的区间。
            if HEARTBEAT_EVERY > 0 and frame_count % HEARTBEAT_EVERY == 0:
                uart.write("ALIVE:%d;FPS:%.1f\n" % (frame_count, clock.fps()))

        except Exception as e:
            err_msg = "ERR:%.80s" % str(e)
            uart.write(err_msg + "\n")
            print(err_msg)  # IDE 串口也可见, 方便定位 TRACKING 静默异常
            time.sleep_ms(100)
