# ============================================================
# K230 视觉总程序
#   上电待命，由 STM32 请求本次起点识别
#
# ============================================================
#  主控 -> K230（ASCII 行，\n 结尾）
#    START <id>    识别一次起点，id 为 8 位十六进制请求号
#    TRA<n>    颜色识别，n = 1红 / 2蓝 / 3绿
#              例: TRA1 / TRA2 / TRA3
#    MADUO<n>  码垛识别，n = 1红 / 2蓝 / 3绿
#              例: MADUO1 / MADUO2 / MADUO3
#    YOLO      红色靶圆识别（保留原串口命令）
#    TUEN      转盘微调（同时识别红/绿/蓝三色）
#    STOP      停止当前识别
#
#  K230 -> 主控
#    READY
#    ZONE <id> LEFT      2 号，白边上有黑字
#    ZONE <id> RIGHT     1 号，白边空白
#    ZONE <id> UNKNOWN   超时或相机异常
#    ---- 颜色识别（TRA）每帧输出 ----
#    COLOR <n> MOVE <dx_mm> <dy_mm> <STOP|MOVING>
#    ---- 码垛识别（MADUO）每帧输出 ----
#    COLOR <n> MOVE <dx_mm> <dy_mm>
#    ---- 靶圆识别（YOLO）单次输出 ----
#    MOVE <dx_mm> <dy_mm>
#    ---- 转盘微调（TUEN）----
#    COLOR <n> MOVE <dx_mm> <dy_mm> STOP
#    NO_TARGET
#
#  模式切换规则：收到新命令时，当前模块立即停止，再执行新命令
#
#  方向约定：
#    dx_mm > 0 向右 | < 0 向左
#    dy_mm > 0 向后 | < 0 向前
# ============================================================
import time
from media.sensor import *
from media.display import *
from media.media import *
from machine import UART
import _thread
import image

# ============================================================
# UART1（需先配置 FPIOA 引脚）
#   主控四针排线接在 UART1：TX=GPIO9  RX=GPIO10
# ============================================================
from machine import FPIOA

UART1_TX_GPIO = 9
UART1_RX_GPIO = 10

fpioa = FPIOA()
fpioa.set_function(UART1_TX_GPIO, FPIOA.UART1_TXD)
fpioa.set_function(UART1_RX_GPIO, FPIOA.UART1_RXD)

UART_ID = UART.UART1
UART_BAUD = 115200
uart = UART(UART_ID, baudrate=UART_BAUD)
print("UART%d @%d TX=%d RX=%d" % (UART_ID, UART_BAUD, UART1_TX_GPIO, UART1_RX_GPIO))

# 命令队列
CMD = [None]
CMD_LOCK = _thread.allocate_lock()

# ============================================================
# 颜色识别参数（640×480）
# ============================================================
TRA_W = 640
TRA_H = 480
TRA_CX = 318
TRA_CY = 289
TRA_PX2MM_X = 0.4968
TRA_PX2MM_Y = 0.4968
BLOB_AREA_MIN = 3000
STILL_TOL_PX = 3
STILL_FRAMES = 5
LOST_FRAMES = 3

# LAB 阈值：索引 0=红 1=绿 2=蓝
THRESHOLDS = [
    (8, 56, 81, 20, 31, -76),     # 红
    (0, 71, -45, -16, 32, -12),   # 绿
    (39, 16, 29, -36, -64, -29),  # 蓝
]
CODE_TO_IDX = {1: 0, 2: 2, 3: 1}   # 赛事编号 -> 索引（红1 蓝2 绿3）
IDX_TO_CODE = {0: 1, 1: 3, 2: 2}   # 索引 -> 赛事编号

# ============================================================
# 靶圆识别参数（320×320）
# ============================================================
# 可见轮子在左右下角，中间地面保留。坐标以 320×320 画面为基准。
WHEEL_MASKS = ((0, 276, 100, 44), (206, 272, 114, 48))
RED_TARGET = (8, 75, 22, 110, 3, 95)  # LAB
TARGET_COLORS = ((1, RED_TARGET), (2, THRESHOLDS[2]), (3, THRESHOLDS[1]))
YOLO_S = 320
# 滑块离地 274.84 mm，直径 50 mm 的圆盘位于夹爪正下方。
# 320×320 连采 12 帧，圆心 (157,177)，外接框宽高中位数 60×108。
YOLO_CX = 157
YOLO_CY = 177
YOLO_PX2MM_X = 50.0 / 60
YOLO_PX2MM_Y = 50.0 / 108
CENTER_JITTER_PX = 5
CENTER_STABLE_MS = 1000
CENTER_SEARCH_TIMEOUT_MS = 3000
COARSE_CONFIRM_FRAMES = 2
CENTER_OUTLIER_FRAMES = 3

# ============================================================
# 启停判断参数
# ============================================================
BLACK_THRESHOLD = (0, 40, -20, 20, -20, 20)   # 黑色 LAB 阈值
WHITE_THRESHOLD = (55, 100, -20, 20, -20, 20)
BLACK_ROI = (42, 154, 368, 120)               # 640×480 画面中的“创源启明”区域
BLACK_WARMUP = 10                             # 等待自动曝光稳定
BLACK_CONFIRM = 5
ZONE_TIMEOUT_MS = 8000                       # STM32 在 10 秒时结束等待


# ============================================================
# 串口
# ============================================================
def send(text):
    try:
        uart.write(text + "\n")
    except Exception:
        pass
    print("TX:", text)


def uart_rx_task():
    buf = b""
    discard = False
    while True:
        try:
            ch = uart.read(1)
            if not ch:
                time.sleep_ms(2)
                continue
            if ch in (b"\n", b"\r"):
                line = "" if discard else buf.decode().strip().upper()
                buf = b""
                discard = False
                if not line:
                    continue
                with CMD_LOCK:
                    CMD[0] = line
            elif not discard:
                if len(buf) >= 24 or not 32 <= ch[0] <= 126:
                    discard = True
                else:
                    buf += ch
        except Exception:
            time.sleep(0.01)


_thread.start_new_thread(uart_rx_task, ())


# ============================================================
# 传感器 / 显示
# ============================================================
sensor = None
sensor_mode = None
display_ready = False


def sensor_open(width, height, pixformat):
    global sensor, sensor_mode, display_ready
    mode = (width, height, pixformat)
    if sensor is not None and sensor_mode == mode:
        return
    if sensor is not None:
        sensor_close()

    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=width, height=height)
    sensor.set_pixformat(pixformat)
    if not display_ready:
        Display.init(Display.VIRT, to_ide=True)
        MediaManager.init()
        display_ready = True
    sensor.run()
    sensor_mode = mode
    print("SENSOR %dx%d ok" % (width, height))


def sensor_close():
    global sensor, sensor_mode
    try:
        if sensor is not None:
            sensor.stop()
            time.sleep(0.2)
    except Exception:
        pass
    sensor = None
    sensor_mode = None


def masked_snapshot():
    img = sensor.snapshot()
    width, height = img.width(), img.height()
    for x, y, w, h in WHEEL_MASKS:
        x0, y0 = x * width // YOLO_S, y * height // YOLO_S
        x1 = ((x + w) * width + YOLO_S - 1) // YOLO_S
        y1 = ((y + h) * height + YOLO_S - 1) // YOLO_S
        img.draw_rectangle(x0, y0, x1 - x0, y1 - y0, color=(0, 0, 0), fill=True)
    return img


def draw_fps(img, fps):
    img.draw_string_advanced(0, 0, 24, "FPS %.1f" % fps, color=(255, 255, 255))


def take_command():
    """取出主控命令（没有则 None）"""
    with CMD_LOCK:
        c = CMD[0]
        CMD[0] = None
    return c


# ============================================================
# 启停判断（每个 START 都重新取帧）
#   在白边内统计黑字和白底的像素占比，连续确认后上报一次
# ============================================================
def mask_fraction(img, threshold):
    # 在副本上二值化，亮度直方图的高亮桶即命中阈值的像素占比。
    mask = img.copy(roi=BLACK_ROI)
    mask.binary([threshold])
    return mask.get_histogram(bins=2).l_bins()[1]


def start_zone(black, white):
    if black >= 0.20 and white >= 0.30:
        return 2
    if black <= 0.05 and white >= 0.70:
        return 1
    return 0


def run_black_once(request_id):
    candidate = 0
    streak = 0
    warmup = BLACK_WARMUP
    x, y, w, h = BLACK_ROI
    started = time.ticks_ms()
    answer = "UNKNOWN"
    try:
        sensor_open(TRA_W, TRA_H, Sensor.RGB565)
        while time.ticks_diff(time.ticks_ms(), started) < ZONE_TIMEOUT_MS:
            with CMD_LOCK:
                if CMD[0] is not None:
                    return  # 主循环处理待执行命令，包括 STOP
            img = masked_snapshot()
            if warmup:
                warmup -= 1
                continue

            black = mask_fraction(img, BLACK_THRESHOLD)
            white = mask_fraction(img, WHITE_THRESHOLD)
            zone = start_zone(black, white)
            if zone != candidate:
                candidate = zone
                streak = 0
            if zone:
                streak += 1

            label = "ZONE %d  B %.1f%%  W %.1f%%  %d/%d" % (
                zone, black * 100, white * 100, streak, BLACK_CONFIRM)
            img.draw_rectangle(x, y, w, h, color=(0, 255, 0), thickness=2)
            img.draw_string_advanced(0, 0, 24, label, color=(255, 255, 0))
            Display.show_image(img)
            if streak >= BLACK_CONFIRM:
                print(label)
                answer = "LEFT" if zone == 2 else "RIGHT"
                break
    except Exception as exc:
        print("ZONE error", exc)
        sensor_close()
    with CMD_LOCK:
        if CMD[0] is None:
            send("ZONE %s %s" % (request_id, answer))


# ============================================================
# 颜色识别（持续输出，直到 STOP / 换命令）
# ============================================================
def run_tra(color_code):
    """color_code: 1红 2蓝 3绿"""
    if color_code not in CODE_TO_IDX:
        send("BAD_COLOR")
        return

    band = THRESHOLDS[CODE_TO_IDX[color_code]]
    l_center = (band[0] + band[1]) // 2
    a_center = (band[2] + band[3]) // 2
    b_center = (band[4] + band[5]) // 2
    try:
        rgb = image.lab_to_rgb((l_center, a_center, b_center))
    except Exception:
        rgb = (255, 255, 255)

    sensor_open(TRA_W, TRA_H, Sensor.RGB565)
    send("OK TRA%d" % color_code)

    clock = time.clock()
    last_cx = last_cy = -1
    still = 0
    lost = 0
    last_lost_emit = 0

    while True:
        new_cmd = take_command()
        if new_cmd is not None:
            if new_cmd == ("TRA%d" % color_code):
                continue
            # 收到新命令：先停当前，把命令交给主循环
            send("SWITCH")
            sensor_close()
            return new_cmd

        clock.tick()
        img = masked_snapshot()
        blobs = img.find_blobs([band], area_threshold=BLOB_AREA_MIN, merge=True)
        if not blobs:
            lost += 1
            still = 0
            if lost >= LOST_FRAMES and (time.time() - last_lost_emit) > 0.3:
                send("NO_TARGET")
                last_lost_emit = time.time()
            draw_fps(img, clock.fps())
            Display.show_image(img)
            continue

        lost = 0
        best = None
        for b in blobs:
            if best is None or b[2] * b[3] > best[2] * best[3]:
                best = b

        x, y, w, h = best[0], best[1], best[2], best[3]
        cx, cy = best[5], best[6]

        if last_cx >= 0:
            if abs(cx - last_cx) <= STILL_TOL_PX and abs(cy - last_cy) <= STILL_TOL_PX:
                still += 1
            else:
                still = 0
        last_cx, last_cy = cx, cy
        tag = "STOP" if still >= STILL_FRAMES else "MOVING"

        dx_mm = (cx - TRA_CX) * TRA_PX2MM_X
        dy_mm = (cy - TRA_CY) * TRA_PX2MM_Y

        img.draw_rectangle(x, y, w, h, color=rgb, thickness=2)
        L = 10
        img.draw_line(cx - L, cy, cx + L, cy, color=(255, 255, 255), thickness=1)
        img.draw_line(cx, cy - L, cx, cy + L, color=(255, 255, 255), thickness=1)
        img.draw_cross(TRA_CX, TRA_CY, color=(255, 255, 0), thickness=1)
        img.draw_string_advanced(x, y - 24, 18,
                                 "%+.0f,%+.0fmm %s" % (dx_mm, dy_mm, tag),
                                 color=(255, 255, 255))

        send("COLOR %d MOVE %.1f %.1f %s" % (color_code, dx_mm, dy_mm, tag))

        draw_fps(img, clock.fps())
        Display.show_image(img)


# ============================================================
# 转盘微调（同时检测三色，停稳时输出）
# ============================================================
def run_tuen():
    rgb_cache = {}
    for i in range(3):
        b = THRESHOLDS[i]
        try:
            rgb_cache[i] = image.lab_to_rgb(((b[0] + b[1]) // 2,
                                             (b[2] + b[3]) // 2,
                                             (b[4] + b[5]) // 2))
        except Exception:
            rgb_cache[i] = (255, 255, 255)

    sensor_open(TRA_W, TRA_H, Sensor.RGB565)
    send("OK TUEN")

    clock = time.clock()
    # {idx: [last_cx, last_cy, still, lost]}
    st = {0: [-1, -1, 0, 0], 1: [-1, -1, 0, 0], 2: [-1, -1, 0, 0]}
    sent_this_frame = False

    while True:
        new_cmd = take_command()
        if new_cmd is not None:
            # 收到新命令：先停当前，把命令交给主循环
            send("SWITCH")
            sensor_close()
            return new_cmd

        clock.tick()
        img = masked_snapshot()
        best_candidates = []

        for idx in range(3):
            blobs = img.find_blobs([THRESHOLDS[idx]],
                                   area_threshold=BLOB_AREA_MIN,
                                   merge=True)
            s = st[idx]
            if not blobs:
                s[3] += 1
                s[2] = 0
                continue
            s[3] = 0
            best = None
            for b in blobs:
                if best is None or b[2] * b[3] > best[2] * best[3]:
                    best = b
            x, y, w, h = best[0], best[1], best[2], best[3]
            cx, cy = best[5], best[6]

            if s[0] >= 0:
                if abs(cx - s[0]) <= STILL_TOL_PX and abs(cy - s[1]) <= STILL_TOL_PX:
                    s[2] += 1
                else:
                    s[2] = 0
            s[0], s[1] = cx, cy

            img.draw_rectangle(x, y, w, h, color=rgb_cache[idx], thickness=2)
            L = 10
            img.draw_line(cx - L, cy, cx + L, cy, color=(255, 255, 255), thickness=1)
            img.draw_line(cx, cy - L, cx, cy + L, color=(255, 255, 255), thickness=1)

            if s[2] >= STILL_FRAMES:
                best_candidates.append((w * h, idx, cx, cy, w, h))

        img.draw_cross(TRA_CX, TRA_CY, color=(255, 255, 0), thickness=1)

        if best_candidates:
            _, idx, cx, cy, w, h = max(best_candidates)
            dx_mm = (cx - TRA_CX) * TRA_PX2MM_X
            dy_mm = (cy - TRA_CY) * TRA_PX2MM_Y
            code = IDX_TO_CODE[idx]
            send("COLOR %d MOVE %.1f %.1f STOP" % (code, dx_mm, dy_mm))
            img.draw_string_advanced(int(cx - w / 2), int(cy - h / 2) - 26, 18,
                                     "#%d %+.0f,%+.0fmm" % (code, dx_mm, dy_mm),
                                     color=(255, 255, 255))
            sent_this_frame = True
        else:
            sent_this_frame = False

        draw_fps(img, clock.fps())
        Display.show_image(img)


# ============================================================
# 靶圆识别（识别一次，输出两个数字）
# ============================================================
def target_blobs(img, complete):
    best = None
    best_error = None
    best_color = 0
    for color, threshold in TARGET_COLORS:
        blobs = img.find_blobs([threshold], x_stride=1, y_stride=1,
                               pixels_threshold=300, area_threshold=400, merge=False)
        for blob in blobs:
            x, y, w, h = blob.rect()
            cx, cy = blob.cx(), blob.cy()
            if w < 16 or h < 16:
                continue
            if any(mx <= cx < mx + mw and my <= cy < my + mh
                   for mx, my, mw, mh in WHEEL_MASKS):
                continue
            clipped = x == 0 or y == 0 or x + w >= img.width() or y + h >= img.height()
            if complete:
                if clipped or min(w, h) < 0.38 * max(w, h):
                    continue
                if not 0.63 <= blob.density() <= 0.90:
                    continue
                if abs(cx - (x + w / 2)) > 0.10 * w or abs(cy - (y + h / 2)) > 0.10 * h:
                    continue
            elif not clipped and blob.density() > 0.95:
                continue
            error = (cx - YOLO_CX) ** 2 + (cy - YOLO_CY) ** 2
            if best is None or error < best_error:
                best, best_error, best_color = blob, error, color
    return best, best_color


def measure_target():
    switching = sensor_mode != (YOLO_S, YOLO_S, Sensor.RGB565)
    sensor_open(YOLO_S, YOLO_S, Sensor.RGB565)
    # 切换分辨率后等待曝光稳定，后续复测时清掉停稳前的缓冲帧。
    for _ in range(14 if switching else 4):
        sensor.snapshot()

    anchor = None
    stable_since = None
    stable_frames = 0
    outlier_frames = 0
    stable_cx = []
    stable_cy = []
    search_started = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), search_started) < CENTER_SEARCH_TIMEOUT_MS:
        img = masked_snapshot()
        blob, color = target_blobs(img, True)
        complete = blob is not None
        if not complete:
            blob, color = target_blobs(img, False)
        if blob is None:
            anchor = None
            stable_since = None
            stable_frames = 0
            outlier_frames = 0
            stable_cx = []
            stable_cy = []
            Display.show_image(img)
            continue

        cx, cy = blob.cx(), blob.cy()
        x, y, w, h = blob.rect()
        current = (color, complete)
        stable = (anchor is not None and current == anchor[:2] and
                  abs(cx - anchor[2]) <= CENTER_JITTER_PX and
                  abs(cy - anchor[3]) <= CENTER_JITTER_PX)
        if not stable:
            outlier_frames += 1
            kind_changed = anchor is None or current != anchor[:2]
            if kind_changed or outlier_frames >= CENTER_OUTLIER_FRAMES:
                anchor = (color, complete, cx, cy, x, y, w, h)
                stable_since = time.ticks_ms()
                stable_frames = 1
                outlier_frames = 0
                stable_cx = [cx]
                stable_cy = [cy]
        else:
            stable_frames += 1
            outlier_frames = 0
            stable_cx.append(cx)
            stable_cy.append(cy)
            if len(stable_cx) > 5:
                stable_cx.pop(0)
                stable_cy.pop(0)

        ready = (stable and complete and
                 time.ticks_diff(time.ticks_ms(), stable_since) >= CENTER_STABLE_MS)
        if not complete and stable and stable_frames >= COARSE_CONFIRM_FRAMES:
            ready = True
        if ready:
            median_cx = sorted(stable_cx)[len(stable_cx) // 2]
            median_cy = sorted(stable_cy)[len(stable_cy) // 2]
            img.draw_rectangle(x, y, w, h, color=(0, 255, 0), thickness=2)
            img.draw_cross(median_cx, median_cy, color=(0, 255, 0), thickness=2)
            img.draw_cross(YOLO_CX, YOLO_CY, color=(255, 255, 0), thickness=1)
            Display.show_image(img)
            return anchor[0], anchor[1], median_cx, median_cy, anchor[6], anchor[7]

        img.draw_rectangle(x, y, w, h, color=(255, 255, 0), thickness=2)
        img.draw_cross(YOLO_CX, YOLO_CY, color=(255, 255, 0), thickness=1)
        Display.show_image(img)
    return None


def run_yolo():
    try:
        target = measure_target()
    except Exception as exc:
        print("Circle camera error", exc)
        sensor_close()
        send("ERR_MODEL")
        return

    with CMD_LOCK:
        if CMD[0] is not None:
            return
    if target is None:
        send("NO_TARGET")
        return
    color, complete, cx, cy, w, h = target
    dx_mm = (cx - YOLO_CX) * YOLO_PX2MM_X
    dy_mm = (cy - YOLO_CY) * YOLO_PX2MM_Y
    send("%s %d %.1f %.1f" % ("CENTER" if complete else "COARSE",
                               color, dx_mm, dy_mm))
    send("INFO color=%d complete=%d cx=%d cy=%d w=%d h=%d" %
         (color, complete, cx, cy, w, h))


# ============================================================
# 主循环（扁平，避免递归）
# 各模块收到新命令时 return 命令字符串，由主循环处理
# ============================================================
def main_loop():
    while True:
        cmd = take_command()
        if cmd is None:
            time.sleep_ms(5)
            continue

        if cmd.startswith("START "):
            request_id = cmd[6:]
            if len(request_id) == 8 and all(c in "0123456789ABCDEF" for c in request_id):
                run_black_once(request_id)
            else:
                send("BAD_CMD")

        elif cmd.startswith("TRA"):
            try:
                code = int(cmd[3:])
            except Exception:
                send("BAD_CMD")
                continue
            nxt = run_tra(code)
            if nxt:
                with CMD_LOCK:
                    CMD[0] = nxt

        elif cmd.startswith("MADUO"):
            try:
                code = int(cmd[5:])
            except Exception:
                send("BAD_CMD")
                continue
            nxt = run_maduo(code)
            if nxt:
                with CMD_LOCK:
                    CMD[0] = nxt

        elif cmd == "YOLO":
            run_yolo()

        elif cmd == "TUEN":
            nxt = run_tuen()
            if nxt:
                with CMD_LOCK:
                    CMD[0] = nxt

        elif cmd == "STOP":
            send("OK STOP")

        else:
            send("BAD_CMD")


# ============================================================
# 码垛识别（主控发 MADUO<n>，只检测该颜色，输出距离）
#   n = 1红 2蓝 3绿
# ============================================================
def run_maduo(color_code):
    if color_code not in CODE_TO_IDX:
        send("BAD_COLOR")
        return

    band = THRESHOLDS[CODE_TO_IDX[color_code]]
    l_center = (band[0] + band[1]) // 2
    a_center = (band[2] + band[3]) // 2
    b_center = (band[4] + band[5]) // 2
    try:
        rgb = image.lab_to_rgb((l_center, a_center, b_center))
    except Exception:
        rgb = (255, 255, 255)

    sensor_open(TRA_W, TRA_H, Sensor.RGB565)
    send("OK MADUO%d" % color_code)

    clock = time.clock()
    lost = 0
    last_lost_emit = 0

    while True:
        new_cmd = take_command()
        if new_cmd is not None:
            # 收到新命令：先停当前，把命令交给主循环
            send("SWITCH")
            sensor_close()
            return new_cmd

        clock.tick()
        img = masked_snapshot()
        blobs = img.find_blobs([band], area_threshold=BLOB_AREA_MIN, merge=True)
        if not blobs:
            lost += 1
            if lost >= LOST_FRAMES and (time.time() - last_lost_emit) > 0.3:
                send("NO_TARGET")
                last_lost_emit = time.time()
            draw_fps(img, clock.fps())
            Display.show_image(img)
            continue

        lost = 0
        best = None
        for b in blobs:
            if best is None or b[2] * b[3] > best[2] * best[3]:
                best = b

        x, y, w, h = best[0], best[1], best[2], best[3]
        cx, cy = best[5], best[6]

        dx_mm = (cx - TRA_CX) * TRA_PX2MM_X
        dy_mm = (cy - TRA_CY) * TRA_PX2MM_Y

        img.draw_rectangle(x, y, w, h, color=rgb, thickness=2)
        L = 10
        img.draw_line(cx - L, cy, cx + L, cy, color=(255, 255, 255), thickness=1)
        img.draw_line(cx, cy - L, cx, cy + L, color=(255, 255, 255), thickness=1)
        img.draw_cross(TRA_CX, TRA_CY, color=(255, 255, 0), thickness=1)
        img.draw_string_advanced(x, y - 26, 20,
                                 "%+.0f,%+.0fmm" % (dx_mm, dy_mm),
                                 color=(255, 255, 255))

        send("COLOR %d MOVE %.1f %.1f" % (color_code, dx_mm, dy_mm))

        draw_fps(img, clock.fps())
        Display.show_image(img)


# ============================================================
# 主流程
# ============================================================
print("READY  UART%d" % UART_ID)
send("READY")
send("CMD: START <id> ; TRA1/TRA2/TRA3 ; MADUO1/MADUO2/MADUO3 ; YOLO ; TUEN ; STOP")
main_loop()
