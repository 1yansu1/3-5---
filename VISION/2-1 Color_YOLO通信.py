"""
YOLO 颜色/物料检测 + 目标筛选 + 串口发送（比赛用）

比赛给的识别串填在 TARGETS 里，例如 "231"：识别顺序就是 2 -> 3 -> 1。
每一轮只认当前数字开头的物料，其余物料画灰框（可关），一眼就能看出
"该找的那几个在不在、模型有没有漏看"。

每帧把本轮目标里置信度最高的那个框的中心坐标，通过 UART4(A21/A22) 发给 STM32：
    检测到   ->  "320,240\n"
    没检测到 ->  "0,0\n"
接线：A21(UART4_TX) -> STM32 PD9(USART3_RX)，A22(UART4_RX) <- PD8(USART3_TX)，
GND 必须共地。STM32 那边的解析在 HARDWARE/USART/maixcam.c。

反向接收（STM32 -> 摄像头）：
    001_OK -> 第 3～13 步完成，切到 TARGETS 的第 2 个数字，回 "T<数字>\n"
    002_OK -> 第 14～24 步完成，切到 TARGETS 的第 3 个数字，回 "T<数字>\n"
收到后显示在屏幕左上角第四行（RX:001_OK / RX:002_OK）。
摄像头只把当前这一轮数字的物料坐标发出去，其余物料画灰框。
"""
from maix import camera, display, image, nn, app, time, uart, pinmap, err
import time as pytime      # 标准库的 time，只用来算发送间隔

# ==================== 可调参数 ====================
BOX_THICK = 4            # 目标物料框线宽，想更粗就加大
FONT_SCALE = 1.5         # 文字大小
FONT_THICK = 2           # 文字粗细
CENTER_CROSS_SIZE = 8    # 中心十字线半臂长(像素)
CENTER_CROSS_THICK = 3   # 中心十字线线宽
SHOW_FPS = True          # 画面左上角显示帧数

# ==================== 串口（发给 STM32F407） ====================
UART_DEVICE = "/dev/ttyS4"      # MaixCAM2: A21/A22 对应 UART4
UART_BAUD   = 115200            # 必须和 STM32 的 MAIXCAM_BAUD 一致

# 发送间隔(ms)。0 = 每帧都发；STM32 处理不过来就调大（50 = 最快 20 次/秒）。
# 坐标本来就是"最新一帧"的，降低频率不影响对位。
SEND_INTERVAL_MS = 0

# -------------------- 只认指定的物料 --------------------
# 比赛给的识别串填这里，例如 "231"：识别顺序就是 2 -> 3 -> 1。
# 模型里的标签是 1_red 2_yellow 3_blue 4_green 5_black 6_light，开头的数字就是物料编号。
# 每收到一次 STM32 的 OK 就切到下一个数字；填 "" 就是全都认，平时调试用。
TARGETS = "231"

# 没被选中的物料画不画：
#   True  = 画灰框（能确认模型看到了它、只是本轮不要它，方便核对有没有漏看）
#   False = 完全不画（画面最干净）
DRAW_NON_TARGET = True
NON_TARGET_THICK = 2     # 灰框线宽，比目标框细，一眼区分

# 粗加工区放置对位：找画面里的三个圆
# 两套检测，哪套认出得多就用哪套：
#   1) YOLO：模型里 7_one_01 / 8_two_02 / 9_there_03 三类，不看是哪个类别，
#      只要给了框就当成"一个圆"（模型经常把数字认错，但框还在）。
#   2) 黑圆环团块：白底黑圆环，直接用黑色阈值 find_blobs 找（完全不依赖模型）。
# 场上三个圆固定左中右排，按画面 x 排序：左边=1、中间=2、右边=3。
# 每帧一行 "Cx1,y1,x2,y2,x3,y3"；缺的发 CIRCLE_MISS。
RING_LABELS = ('7_', '8_', '9_')
CIRCLE_MISS = 30000      # 没找到圆时的占位值（坐标是绝对像素，640x480 不会到 3 万）

# 黑圆环的 LAB 阈值：L 小 = 黑，A/B 接近中性（白底黑环实测可从这个范围开始微调）
RING_THRESH    = [(0, 45, -25, 25, -25, 25)]
RING_MIN_AREA  = 150     # 团块最小面积（像素），比这小的是噪点/数字笔画
RING_ASPECT_LO = 0.6     # 宽高比的上下限：圆环接近正方形（斜看是椭圆，放到 1.7）
RING_ASPECT_HI = 1.7


def to_rgb(img):
    """find_blobs 要 RGB888；摄像头格式不是的话每帧转一份（只在兜底时才调）"""
    if not NEED_RGB888:
        return img
    try:
        return img.to_format(image.Format.FMT_RGB888)
    except Exception:
        try:
            return img.convert(image.Format.FMT_RGB888)
        except Exception:
            return img


def _blob_box(b):
    """兼容 blob.x 和 blob.x() 两种写法，返回 (x, y, w, h)"""
    try:
        x = b.x() if callable(b.x) else b.x
        y = b.y() if callable(b.y) else b.y
        w = b.w() if callable(b.w) else b.w
        h = b.h() if callable(b.h) else b.h
        return (int(x), int(y), int(w), int(h))
    except Exception:
        return None


def _pack3(boxes):
    """把按 x 排好的框补成 3 个槽位（缺的补 None）"""
    out = list(boxes[:3])
    while len(out) < 3:
        out.append(None)
    return out


def find_yolo_circles(objs, labels):
    """YOLO 找圆（不看数字类别）。
    返回 [(x,y,w,h) 或 None] × 3，按 x 从左到右。"""
    boxes = []
    for obj in objs:
        if labels[obj.class_id][:2] in RING_LABELS:
            if (obj.w >= 8) and (obj.h >= 8):     # 只丢掉明显是噪点的框
                boxes.append((int(obj.x), int(obj.y), int(obj.w), int(obj.h)))

    # 同一个圆的多个同心框（大框套小框、中心重合）按中心归组
    groups = []
    for b in boxes:
        bcx = b[0] + b[2] / 2.0
        bcy = b[1] + b[3] / 2.0
        hit = None
        for g in groups:
            gx = sum(o[0] + o[2] / 2.0 for o in g) / len(g)
            gy = sum(o[1] + o[3] / 2.0 for o in g) / len(g)
            tol = 0.4 * min(b[2], min(o[2] for o in g))
            if (abs(bcx - gx) < tol) and (abs(bcy - gy) < tol):
                hit = g
                break
        if hit is None:
            groups.append([b])
        else:
            hit.append(b)

    # 每个圆取面积最大的框（最外圈）
    rings = [max(g, key=lambda o: o[2] * o[3]) for g in groups]

    # 误检太多：先按面积取最大的三个，再按 x 排
    if len(rings) > 3:
        rings.sort(key=lambda o: o[2] * o[3], reverse=True)
        rings = rings[:3]

    rings.sort(key=lambda o: o[0] + o[2] / 2.0)
    return _pack3(rings)


_blob_err_shown = False


def find_blob_rings(img):
    """不靠模型：白底黑圆环用黑色阈值直接找团块，取最大的三个方框。
    返回 [(x,y,w,h) 或 None] × 3，按 x 从左到右。"""
    global _blob_err_shown
    try:
        blobs = img.find_blobs(RING_THRESH,
                               area_threshold = RING_MIN_AREA,
                               pixels_threshold = RING_MIN_AREA,
                               merge = True, margin = 10)
    except Exception as e:
        if not _blob_err_shown:
            print(f"find_blobs 不可用: {e}")
            _blob_err_shown = True
        return [None, None, None]

    boxes = []
    for b in blobs:
        r = _blob_box(b)
        if r is None:
            continue
        bw, bh = r[2], r[3]
        if (bw < 20) or (bh < 20):
            continue
        ar = bw / float(bh)
        if (ar < RING_ASPECT_LO) or (ar > RING_ASPECT_HI):
            continue
        boxes.append(r)

    # 最多三个，取面积最大的（圆环比数字、杂点大得多）
    boxes.sort(key=lambda o: o[2] * o[3], reverse=True)
    boxes = boxes[:3]

    # 三个圆在画面上大小应该差不多；差太多说明混进了别的东西，宁可不认
    if len(boxes) == 3:
        areas = sorted(o[2] * o[3] for o in boxes)
        if areas[2] > areas[0] * 2.5:
            return [None, None, None]

    boxes.sort(key=lambda o: o[0] + o[2] / 2.0)
    return _pack3(boxes)


# ==================== 三个圆的稳定性 ====================
# YOLO 和黑圆环团块检测每帧可能交替命中，哪套圆多就用哪套的话，
# 三个绿框会整体跳一下；这里让检测源连续多帧更好才切换。
# 圆心再做一阶低通，短暂丢检保持几帧，粗加工区对位会稳很多。
RING_SWITCH_FRAMES = 5      # 另一套检测连续这么多帧更好才切换过去
RING_SMOOTH_ALPHA  = 0.50   # 圆心坐标低通：新值权重
RING_GATE_PX       = 45     # 圆心单帧位移超过它就不做低通，直接跟过去
RING_HOLD_FRAMES   = 3      # 某个圆短暂丢检时保持上一帧坐标的帧数

ring_sm         = [None, None, None]   # 每个圆上一次的 (cx, cy, w, h)
ring_miss       = [0, 0, 0]
ring_src_cur    = 'Y'                   # 'Y' = YOLO，'B' = 黑圆环团块
ring_src_streak = 0


def ring_reset():
    global ring_sm, ring_miss, ring_src_cur, ring_src_streak
    ring_sm = [None, None, None]
    ring_miss = [0, 0, 0]
    ring_src_cur = 'Y'
    ring_src_streak = 0


def rings_smooth(rings):
    """三个圆坐标低通 + 短暂丢检保持。返回平滑后的 [(x,y,w,h) 或 None] × 3。"""
    global ring_sm, ring_miss

    out = [None, None, None]
    for i in range(3):
        r = rings[i]
        if r is None:
            ring_miss[i] += 1
            if (ring_sm[i] is not None) and (ring_miss[i] <= RING_HOLD_FRAMES):
                cx, cy, w, h = ring_sm[i]
                out[i] = (int(cx - w / 2.0), int(cy - h / 2.0), int(w), int(h))
            else:
                ring_sm[i] = None
            continue

        ring_miss[i] = 0
        cx = r[0] + r[2] / 2.0
        cy = r[1] + r[3] / 2.0
        w = float(r[2])
        h = float(r[3])

        if ring_sm[i] is not None:
            lcx, lcy, lw, lh = ring_sm[i]
            dx = cx - lcx
            dy = cy - lcy
            if (dx * dx + dy * dy) <= (RING_GATE_PX * RING_GATE_PX):
                a = RING_SMOOTH_ALPHA
                cx = a * cx + (1.0 - a) * lcx
                cy = a * cy + (1.0 - a) * lcy
                w = a * w + (1.0 - a) * lw
                h = a * h + (1.0 - a) * lh

        ring_sm[i] = (cx, cy, w, h)
        out[i] = (int(cx - w / 2.0), int(cy - h / 2.0), int(w), int(h))

    return out


# 非目标框的颜色。固件里不一定带现成的灰色常量，用 from_rgb 现构造；
# 万一这个固件没有 from_rgb，退回白色——只影响观感，不影响识别
try:
    NON_TARGET_COLOR = image.Color.from_rgb(128, 128, 128)
except AttributeError:
    NON_TARGET_COLOR = image.COLOR_WHITE

# ==================== 目标解析 ====================
# "231" -> 识别顺序 2 -> 3 -> 1。
# 每次收到 STM32 的 001_OK / 002_OK 就切到下一个数字；
# 只认 current_digit 这一种物料，其他物料（包括后面轮次的数字）画灰框。
TARGET_DIGITS = [c for c in TARGETS if c.isdigit()]
target_idx = 0
current_digit = TARGET_DIGITS[0] if TARGET_DIGITS else ""

# 对位模式（STM32 控制）：
#   STM32 在"小车纠正位置"之前发 "ALL" -> align_mode = True，画面里所有物料都算目标，
#   这样车还没对好位时，先看到哪个就按哪个对位，不会被 TARGETS 的顺序挡住。
#   STM32 对好位后发 "GO" -> align_mode = False，恢复按 TARGETS 的识别顺序工作。
align_mode = False

# 找圆模式（STM32 控制）：
#   到粗加工区停车后发 "RING"   -> ring_mode = True，开始找三个圆并发 C 坐标
#   对位完成 / 离开粗加工区发 "RING_OFF" -> ring_mode = False
# 原料区抓物料时 ring_mode 一直是 False：不做圆检测、不画圆框，完全不干扰物块识别
ring_mode = False


def match_prefix(label):
    """对位阶段（align_mode）所有物料都算目标；否则只认当前这一轮的数字。
    标签形如 1_red / 2_yellow，开头"数字_"就是物料编号。
    粗加工区的三个圆（7/8/9）永远不算物料，免得被当成抓取对位目标。"""
    if label[:2] in RING_LABELS:
        return None
    if align_mode:               # 对位阶段：全都认
        return label[:2]
    if not TARGET_DIGITS:        # 没填目标 = 全都认
        return label[:2]
    prefix = f'{current_digit}_'
    return prefix if label.startswith(prefix) else None


# ==================== 物料框跟踪 / 坐标稳定 ====================
# 原来每帧独立按"置信度最高 / 离画面中心最近"选框，两个同类物料分数
# 一高一低，红框就在它们之间来回跳，STM32 收到的坐标也跟着跳，
# 对位永远判不了"停稳"。这里加一个轻量跟踪器：
#   1) 锁定后优先跟上一帧位置最近的框，不再按分数重新选；
#   2) 新目标要连续出现 TRACK_CONFIRM_FRAMES 帧才允许切换过去；
#   3) 短暂丢检保持上一帧坐标，超过 TRACK_LOST_FRAMES 帧才发 0,0；
#   4) 锁定后的坐标做一阶低通，画出来的框和发出去的坐标都更稳。
TRACK_GATE_PX        = 90     # 候选中心离上一帧目标超过它就不算同一个物体
TRACK_CONFIRM_FRAMES = 3      # 新目标连续出现这么多帧才锁定
TRACK_LOST_FRAMES    = 4      # 连续丢检这么多帧才发 0,0
TRACK_SMOOTH_ALPHA   = 0.45   # 坐标低通：新值权重，越小越稳、越大越跟手
TRACK_RESET_PX       = 45     # 单帧位移超过它就直接跟过去，避免拖影

track_ok    = False
track_x     = 0.0
track_y     = 0.0
track_w     = 0.0
track_h     = 0.0
track_score = 0.0
track_label = ''
track_lost  = 0
cand_x      = 0.0
cand_y      = 0.0
cand_n      = 0


def track_reset():
    """切换目标数字 / ALL / GO / SET / RING 时调用，别带着旧目标的锁定。"""
    global track_ok, track_lost, cand_n
    track_ok = False
    track_lost = 0
    cand_n = 0


def track_update(cands, align):
    """cands: [(cx, cy, w, h, score, label), ...]
    返回锁定目标 (x, y, w, h, score, label)（坐标已平滑），没有则 None。"""
    global track_ok, track_x, track_y, track_w, track_h, track_score, track_label
    global track_lost, cand_x, cand_y, cand_n

    # 1) 已锁定：优先跟上一帧位置最近的框，不按分数重新选
    if track_ok:
        best = None
        best_d2 = float(TRACK_GATE_PX * TRACK_GATE_PX)
        for c in cands:
            dx = c[0] - track_x
            dy = c[1] - track_y
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best = c

        if best is not None:
            track_lost = 0
            cand_n = 0
            dx = best[0] - track_x
            dy = best[1] - track_y
            if (dx * dx + dy * dy) > (TRACK_RESET_PX * TRACK_RESET_PX):
                # 真的走了很远：直接跟过去，不然低通会拖出一段残影
                track_x = float(best[0])
                track_y = float(best[1])
                track_w = float(best[2])
                track_h = float(best[3])
            else:
                a = TRACK_SMOOTH_ALPHA
                track_x = a * best[0] + (1.0 - a) * track_x
                track_y = a * best[1] + (1.0 - a) * track_y
                track_w = a * best[2] + (1.0 - a) * track_w
                track_h = a * best[3] + (1.0 - a) * track_h
            track_score = best[4]
            track_label = best[5]
            return (track_x, track_y, track_w, track_h, track_score, track_label)

        # 2) 附近没有：短暂丢检先保持上一帧，丢太久才解锁
        track_lost += 1
        if track_lost <= TRACK_LOST_FRAMES:
            return (track_x, track_y, track_w, track_h, track_score, track_label)
        track_ok = False

    # 3) 未锁定 / 丢太久：按当前模式选一个候选
    if not cands:
        cand_n = 0
        return None

    if align:
        # 对位模式：离画面中心最近的物料（和原来的规则一致）
        pick = min(cands, key=lambda c: (c[0] - img_w // 2) ** 2 +
                                         (c[1] - img_h // 2) ** 2)
    else:
        # 正常模式：当前数字里置信度最高的
        pick = max(cands, key=lambda c: c[4])

    # 新目标连续几帧都在同一位置附近才锁定，防止在两个物料之间跳
    dx = pick[0] - cand_x
    dy = pick[1] - cand_y
    if (cand_n > 0) and ((dx * dx + dy * dy) <= (TRACK_GATE_PX * TRACK_GATE_PX)):
        cand_n += 1
    else:
        cand_n = 1
        cand_x = float(pick[0])
        cand_y = float(pick[1])

    if cand_n < TRACK_CONFIRM_FRAMES:
        return None

    track_ok = True
    track_lost = 0
    cand_n = 0
    track_x = float(pick[0])
    track_y = float(pick[1])
    track_w = float(pick[2])
    track_h = float(pick[3])
    track_score = pick[4]
    track_label = pick[5]
    return (track_x, track_y, track_w, track_h, track_score, track_label)


detector = nn.YOLO11(model="/root/yolo11/color_shuzi_YOLO_2/model_10384.mud", dual_buff = True)

# 启动先把模型里的类别打出来，标签名和 TARGETS 对不上时一眼能看出来
print(f"模型类别({len(detector.labels)}): {', '.join(detector.labels)}")
print(f"本轮目标: {TARGETS.strip() or '全部'}")
if TARGET_DIGITS:
    print(f"识别顺序: {' -> '.join(TARGET_DIGITS)}，当前: {current_digit}")
if TARGETS.strip() and not TARGET_DIGITS:
    # 比如误填成 "red"：不报错也能跑，但会变成"全部认"，屏幕上那行也会把看到的所有类别列出来
    print(f"[警告] TARGETS='{TARGETS}' 里没有数字，已按'全部认'处理，检查是不是填错了")

img_w = detector.input_width()
img_h = detector.input_height()
cam = camera.Camera(img_w, img_h, detector.input_format())
# find_blobs 要 RGB888；摄像头格式不是的话每帧转一份（只在不是 RGB888 时才有开销）
NEED_RGB888 = (detector.input_format() != image.Format.FMT_RGB888)
disp = display.Display()

print("[2-1] 串口发送版 2026-11-10（目标跟踪）")

# ---------- 串口初始化：先把 A21/A22 映射成 UART4 的 TX/RX，再打开串口 ----------
# 失败也继续跑识别，只是不发坐标：屏幕上会显示 TX:INIT FAIL，
# 终端里打印具体原因，比整个程序崩掉、画面定格好排查。
uart_ok = False
try:
    err.check_raise(pinmap.set_pin_function("A21", "UART4_TX"),
                    "Failed set pin A21 function to UART4_TX")
    err.check_raise(pinmap.set_pin_function("A22", "UART4_RX"),
                    "Failed set pin A22 function to UART4_RX")
    serial = uart.UART(UART_DEVICE, UART_BAUD)
    uart_ok = True
    print(f"UART ready: {UART_DEVICE} @ {UART_BAUD} baud")
except Exception as e:
    serial = None
    print(f"[ERROR] UART init failed: {e}")
    print("  检查 A21/A22 是否被别的功能占用；识别照常，只是不发坐标")

last_send_ms = 0.0      # 上次发送时刻(ms)，配合 SEND_INTERVAL_MS 限速
last_tx_str = "TX:--" if uart_ok else "TX:INIT FAIL"   # 画在屏幕上方便对拍

rx_buf = b""            # STM32 发来的字节先攒在这里，凑够一行再解析
last_rx_str = "--"      # 最近收到的一整行，画在屏幕上


def poll_uart_rx():
    """非阻塞收串口：把收到的字节攒成行，返回最新一整行（没有就返回 None）。
    timeout=0 表示没数据立即返回，不会卡住视频循环。"""
    global rx_buf
    if serial is None:
        return None
    data = serial.read(timeout=0)
    if data:
        rx_buf += bytes(data)
        if len(rx_buf) > 256:
            rx_buf = rx_buf[-256:]     # 只留最近一段，防止一直没换行时越攒越大
    if b"\n" in rx_buf:
        line, rx_buf = rx_buf.split(b"\n", 1)
        return line.decode("utf-8", "ignore").strip()
    return None


def handle_stm32_msg(line):
    """处理 STM32 发来的一整行。
    "ALL" -> 进入对位模式，所有物料都算目标；
    "GO"  -> 退出对位模式，恢复按 TARGETS 顺序识别；
    001_OK / 002_OK -> 上一段动作完成，切换到 TARGETS 里的下一个数字，
                       并回一行 T<数字> 告诉 STM32 已经切好。"""
    global target_idx, current_digit, last_rx_str, align_mode, ring_mode, TARGETS, TARGET_DIGITS

    last_rx_str = line

    if line == "RING":
        ring_mode = True
        ring_reset()
        track_reset()
        print("STM32: RING -> 开始找三个圆")
        return
    if line == "RING_OFF":
        ring_mode = False
        ring_reset()
        track_reset()
        print("STM32: RING_OFF -> 停止找圆")
        return

    if line.startswith("SET"):
        # STM32 从二维码里解析出的一批物料顺序，例如 SET452 -> 4 -> 5 -> 2
        digits = ''.join(c for c in line[3:] if c.isdigit())
        if digits:
            TARGETS = digits
            TARGET_DIGITS = list(digits)
            target_idx = 0
            current_digit = TARGET_DIGITS[0]
            track_reset()
            print(f"STM32: SET -> 识别顺序 {TARGETS}，当前 {current_digit}")
        return

    if line == "ALL":
        align_mode = True
        track_reset()
        print("STM32: ALL -> 对位模式（识别全部物料）")
        return
    if line == "GO":
        align_mode = False
        track_reset()
        # 告诉 STM32：已经切回按顺序识别了，当前目标是哪个数字。
        # STM32 收到 T 后才会开始抓，避免还没切过来就动手、抓的顺序不对。
        if (serial is not None) and TARGET_DIGITS:
            serial.write_str(f"T{current_digit}\n")
        print(f"STM32: GO -> 按目标顺序识别，当前 {current_digit}")
        return

    if line == "001_OK":
        new_idx = 1
    elif line == "002_OK":
        new_idx = 2
    else:
        return

    if not TARGET_DIGITS:
        return

    if new_idx >= len(TARGET_DIGITS):
        new_idx = len(TARGET_DIGITS) - 1

    target_idx = new_idx
    current_digit = TARGET_DIGITS[target_idx]
    track_reset()

    if serial is not None:
        serial.write_str(f"T{current_digit}\n")

    print(f"STM32: {line} -> 当前目标 {current_digit}")

# 行高跟着字号走，用来算文字该往上/往下让多少，免得贴边被切掉
TEXT_H = int(18 * FONT_SCALE)

_text_thick_ok = True    # 固件不支持 thickness 参数时置 False，只探测一次

def draw_text(img, x, y, s, color):
    """画文字。部分固件的 draw_string 没有 thickness 参数，探测失败后退回普通粗细。"""
    global _text_thick_ok
    if _text_thick_ok:
        try:
            img.draw_string(x, y, s, color, FONT_SCALE, FONT_THICK)
            return
        except TypeError:
            _text_thick_ok = False
    img.draw_string(x, y, s, color, FONT_SCALE)

time.fps_start()   # 手动设帧率起点，避免第一帧算出个离谱的值

while not app.need_exit():
    # 先处理 STM32 发来的 001_OK / 002_OK，让这一帧就用新的目标数字去筛
    rx_line = poll_uart_rx()
    if rx_line:
        handle_stm32_msg(rx_line)

    img = cam.read()
    # 置信度 0.6：低置信度的框大多是认错的，会把圆/物料认串。
    # 代价是离得特别近、物块被裁掉一部分时可能检不出来（对位最后靠兜底逻辑）。
    objs = detector.detect(img, conf_th = 0.6, iou_th = 0.45)
    seen = set()   # 这一帧看到了哪几个目标前缀，用来在左上角提示"要的物料是不是都在画面里"
    best = None    # 发给 STM32 的那个目标：(sx, sy, score)，坐标已平滑；None = 没有

    # ---------- 粗加工区放置对位：三个圆（发绝对像素坐标，视觉中心 = 画面正中） ----------
    # 只有 STM32 发 "RING" 进来（车到了粗加工区）才做。原料区抓物料时 ring_mode = False，
    # 整段跳过：不占算力、不画多余的框，也不会把物块误当圆来回干扰抓取。
    circle_vals = [CIRCLE_MISS] * 6
    ring_src = '-'
    ring_pts = [None, None, None]
    ring_txt = '---'

    if ring_mode:
        # 不看数字类别，只看"这是不是一个圆"，按 x 排序：左=1、中=2、右=3。
        # 缺哪个就发 30000（STM32 那边中间圆有效才做位置对位，两边圆有效才做水平对位）。
        rings_yolo = find_yolo_circles(objs, detector.labels)
        n_yolo = sum(1 for b in rings_yolo if b is not None)

        # YOLO 没认全：用黑圆环团块检测兜底（白底黑环，不经过模型）。
        # 这里【不再降低 YOLO 的置信度】——降到 0.2 会到处乱认框，宁可换一套检测。
        # 当前锁定在团块检测时也要继续算，方便 YOLO 恢复后切回去。
        rings_blob = [None, None, None]
        n_blob = 0
        if (n_yolo < 3) or (ring_src_cur == 'B'):
            rings_blob = find_blob_rings(to_rgb(img))
            n_blob = sum(1 for b in rings_blob if b is not None)

        # 检测源防抖：两套检测每帧交替命中时，三个绿框会整体跳。
        # 当前源明显更差（少 2 个以上，或者一个都没认到）就立即切；
        # 只是略好一点时，另一套要连续 RING_SWITCH_FRAMES 帧更好才切。
        prefer = 'Y' if (n_yolo >= n_blob) else 'B'
        cur_n = n_yolo if (ring_src_cur == 'Y') else n_blob
        other_n = n_blob if (ring_src_cur == 'Y') else n_yolo
        if (other_n > cur_n) and (((other_n - cur_n) >= 2) or (cur_n == 0)):
            ring_src_cur = prefer
            ring_src_streak = 0
            # 换检测源了：不要把上一套的圆心当成"短暂丢检"继续保持
            ring_sm[0] = ring_sm[1] = ring_sm[2] = None
            ring_miss[0] = ring_miss[1] = ring_miss[2] = 0
        elif prefer != ring_src_cur:
            ring_src_streak += 1
            if ring_src_streak >= RING_SWITCH_FRAMES:
                ring_src_cur = prefer
                ring_src_streak = 0
                ring_sm[0] = ring_sm[1] = ring_sm[2] = None
                ring_miss[0] = ring_miss[1] = ring_miss[2] = 0
        else:
            ring_src_streak = 0

        if ring_src_cur == 'Y':
            rings = rings_yolo
            n_ring = n_yolo
            ring_src = 'Y'
        else:
            rings = rings_blob
            n_ring = n_blob
            ring_src = 'B'

        # 三个圆在桌面上不动：圆心低通 + 短暂丢检保持，绿框和 C 坐标都更稳
        rings = rings_smooth(rings)

        ring_ctr = [None, None, None]
        for i, r in enumerate(rings):
            if r is None:
                continue
            rx, ry, rw, rh = r
            bx = rx + rw // 2
            bcy = ry + rh // 2
            ring_ctr[i] = (bx, bcy)
            # 三个圆统一发【框中心】。以前两边圆发"下边中心"，只要两个框的
            # 大小差几个像素，两点连线就是斜的——车会照着这条斜线去转，
            # 转完反而真的歪了。圆心的位置比框边稳得多。
            by = bcy
            ring_pts[i] = (bx, by)
            circle_vals[i * 2] = bx
            circle_vals[i * 2 + 1] = by
            img.draw_rect(rx, ry, rw, rh, image.COLOR_GREEN, 3)

        # 中间圆漏检、两边都在：用两边圆心的中点顶替（三个圆对称等距，中点就是圆心）
        if (ring_pts[1] is None) and (ring_ctr[0] is not None) and (ring_ctr[2] is not None):
            mx = (ring_ctr[0][0] + ring_ctr[2][0]) // 2
            my = (ring_ctr[0][1] + ring_ctr[2][1]) // 2
            ring_pts[1] = (mx, my)
            circle_vals[2] = mx
            circle_vals[3] = my

        if (ring_pts[0] is not None) and (ring_pts[2] is not None):
            img.draw_line(ring_pts[0][0], ring_pts[0][1],
                          ring_pts[2][0], ring_pts[2][1],
                          color = image.COLOR_GREEN, thickness = 2)
        if ring_pts[1] is not None:
            # 中间圆圆心画红十字：对好位时它应该压在画面正中间 (320,240)
            img.draw_line(ring_pts[1][0] - 9, ring_pts[1][1],
                          ring_pts[1][0] + 9, ring_pts[1][1],
                          color = image.COLOR_RED, thickness = 2)
            img.draw_line(ring_pts[1][0], ring_pts[1][1] - 9,
                          ring_pts[1][0], ring_pts[1][1] + 9,
                          color = image.COLOR_RED, thickness = 2)

        # 屏幕左上角显示这一帧认到了哪几个圆（1/2/3，没认到显示 -），方便排查
        ring_txt = ''.join((str(i + 1) if ring_pts[i] is not None else '-')
                           for i in range(3))

    # ---------- 收集本轮候选，统一交给跟踪器选一个稳定目标 ----------
    targets = []   # (cx, cy, w, h, score, label, low)
    for obj in objs:
        label = detector.labels[obj.class_id]
        # 三个圆上面已经单独画过了，这里跳过，否则灰框会盖住绿框
        if label[:2] in RING_LABELS:
            continue
        hit = match_prefix(label)

        # ---------- 不是本轮目标：画灰框（或直接跳过），不画十字和坐标 ----------
        if hit is None:
            if not DRAW_NON_TARGET:
                continue
            img.draw_rect(obj.x, obj.y, obj.w, obj.h,
                          color = NON_TARGET_COLOR, thickness = NON_TARGET_THICK)
            draw_text(img, obj.x, max(0, obj.y - TEXT_H),
                      f'{label} {obj.score:.2f}', NON_TARGET_COLOR)
            continue

        seen.add(hit)
        cx = obj.x + obj.w // 2
        cy = obj.y + obj.h // 2
        targets.append((cx, cy, obj.w, obj.h, obj.score, label, False))

    # ---------- 兜底：近处物块被裁掉一部分，置信度会掉到 0.6 以下 ----------
    # 没有 0.6 候选时，只对【当前目标数字这一类】放宽到 0.35 再找一次。
    # 低置信度框也交给跟踪器：已锁定的目标不会因为新框分数低就被抢走。
    if (not targets) and (not align_mode) and TARGET_DIGITS:
        for obj in detector.detect(img, conf_th = 0.35, iou_th = 0.45):
            label = detector.labels[obj.class_id]
            if label[:2] in RING_LABELS:
                continue
            if not label.startswith(f'{current_digit}_'):
                continue
            cx = obj.x + obj.w // 2
            cy = obj.y + obj.h // 2
            targets.append((cx, cy, obj.w, obj.h, obj.score, label, True))

    # ---------- 跟踪选目标：锁定后不再每帧按分数重选 ----------
    sel = track_update(targets, align_mode)

    if sel is not None:
        sx, sy, sw, sh, sscore, slabel = sel
        sx_i = int(round(sx))
        sy_i = int(round(sy))
        sw_i = int(round(sw))
        sh_i = int(round(sh))
        x0 = sx_i - sw_i // 2
        y0 = sy_i - sh_i // 2

        # 锁定目标：粗红框 + 中心十字 + 坐标
        img.draw_rect(x0, y0, sw_i, sh_i, image.COLOR_RED, BOX_THICK)
        img.draw_line(sx_i - CENTER_CROSS_SIZE, sy_i, sx_i + CENTER_CROSS_SIZE, sy_i,
                      color = image.COLOR_GREEN, thickness = CENTER_CROSS_THICK)
        img.draw_line(sx_i, sy_i - CENTER_CROSS_SIZE, sx_i, sy_i + CENTER_CROSS_SIZE,
                      color = image.COLOR_GREEN, thickness = CENTER_CROSS_THICK)
        draw_text(img, x0, max(0, y0 - TEXT_H),
                  f'{slabel}: {sscore:.2f}', image.COLOR_RED)
        ty = y0 + sh_i + 4
        if ty > img_h - TEXT_H:
            ty = img_h - TEXT_H
        draw_text(img, x0, ty, f'({sx_i},{sy_i})', image.COLOR_GREEN)

        best = (sx_i, sy_i, sscore)

    # 其他候选画细蓝框：还能看到模型检出了哪些，但不会和锁定框混在一起
    for t in targets:
        if sel is not None:
            if (abs(t[0] - sel[0]) < 20) and (abs(t[1] - sel[1]) < 20):
                continue
        tx = t[0] - t[2] // 2
        ty = t[1] - t[3] // 2
        img.draw_rect(tx, ty, t[2], t[3], image.COLOR_BLUE, 2)
        draw_text(img, tx, max(0, ty - TEXT_H),
                  f'{t[5]} {t[4]:.2f}' + (' LOW' if t[6] else ''),
                  image.COLOR_BLUE)

    # ---------- 串口发送：有目标发 "x,y"，没目标发 "0,0"，都以 \n 结尾 ----------
    if serial is not None:
        now_ms = pytime.monotonic() * 1000.0
        if SEND_INTERVAL_MS <= 0 or now_ms - last_send_ms >= SEND_INTERVAL_MS:
            last_send_ms = now_ms
            # 三个圆的框中心（缺的为 CIRCLE_MISS）：粗加工区放置对位用；非 RING 模式 STM32 直接忽略
            serial.write_str("C%d,%d,%d,%d,%d,%d\n" % tuple(circle_vals))
            if best is None:
                serial.write_str("0,0\n")
                last_tx_str = "TX:0,0 (no target)"
            else:
                serial.write_str(f"{best[0]},{best[1]}\n")
                last_tx_str = f"TX:{best[0]},{best[1]}"

    # 左上角：第一行帧数，第二行本轮目标和"已见"（核对是不是全在画面里了），
    # 第三行最近一次串口发送，第四行最近一次从 STM32 收到的消息。
    # 都画在最后，有框压在左上角时也盖得住
    fps = time.fps()
    if SHOW_FPS:
        draw_text(img, 2, 2, f'{fps:.1f}FPS', image.COLOR_BLUE)
    if TARGETS.strip():     # 填了目标才画这行（空着 = 全部认，没什么好提示的）
        seen_txt = ' '.join(sorted(seen)) if seen else '无'
        mode_txt = 'ALL' if align_mode else current_digit
        draw_text(img, 2, 2 + TEXT_H,
                  f'目标 {TARGETS}  当前 {mode_txt}  已见 {seen_txt}',
                  image.COLOR_BLUE)
    draw_text(img, 2, 2 + 2 * TEXT_H, last_tx_str, image.COLOR_GREEN)
    draw_text(img, 2, 2 + 3 * TEXT_H, f'RX:{last_rx_str}', image.COLOR_GREEN)
    draw_text(img, 2, 2 + 4 * TEXT_H, f'圆{ring_src}:{ring_txt}', image.COLOR_GREEN)

    disp.show(img)
