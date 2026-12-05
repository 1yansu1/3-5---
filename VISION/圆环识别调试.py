"""
YOLO 颜色/物料检测 + 目标筛选 + 串口发送（比赛用）

比赛给的识别串填在 TARGETS 里，例如 "231"：识别顺序就是 2 -> 3 -> 1。
每一轮只认当前数字开头的物料，其余物料画灰框（可关），一眼就能看出
"该找的那几个在不在、模型有没有漏看"。

每帧把本轮目标里置信度最高的那个框的中心坐标，通过 UART4(A21/A22) 发给 STM32：
    检测到   ->  "320,220\n"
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

# 识别置信度分两档，但只跑一次模型：
#   优先用 >= 0.60 的高置信度框；一个都没有时，才用 0.40~0.60 的低置信度框兜底。
# 这样既保留近处物块被裁掉时低置信度也能认出来，又不会一帧正常框、一帧 LOW 框来回跳。
DETECT_CONF_HIGH = 0.60
DETECT_CONF_LOW  = 0.40

# ==================== 串口（发给 STM32F407） ====================
UART_DEVICE = "/dev/ttyS4"      # MaixCAM2: A21/A22 对应 UART4
UART_BAUD   = 115200            # 必须和 STM32 的 MAIXCAM_BAUD 一致

# 发送间隔(ms)。0 = 每帧都发；STM32 处理不过来就调大（50 = 最快 20 次/秒）。
# 坐标本来就是"最新一帧"的，降低频率不影响对位。
SEND_INTERVAL_MS = 50      # 目标在动时每 50ms 发一次坐标（约 20Hz）
SEND_IDLE_INTERVAL_MS = 100  # 目标静止时 10Hz：抓取前停稳判断需要新帧，太慢会错过转台停位
SEND_ALIGN_IDLE_INTERVAL_MS = 50  # ALL 对位期间坐标没变也按 20Hz 发：STM32 停稳判断需要新帧，慢了会拖长 ALL->GO
RING_SEND_INTERVAL_MS = 100  # 圆环 C 行变化时 10Hz
RING_IDLE_INTERVAL_MS = 200  # 圆环坐标没变化时 5Hz
SEND_CHANGE_PX = 3         # 坐标变化超过这么多像素才算“动了”，立刻按 20Hz 发
UART_TX_ENABLE = True      # False = 完全不发串口，用来判断摄像头卡死是不是串口引起的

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
#   1) YOLO：模型里 class6 / class7 / class8 三类，不看是哪个类别，
#      只要给了框就当成"一个圆"（模型经常把数字认错，但框还在）。
#   2) 黑圆环团块：白底黑圆环，直接用黑色阈值 find_blobs 找（完全不依赖模型）。
# 场上三个圆固定左中右排，按画面 x 排序：左边=1、中间=2、右边=3。
# 每帧一行 "Cx1,y1,x2,y2,x3,y3"；缺的发 CIRCLE_MISS。
RING_CLASS_IDS = (6, 7, 8)  # 新模型：圆环 1/2/3 = class6/class7/class8（按 class_id 判断，不看标签名）
RING_YOLO_CONF = 0.50    # 圆环只认高置信度框：物料可以用 0.40 兜底，圆不要，否则切线乱跳
# 每个类别（class6/7/8）最多只保留一个圆环框。
# 注意：模型把两个不同的圆标成同一个 class 时，这里会少一个圆，
# 想对比效果就改成 False。
RING_ONE_PER_CLASS = True
CIRCLE_MISS = 30000      # 没找到圆时的占位值（坐标是绝对像素，640x480 不会到 3 万）

# 黑圆环的 LAB 阈值：L 小 = 黑，A/B 接近中性（白底黑环实测可从这个范围开始微调）
RING_THRESH    = [(0, 55, -25, 25, -25, 25)]
RING_THRESH_WIDE = [(0, 75, -22, 22, -22, 22)]   # 暗光下黑环偏灰：第一次找不到时用这个再找一遍
RING_MIN_AREA  = 120     # 团块最小面积（像素），比这小的是噪点/数字笔画
RING_ASPECT_LO = 0.6     # 宽高比的上下限：圆环接近正方形（斜看是椭圆，放到 1.7）
RING_ASPECT_HI = 1.7

# 圆环框的尺寸/形状上限：光线暗的时候，车轮、阴影、整片暗区也能满足
# “黑色 + 面积够大 + 宽高比合适”，这里再按尺寸和实心程度筛一遍。
RING_MAX_W      = 380     # 单个圆环框最大宽（像素）
RING_MAX_H      = 380     # 单个圆环框最大高（像素）
RING_MAX_AREA   = 150000   # 单个圆环框最大面积（像素^2）
RING_FILL_MAX   = 0.85    # 黑色团块填充率上限：圆环中间是空的，实心黑块/车轮接近 1.0
RING_BORDER_PX  = 3
RING_MID_EDGE_PX= 40      # 中间圆的框心离画面左右边这么近就丢掉：多半是左右圆被误认成中间圆       # 框贴到画面边缘就丢掉：贴边大团块基本是整片暗区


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


def _box_cx(b):
    return b[0] + b[2] / 2.0


def _box_cy(b):
    return b[1] + b[3] / 2.0


def _lr_too_close(slots):
    """1、3 号圆中心距小于 RING_LR_MIN_PX：多半是同一个圆被认成两个，按误识别处理。"""
    if (slots[0] is None) or (slots[2] is None):
        return False
    dx = _box_cx(slots[2]) - _box_cx(slots[0])
    dy = _box_cy(slots[2]) - _box_cy(slots[0])
    return (dx * dx + dy * dy) < (RING_LR_MIN_PX * RING_LR_MIN_PX)


def _assign_boxes_to_slots(boxes, hints=None):
    """把这一帧检到的圆放进固定的左/中/右三个槽位。

    以前是直接把按 x 排好的框压成 3 个位置：只要中间圆漏检，
    右边的圆就会顶到“中间”槽位，STM32 会把右边的圆当中心去纠，
    越纠越偏；等三个圆再出现，坐标和之前对不上，就容易一直对不准。

    这里优先按上一次的左/中/右位置就近匹配；两个框时再看间距和
    画面中心判断缺的是哪一个。左右都在、中间缺时，用两边圆心
    的中点补出中间（三个圆等距），这样短时漏检不会让对位中断。
    """
    global ring_slot_x

    slots = [None, None, None]
    if not boxes:
        return slots

    if hints is not None:
        pr = sorted(zip(boxes[:3], hints[:3]), key=lambda o: _box_cx(o[0]))
        bs = [q[0] for q in pr]
        hs = [q[1] for q in pr]
    else:
        bs = sorted(boxes[:3], key=_box_cx)
        hs = [None] * len(bs)
    cs = [_box_cx(b) for b in bs]

    # 三个都在：直接按 x 从左到右，顺便刷新历史位置
    if len(bs) >= 3:
        for i in range(3):
            slots[i] = bs[i]
            ring_slot_x[i] = cs[i]
        # 1、3 号圆隔得远；中心距不够多半是同一个圆被认成两个
        if _lr_too_close(slots):
            slots[0] = None
            slots[2] = None
            ring_slot_x[0] = None
            ring_slot_x[2] = None
        return slots

    # 两个框分别在画面左右两侧，并且中心距离至少 300 像素：
    # 才认为是左圆 + 右圆、中间漏检。距离不够时可能是左+中或中+右，
    # 不能硬补中点，交给下面的历史位置匹配。
    if ((len(bs) == 2) and
            (cs[0] < (img_w / 2.0 - 80.0)) and
            (cs[1] > (img_w / 2.0 + 80.0)) and
            ((cs[1] - cs[0]) >= RING_LR_MIN_PX)):
        slots[0] = bs[0]
        slots[2] = bs[1]
        ring_slot_x[0] = cs[0]
        ring_slot_x[2] = cs[1]
        mx = (cs[0] + cs[1]) / 2.0
        my = (_box_cy(bs[0]) + _box_cy(bs[1])) / 2.0
        w = (bs[0][2] + bs[1][2]) / 2.0
        h = (bs[0][3] + bs[1][3]) / 2.0
        slots[1] = (int(mx - w / 2.0), int(my - h / 2.0), int(w), int(h))
        ring_slot_x[1] = mx
        return slots

    # 先按历史槽位就近匹配
    known = [i for i in range(3) if ring_slot_x[i] is not None]
    used_b = [False] * len(bs)
    if known:
        pairs = []
        for bi, c in enumerate(cs):
            for si in known:
                pairs.append((abs(c - ring_slot_x[si]), bi, si))
        pairs.sort(key=lambda p: p[0])
        for d, bi, si in pairs:
            if used_b[bi] or (slots[si] is not None):
                continue
            if d <= RING_SLOT_GATE_PX:
                slots[si] = bs[bi]
                used_b[bi] = True

    rest = [bi for bi in range(len(bs)) if not used_b[bi]]
    free = [si for si in range(3) if slots[si] is None]

    # 两个都没匹配上：按间距判断是不是左右两边；否则按画面中心判断相邻的是哪两个
    if (len(rest) == 2) and (len(free) == 2):
        bi0, bi1 = rest[0], rest[1]
        b0, b1 = bs[bi0], bs[bi1]
        c0, c1 = cs[bi0], cs[bi1]
        mid = img_w / 2.0

        if (hs[bi0] is not None) and (hs[bi1] is not None) and            (hs[bi0] != hs[bi1]) and (hs[bi0] < hs[bi1]):
            # 类别提示的左右顺序一致：按类别放（相邻两个只看几何分不清谁在中间）
            slots[hs[bi0]], slots[hs[bi1]] = b0, b1
        elif (c1 - c0) >= RING_LR_MIN_PX:
            slots[0], slots[2] = b0, b1       # 左 + 右，中间漏检
        elif c1 < (mid - 40.0):
            slots[0], slots[1] = b0, b1       # 左 + 中
        elif c0 > (mid + 40.0):
            slots[1], slots[2] = b0, b1       # 中 + 右
        elif abs(c0 - mid) <= abs(c1 - mid):
            slots[0], slots[1] = b0, b1
        else:
            slots[1], slots[2] = b0, b1
        rest = []

    # 只剩一个框：按画面中心猜它是左/中/右
    for bi in rest:
        if not free:
            break
        b = bs[bi]
        c = cs[bi]
        if (len(free) == 3) and (hs[bi] is not None):
            si = hs[bi]          # 只有一个框时，类别是判断“是不是中间”的唯一信息
        elif len(free) == 3:
            if abs(c - img_w / 2.0) <= 100.0:
                si = 1
            elif c < img_w / 2.0:
                si = 0
            else:
                si = 2
        else:
            si = free[0]
        slots[si] = b
        free.remove(si)

    # 刷新这次真正分配到的槽位的历史位置
    for si in range(3):
        if slots[si] is not None:
            ring_slot_x[si] = _box_cx(slots[si])

    # 左右两个圆中心距太小：按误识别处理，丢掉左右两个槽
    if _lr_too_close(slots):
        slots[0] = None
        slots[2] = None
        ring_slot_x[0] = None
        ring_slot_x[2] = None

    # 左右都在、中间缺：三个圆等距，用两边中点补中间
    if (slots[1] is None) and (slots[0] is not None) and (slots[2] is not None):
        mx = (_box_cx(slots[0]) + _box_cx(slots[2])) / 2.0
        my = (_box_cy(slots[0]) + _box_cy(slots[2])) / 2.0
        w = (slots[0][2] + slots[2][2]) / 2.0
        h = (slots[0][3] + slots[2][3]) / 2.0
        slots[1] = (int(mx - w / 2.0), int(my - h / 2.0), int(w), int(h))
        ring_slot_x[1] = mx

    return slots



def _ring_unique_objs(objs):
    """同一个圆最多留一个框。

    模型经常同一个圆吐出多个框（同类重复，或者 class6+class7 套在同一个圆上），
    不合并的话会同时占掉两个槽位，车就会朝错误的位置纠。
    判重：中心距离小于较小框的 0.6 倍，或者两个框重叠（IoU）超过 0.3，
    就只保留置信度最高的那个。
    """
    ring_objs = [o for o in objs
                 if (o.class_id in RING_CLASS_IDS) and (o.score >= RING_YOLO_CONF)]
    ring_objs.sort(key=lambda o: o.score, reverse=True)

    uniq = []
    for o in ring_objs:
        dup = False
        for k in uniq:
            if (abs((o.x + o.w / 2.0) - (k.x + k.w / 2.0)) < (0.6 * min(o.w, k.w))) and \
               (abs((o.y + o.h / 2.0) - (k.y + k.h / 2.0)) < (0.6 * min(o.h, k.h))):
                dup = True
                break
            ix = max(0.0, min(o.x + o.w, k.x + k.w) - max(o.x, k.x))
            iy = max(0.0, min(o.y + o.h, k.y + k.h) - max(o.y, k.y))
            inter = ix * iy
            union = o.w * o.h + k.w * k.h - inter
            if (union > 0) and ((inter / union) > 0.3):
                dup = True
                break
        if not dup:
            uniq.append(o)

    # 每个类别最多留一个（同类别多个框只保留置信度最高的，uniq 已按分数降序）
    if RING_ONE_PER_CLASS:
        per = {}
        for o in uniq:
            prev = per.get(o.class_id)
            if (prev is None) or (o.score > prev.score):
                per[o.class_id] = o
        uniq = list(per.values())

    return uniq


def find_yolo_circles(objs):
    """圆环按【位置】归到左/中/右三个槽位。

    以前按 class_id 直接归位，但模型经常把 1 号圆认成 2 号圆（class7），
    车就会朝 1 号圆去纠，然后又纠正回来，来回摆。
    三个圆在物料板上是一条横排，位置关系比类别可靠：
      - 三个框：按 x 从左到右；
      - 两个框：间距够大（>= RING_LR_MIN_PX）就是左+右，中间用中点补；
                间距小说明是相邻两个，按历史位置 / 画面中心判断；
      - 一个框：按历史位置 / 画面中心判断是哪一个。
    和黑团块兜底共用同一套 _assign_boxes_to_slots。

    返回 [(x,y,w,h) 或 None] 固定 3 个位置。
    """
    # 同一个圆最多留一个框（同类重复 / class6+class7 套在同一个圆上）
    uniq = _ring_unique_objs(objs)

    boxes = []
    hints = []
    for o in uniq:
        # 实测圆环框：尺寸不会超过半屏，也不会小于 1/8 屏
        if (o.w < (img_w / 8.0)) or (o.h < (img_h / 8.0)):
            continue
        if (o.w > (img_w / 2.0)) or (o.h > (img_h / 2.0)):
            continue
        boxes.append((int(o.x), int(o.y), int(o.w), int(o.h)))
        hints.append(RING_CLASS_IDS.index(o.class_id))

    return _assign_boxes_to_slots(boxes, hints)


_blob_err_shown = False


def find_blob_rings(img):
    """不靠模型：白底黑圆环用黑色阈值直接找团块，取最大的三个方框。
    返回 [(x,y,w,h) 或 None] × 3，固定为左/中/右三个槽位。"""
    global _blob_err_shown
    try:
        blobs = img.find_blobs(RING_THRESH,
                               area_threshold = RING_MIN_AREA,
                               pixels_threshold = RING_MIN_AREA,
                               merge = True, margin = 10)
        if not blobs:
            # 光线暗时黑环发灰，用宽一点的阈值再找一次
            blobs = img.find_blobs(RING_THRESH_WIDE,
                                   area_threshold = RING_MIN_AREA,
                                   pixels_threshold = RING_MIN_AREA,
                                   merge = True, margin = 10)
    except Exception as e:
        if not _blob_err_shown:
            print(f"find_blobs 不可用: {e}")
            _blob_err_shown = True
        return [None, None, None]

    boxes = []
    try:
        img_w, img_h = img.w(), img.h()
    except Exception:
        img_w, img_h = 640, 480
    for b in blobs:
        r = _blob_box(b)
        if r is None:
            continue
        bw, bh = r[2], r[3]
        # 实测圆环框：不会超过半屏，也不会小于 1/8 屏
        if (bw < (img_w / 8.0)) or (bh < (img_h / 8.0)):
            continue
        if (bw > (img_w / 2.0)) or (bh > (img_h / 2.0)):
            continue
        ar = bw / float(bh)
        if (ar < RING_ASPECT_LO) or (ar > RING_ASPECT_HI):
            continue

        # 贴边：真圆环在画面里是完整的一块，贴边基本是大片暗区
        if (r[0] <= RING_BORDER_PX) or (r[1] <= RING_BORDER_PX) or \
           ((r[0] + bw) >= (img_w - RING_BORDER_PX)) or \
           ((r[1] + bh) >= (img_h - RING_BORDER_PX)):
            continue

        # 填充率：圆环中间是空的；车轮、阴影是实心的，接近 1.0
        try:
            if (b.pixels() / float(bw * bh)) > RING_FILL_MAX:
                continue
        except Exception:
            pass

        boxes.append(r)

    # 最多三个，取面积最大的（圆环比数字、杂点大得多）
    boxes.sort(key=lambda o: o[2] * o[3], reverse=True)
    boxes = boxes[:3]

    # 三个圆在画面上大小应该差不多；差太多说明混进了别的东西，宁可不认
    if len(boxes) == 3:
        areas = sorted(o[2] * o[3] for o in boxes)
        if areas[2] > areas[0] * 2.5:
            return [None, None, None]

    return _assign_boxes_to_slots(boxes)


# ==================== 三个圆的稳定性 ====================
# YOLO 和黑圆环团块检测每帧可能交替命中，哪套圆多就用哪套的话，
# 三个绿框会整体跳一下；这里让检测源连续多帧更好才切换。
# 圆心再做一阶低通，短暂丢检保持几帧，粗加工区对位会稳很多。
RING_SWITCH_FRAMES = 5      # 另一套检测连续这么多帧更好才切换过去
RING_SMOOTH_ALPHA  = 0.80   # 圆环坐标平滑权重，调大响应快，避免对位时用旧坐标
RING_GATE_PX       = 120    # 车在动时圆环位移会超过 45 像素，放宽到 120
RING_HOLD_FRAMES   = 2      # 某帧圆环缺失时最多保持 2 帧
RING_REJECT_FRAMES = 2      # 跳变超门限最多拒绝 2 帧
RING_BIG_JUMP_PX       = 250   # 超过这个的跳变几乎都是认错：对位时车一次只挪几毫米
RING_BIG_REJECT_FRAMES = 25
RING_REACQUIRE_MAX_PX      = 150   # 对位目标（中间圆）丢失后重新出现：位置离最后一次超过它就先不认
RING_REACQUIRE_REJECT_FRAMES = 10  # 连续这么多帧都在远处才接受新位置
RING_BLOB_INTERVAL_MS = 200  # 黑圆环团块兜底最多 5Hz：to_rgb + find_blobs 很吃 CPU，不能每帧跑
RING_BLOB_BLUR = 3        # 黑团块检测前中值滤波核大小（0 = 不滤波）
RING_BLOB_ENABLE = True      # False = 关掉黑色团块兜底，只用 YOLO 找圆（怀疑摄像头带不动时对比用）
RING_SLOT_GATE_PX = 160
RING_SLOT_MIN_GAP_PX = 150   # 相邻两个槽的圆心 x 至少要差这么多，否则是同一个圆被认成两种    # 已知槽位匹配门限：圆移动超过它就不按历史位置硬套
RING_LR_MIN_PX    = 450.0  # 1、3 号圆中心距至少 450 像素；小于它按误识别丢掉左右

# 对位目标：与 STM32 的 PLACE_TARGET_X/Y 保持一致（中间圆环应压到画面这个点）
RING_ALIGN_TX = 325
RING_ALIGN_TY = 229
last_blob_ms   = 0.0
last_rings_blob = [None, None, None]

ring_sm         = [None, None, None]   # 每个圆上一次的 (cx, cy, w, h)
ring_last       = [None, None, None]   # 每个圆最后一次有效的位置（丢检时不清）
ring_miss       = [0, 0, 0]
ring_out        = [0, 0, 0]            # 连续离群帧数
ring_src_cur    = 'Y'                   # 'Y' = YOLO，'B' = 黑圆环团块
ring_src_streak = 0
ring_slot_x     = [None, None, None]  # 左/中/右三个固定槽位上一次的圆心 x


def ring_reset():
    global ring_sm, ring_miss, ring_out, ring_src_cur, ring_src_streak, last_blob_ms, last_rings_blob, ring_slot_x, ring_last
    ring_sm = [None, None, None]
    ring_last = [None, None, None]
    ring_miss = [0, 0, 0]
    ring_out = [0, 0, 0]
    ring_src_cur = 'Y'
    ring_src_streak = 0
    last_blob_ms = 0.0
    last_rings_blob = [None, None, None]


def rings_smooth(rings):
    """三个圆坐标低通 + 短暂丢检保持 + 离群点抑制。

    中间圆（槽位 1）是车对位用的目标：它丢掉再被认到时，位置不能离
    最后一次太远，否则车会朝错误的位置纠。左右两个圆只用来算水平角，
    不做这个限制。
    返回平滑后的 [(x,y,w,h) 或 None] × 3。"""
    global ring_sm, ring_miss, ring_out, ring_last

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
                # 中间圆丢了：最后位置再保留一小段，继续报旧位置
                if (i == 1) and (ring_last[i] is not None) and \
                   (ring_miss[i] <= (RING_HOLD_FRAMES + RING_REACQUIRE_REJECT_FRAMES)):
                    cx, cy, w, h = ring_last[i]
                    out[i] = (int(cx - w / 2.0), int(cy - h / 2.0), int(w), int(h))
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
                ring_out[i] = 0
            else:
                ring_out[i] += 1
                if (dx * dx + dy * dy) > (RING_BIG_JUMP_PX * RING_BIG_JUMP_PX):
                    jump_limit = RING_BIG_REJECT_FRAMES
                else:
                    jump_limit = RING_REJECT_FRAMES

                if ring_out[i] <= jump_limit:
                    cx, cy, w, h = lcx, lcy, lw, lh
                else:
                    ring_out[i] = 0
        else:
            ring_out[i] = 0
            # 【只针对中间圆】丢失后重新出现：新位置不能离最后一次太远
            if (i == 1) and (ring_last[i] is not None):
                lcx, lcy, lw, lh = ring_last[i]
                dx = cx - lcx
                dy = cy - lcy
                if (dx * dx + dy * dy) > (RING_REACQUIRE_MAX_PX * RING_REACQUIRE_MAX_PX):
                    ring_out[i] += 1
                    if ring_out[i] <= RING_REACQUIRE_REJECT_FRAMES:
                        # 先不认这个新位置，继续报最后一次的位置
                        out[i] = (int(lcx - lw / 2.0), int(lcy - lh / 2.0), int(lw), int(lh))
                        continue
                    ring_out[i] = 0

        ring_sm[i] = (cx, cy, w, h)
        ring_last[i] = (cx, cy, w, h)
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
store_mid_mode = False   # True = 第二轮暂存区：只认 2 号物料对位，不纠方向

# 找圆模式（STM32 控制）：
#   到粗加工区停车后发 "RING"   -> ring_mode = True，开始找三个圆并发 C 坐标
#   对位完成 / 离开粗加工区发 "RING_OFF" -> ring_mode = False
# 调试版：不需要等 STM32 的 RING，开机就一直找圆
ring_mode = True


def match_prefix(label):
    """对位阶段（align_mode）所有物料都算目标；否则只认当前这一轮的数字。
    标签形如 1_red / 2_yellow，开头"数字_"就是物料编号。
    粗加工区的三个圆（class6/7/8）在调用前已经按 class_id 跳过。"""
    if align_mode:               # 对位阶段：全都认
        return label[:2]
    if not TARGET_DIGITS:        # 没填目标 = 全都认
        return label[:2]
    prefix = f'{current_digit}_'
    return prefix if label.startswith(prefix) else None


def keep_best_per_class(objs):
    """同一类别只保留置信度最高的一个框。

    模型对同一个物块偶尔会吐出多个同类框（框套框、重复检测），
    以前会全部画出来、再按离画面中心挑一个。现在先按 class_id 去重，
    每个类型最多留一个，保留 score 最高的那个。
    """
    best = {}
    keep = []
    for obj in objs:
        # 圆环不能按类别去重：模型经常把 1/2/3 号圆标成同一个 class，
        # 按类去重会把其它圆直接删掉（3 号圆一出、1 号圆就“消失”就是这个原因）。
        # 圆环交给 find_yolo_circles 按位置去重（中心重合才删）。
        if obj.class_id in RING_CLASS_IDS:
            keep.append(obj)
            continue
        old = best.get(obj.class_id)
        if (old is None) or (obj.score > old.score):
            best[obj.class_id] = obj
    return list(best.values()) + keep


detector = nn.YOLO11(model="/root/yolo11/color_shuzi_YOLO_4/model_11589.mud", dual_buff = True)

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

print("[2-1] 圆环识别调试版 2026-11-25")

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
last_tx_xy = None       # 上次发出去的物料坐标 (x,y)
last_tx_c  = None       # 上次发出去的圆环 6 个坐标
last_tx_str = "TX:--" if uart_ok else "TX:INIT FAIL"   # 画在屏幕上方便对拍

rx_buf = b""            # STM32 发来的字节先攒在这里，凑够一行再解析
last_rx_str = "--"      # 最近收到的一整行，画在屏幕上


def uart_write(s):
    """串口写失败不要崩掉整个视觉程序，打印一次继续跑。"""
    if (serial is None) or (not UART_TX_ENABLE):
        return
    try:
        serial.write_str(s)
    except Exception as e:
        print(f"[UART TX] {e}")


def poll_uart_rx():
    """非阻塞收串口：把收到的字节攒成行，返回最新一整行（没有就返回 None）。
    timeout=0 表示没数据立即返回，不会卡住视频循环。"""
    global rx_buf
    if serial is None:
        return None
    try:
        data = serial.read(timeout=0)
        if data:
            rx_buf += bytes(data)
            if len(rx_buf) > 256:
                rx_buf = rx_buf[-256:]     # 只留最近一段，防止一直没换行时越攒越大
        if b"\n" in rx_buf:
            line, rx_buf = rx_buf.split(b"\n", 1)
            return line.decode("utf-8", "ignore").strip()
    except Exception as e:
        print(f"[UART RX] {e}")
    return None


def handle_stm32_msg(line):
    """处理 STM32 发来的一整行。
    "ALL" -> 进入对位模式，所有物料都算目标；
    "GO"  -> 退出对位模式，恢复按 TARGETS 顺序识别；
    001_OK / 002_OK -> 上一段动作完成，切换到 TARGETS 里的下一个数字，
                       并回一行 T<数字> 告诉 STM32 已经切好。"""
    global target_idx, current_digit, last_rx_str, align_mode, ring_mode, TARGETS, TARGET_DIGITS, store_mid_mode

    last_rx_str = line

    if line == "RING":
        # STM32 每 2 秒发一次 RING 心跳：只有从关到开才复位，
        # 重复收到时不能清掉平滑状态，否则三个框会每 2 秒跳一次。
        if not ring_mode:
            ring_reset()
            print("STM32: RING -> 开始找三个圆")
        ring_mode = True
        store_mid_mode = False
        return
    if line == "RING_OFF":
        ring_mode = False
        store_mid_mode = False
        ring_reset()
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
            print(f"STM32: SET -> 识别顺序 {TARGETS}，当前 {current_digit}")
        return

    if line == "ALL":
        align_mode = True
        store_mid_mode = False
        print("STM32: ALL -> 对位模式（识别全部物料）")
        return
    if line == "MID2":
        # 第二轮暂存区：第一轮放好的物料挡住了三个圆，
        # 只认中间那个 2 号物料来对位，方向不纠
        align_mode = True
        store_mid_mode = True
        ring_mode = False
        print("STM32: MID2 -> 暂存区第二轮，只找 2 号物料对位")
        return
    if line == "GO":
        align_mode = False
        store_mid_mode = False
        # 告诉 STM32：已经切回按顺序识别了，当前目标是哪个数字。
        # STM32 收到 T 后才会开始抓，避免还没切过来就动手、抓的顺序不对。
        # TARGETS 为空（调试：全颜色都认）时也回 T0，否则 STM32 会一直等 T
        if serial is not None:
            uart_write(f"T{current_digit if TARGET_DIGITS else '0'}\n")
        print(f"STM32: GO -> 按目标顺序识别，当前 {current_digit}")
        return

    if line == "001_OK":
        new_idx = 1
    elif line == "002_OK":
        new_idx = 2
    else:
        return

    if not TARGET_DIGITS:
        # 全颜色调试模式：没有目标数字可切，但也要回 T，否则 STM32 卡在等 T
        if serial is not None:
            uart_write("T0\n")
        return

    if new_idx >= len(TARGET_DIGITS):
        new_idx = len(TARGET_DIGITS) - 1

    target_idx = new_idx
    current_digit = TARGET_DIGITS[target_idx]

    if serial is not None:
        uart_write(f"T{current_digit}\n")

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
frame_no = 0        # 帧号：屏幕左上角一直递增，停住就是画面卡了/摄像头重启

while not app.need_exit():
    # 先处理 STM32 发来的 001_OK / 002_OK，让这一帧就用新的目标数字去筛
    rx_line = poll_uart_rx()
    if rx_line:
        try:
            handle_stm32_msg(rx_line)
        except Exception as e:
            print(f"[STM32 MSG] {e}")

    img = cam.read()
    # 只跑一次检测，阈值取低档；高/低置信度在下面分两档选，
    # 不再像以前那样 0.6 跑一遍、没目标再用 0.35 跑一遍并画 "LOW" 框。
    # 同一个物块只会画一个框，不会正常框和 LOW 框来回跳。
    objs = detector.detect(img, conf_th = DETECT_CONF_LOW, iou_th = 0.45)
    # 每个类型只留置信度最高的一个框，避免同一个物块/圆环重复画框、来回跳
    objs = keep_best_per_class(objs)
    seen = set()   # 这一帧看到了哪几个目标前缀，用来在左上角提示"要的物料是不是都在画面里"
    best_hi = None     # 高置信度里选出的目标
    best_hi_key = None
    best_lo = None     # 低置信度兜底目标
    best_lo_key = None

    # ---------- 粗加工区放置对位：三个圆（发绝对像素坐标，视觉中心 = 画面正中） ----------
    # 只有 STM32 发 "RING" 进来（车到了粗加工区）才做。原料区抓物料时 ring_mode = False，
    # 整段跳过：不占算力、不画多余的框，也不会把物块误当圆来回干扰抓取。
    circle_vals = [CIRCLE_MISS] * 6
    ring_src = '-'
    ring_pts = [None, None, None]
    ring_txt = '---'

    if ring_mode:
        try:
            # 不看数字类别，只看"这是不是一个圆"，按 x 排序：左=1、中=2、右=3。
            # 缺哪个就发 30000（STM32 那边中间圆有效才做位置对位，两边圆有效才做水平对位）。
            rings_yolo = find_yolo_circles(objs)

            # ---- 调试版：圆环原始检测框（同一个圆只画一个） ----
            for _o in _ring_unique_objs(objs):
                if _o.class_id == RING_CLASS_IDS[0]:
                    _col = image.COLOR_RED      # class6 = 左圆
                elif _o.class_id == RING_CLASS_IDS[1]:
                    _col = image.COLOR_GREEN    # class7 = 中间圆
                else:
                    _col = image.COLOR_BLUE     # class8 = 右圆
                img.draw_rect(int(_o.x), int(_o.y), int(_o.w), int(_o.h), _col, 1)
                img.draw_string(int(_o.x), max(0, int(_o.y) - 12),
                                f'{_o.class_id} {_o.score:.2f}', _col, scale=1.0)
            n_yolo = sum(1 for b in rings_yolo if b is not None)

            # YOLO 没认全：用黑圆环团块检测兜底（白底黑环，不经过模型）。
            # 这里【不再降低 YOLO 的置信度】——降到 0.2 会到处乱认框，宁可换一套检测。
            # 当前锁定在团块检测时也要继续算，方便 YOLO 恢复后切回去。
            rings_blob = [None, None, None]
            n_blob = 0
            if RING_BLOB_ENABLE and ((n_yolo < 3) or (ring_src_cur == 'B')):
                now_ms = pytime.monotonic() * 1000.0
                if now_ms - last_blob_ms >= RING_BLOB_INTERVAL_MS:
                    last_blob_ms = now_ms
                    rgb_blob = to_rgb(img)
                    if RING_BLOB_BLUR >= 3:
                        try:
                            rgb_blob = rgb_blob.copy()
                            rgb_blob.median_blur(RING_BLOB_BLUR)
                        except Exception:
                            pass
                    rings_blob = find_blob_rings(rgb_blob)
                    last_rings_blob = rings_blob
                else:
                    rings_blob = last_rings_blob
                n_blob = sum(1 for b in rings_blob if b is not None)

            # 检测源防抖：两套检测每帧交替命中时，三个绿框会整体跳。
            # 当前源明显更差（少 2 个以上，或者一个都没认到）就立即切；
            # 只是略好一点时，另一套要连续 RING_SWITCH_FRAMES 帧更好才切。
            if n_yolo > n_blob:
                prefer = 'Y'
            elif n_blob > n_yolo:
                prefer = 'B'
            else:
                prefer = ring_src_cur     # 一样多就保持当前源，避免来回切造成整排框跳
            cur_n = n_yolo if (ring_src_cur == 'Y') else n_blob
            other_n = n_blob if (ring_src_cur == 'Y') else n_yolo
            if (other_n > cur_n) and (((other_n - cur_n) >= 2) or (cur_n == 0)):
                ring_src_cur = prefer
                ring_src_streak = 0
                # 换检测源了：不要把上一套的圆心当成"短暂丢检"继续保持
                ring_sm[0] = ring_sm[1] = ring_sm[2] = None
                ring_miss[0] = ring_miss[1] = ring_miss[2] = 0
                ring_out[0] = ring_out[1] = ring_out[2] = 0
            elif prefer != ring_src_cur:
                ring_src_streak += 1
                if ring_src_streak >= RING_SWITCH_FRAMES:
                    ring_src_cur = prefer
                    ring_src_streak = 0
                    ring_sm[0] = ring_sm[1] = ring_sm[2] = None
                    ring_miss[0] = ring_miss[1] = ring_miss[2] = 0
                    ring_out[0] = ring_out[1] = ring_out[2] = 0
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
                # 中间圆圆心画红十字：对好位时它应该压在 (340,230)（和 STM32 的 PLACE_TARGET_X/Y 一致）
                img.draw_line(ring_pts[1][0] - 9, ring_pts[1][1],
                              ring_pts[1][0] + 9, ring_pts[1][1],
                              color = image.COLOR_RED, thickness = 2)
                img.draw_line(ring_pts[1][0], ring_pts[1][1] - 9,
                              ring_pts[1][0], ring_pts[1][1] + 9,
                              color = image.COLOR_RED, thickness = 2)
                # 中间圆环实际坐标，直接显示在十字符号旁边，便于和 340,230 对比
                c2x, c2y = ring_pts[1]
                c2_txt = f'C2({c2x},{c2y})'
                c2_w = len(c2_txt) * 10
                tx2 = c2x + 12
                if tx2 + c2_w > img_w:
                    tx2 = c2x - 12 - c2_w
                if tx2 < 0:
                    tx2 = 0
                ty2 = c2y - TEXT_H
                if ty2 < 0:
                    ty2 = c2y + 12
                if ty2 > img_h - TEXT_H:
                    ty2 = img_h - TEXT_H
                draw_text(img, tx2, ty2, c2_txt, image.COLOR_RED)

            # 蓝色十字 = 对位目标 (340,230)，红色十字 = 实际中间圆环中心
            img.draw_line(RING_ALIGN_TX - 9, RING_ALIGN_TY,
                          RING_ALIGN_TX + 9, RING_ALIGN_TY,
                          color = image.COLOR_BLUE, thickness = 2)
            img.draw_line(RING_ALIGN_TX, RING_ALIGN_TY - 9,
                          RING_ALIGN_TX, RING_ALIGN_TY + 9,
                          color = image.COLOR_BLUE, thickness = 2)
            draw_text(img, RING_ALIGN_TX + 12, RING_ALIGN_TY - TEXT_H,
                      f'T({RING_ALIGN_TX},{RING_ALIGN_TY})', image.COLOR_BLUE)

            # 屏幕左上角显示这一帧认到了哪几个圆（1/2/3，没认到显示 -），方便排查
            ring_txt = ''.join((str(i + 1) if ring_pts[i] is not None else '-')
                               for i in range(3))

        except Exception as e:
            print(f"[RING ERR] {e}")
            circle_vals = [CIRCLE_MISS] * 6
            ring_pts = [None, None, None]
            ring_txt = '---'
            ring_src = '-'
    for obj in objs:
        label = detector.labels[obj.class_id]
        # 三个圆上面已经单独画过了，这里按 class_id 跳过，否则灰框会盖住绿框
        if obj.class_id in RING_CLASS_IDS:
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

        # ---------- 本轮目标：照原来的画法 ----------
        seen.add(hit)

        # 框的几何中心坐标
        cx = obj.x + obj.w // 2
        cy = obj.y + obj.h // 2

        # 对位阶段（ALL）：任何物料都能拿来对位，取离画面中心最近的那个。
        #   车对的是"物料停放的固定位置"，这时不该被颜色挡住——
        #   否则当前数字的物块不在画面里时会一直发 0,0，STM32 卡在对位等不到坐标。
        # 对完位（收到 GO 之后）：恢复只认【本轮目标数字】的物料，顺序不变。
        is_high = obj.score >= DETECT_CONF_HIGH

        if store_mid_mode:
            # 第二轮暂存区：只认 2 号物料（第一轮放在中间圆环里），取离画面中心最近的
            is_current = label.startswith('2_')
            key = (cx - img_w // 2) ** 2 + (cy - img_h // 2) ** 2
            if is_high:
                better = is_current and ((best_hi_key is None) or (key < best_hi_key))
            else:
                better = is_current and ((best_lo_key is None) or (key < best_lo_key))
        elif align_mode:
            # 对位要的是停料点那个物料：转盘上离车最近的在画面最下边，
            # 另外两个（转盘 120° 的另两个角度）在画面上方，所以越靠下越优先。
            # 当前颜色只作为同一高度时的兜底，避免车一动选到别的颜色来回跳。
            key = (img_h - cy) * 10
            if TARGET_DIGITS and (not label.startswith(f'{current_digit}_')):
                key += 1
            if is_high:
                better = (best_hi_key is None) or (key < best_hi_key)
            else:
                better = (best_lo_key is None) or (key < best_lo_key)
        else:
            if TARGET_DIGITS:
                is_current = label.startswith(f'{current_digit}_')
            else:
                is_current = True
            # 抓取阶段也选“离画面中心最近”的当前目标。
            # 物料要被夹的是画面正中那个；如果按最高置信度选，可能选到旁边
            # 另一个同数字的物块，坐标永远回不到对位时记录的点。
            key = (cx - img_w // 2) ** 2 + (cy - img_h // 2) ** 2
            if is_high:
                better = is_current and ((best_hi_key is None) or (key < best_hi_key))
            else:
                better = is_current and ((best_lo_key is None) or (key < best_lo_key))

        if better:
            if is_high:
                best_hi = (cx, cy, obj.score)
                best_hi_key = key
            else:
                best_lo = (cx, cy, obj.score)
                best_lo_key = key

        # 1) 检测框，加粗
        img.draw_rect(obj.x, obj.y, obj.w, obj.h, color = image.COLOR_RED, thickness = BOX_THICK)

        # 2) 中心点画十字，一眼能看出坐标标的是哪
        img.draw_line(cx - CENTER_CROSS_SIZE, cy, cx + CENTER_CROSS_SIZE, cy,
                      color = image.COLOR_GREEN, thickness = CENTER_CROSS_THICK)
        img.draw_line(cx, cy - CENTER_CROSS_SIZE, cx, cy + CENTER_CROSS_SIZE,
                      color = image.COLOR_GREEN, thickness = CENTER_CROSS_THICK)

        # 3) 类别 + 置信度画在框上方，贴顶时往下让一点
        msg = f'{detector.labels[obj.class_id]}: {obj.score:.2f}'
        draw_text(img, obj.x, max(0, obj.y - TEXT_H), msg, image.COLOR_RED)

        # 4) 中心坐标画在框下方，贴底时往上收
        pos = f'({cx},{cy})'
        ty = obj.y + obj.h + 4
        if ty > img_h - TEXT_H:
            ty = img_h - TEXT_H
        draw_text(img, obj.x, ty, pos, image.COLOR_GREEN)

    # ---------- 串口发送：有目标发 "x,y"，没目标发 "0,0"，都以 \n 结尾 ----------
    # 高置信度优先；一个都没有才用低置信度兜底。
    best = best_hi if best_hi is not None else best_lo

    if serial is not None:
        now_ms = pytime.monotonic() * 1000.0

        if ring_mode:
            c_now = tuple(circle_vals)
            changed = (c_now != last_tx_c)
            interval = RING_SEND_INTERVAL_MS if changed else RING_IDLE_INTERVAL_MS
        else:
            if best is None:
                changed = (last_tx_xy is not None)
            else:
                changed = ((last_tx_xy is None) or
                           (abs(best[0] - last_tx_xy[0]) > SEND_CHANGE_PX) or
                           (abs(best[1] - last_tx_xy[1]) > SEND_CHANGE_PX))
            interval = SEND_INTERVAL_MS if changed else (SEND_ALIGN_IDLE_INTERVAL_MS if align_mode else SEND_IDLE_INTERVAL_MS)

        if interval <= 0 or now_ms - last_send_ms >= interval:
            last_send_ms = now_ms
            if ring_mode:
                # 圆环对位：只发 C 行；坐标变了 10Hz，没变 5Hz
                uart_write("C%d,%d,%d,%d,%d,%d\n" % tuple(circle_vals))
                last_tx_c = tuple(circle_vals)
                last_tx_str = "TX:RING"
            else:
                if best is None:
                    uart_write("0,0\n")
                    last_tx_xy = None
                    last_tx_str = "TX:0,0 (no target)"
                else:
                    uart_write(f"{best[0]},{best[1]}\n")
                    last_tx_xy = (best[0], best[1])
                    last_tx_str = f"TX:{best[0]},{best[1]}"

    # 左上角：第一行帧数，第二行本轮目标和"已见"（核对是不是全在画面里了），
    # 第三行最近一次串口发送，第四行最近一次从 STM32 收到的消息。
    # 都画在最后，有框压在左上角时也盖得住
    fps = time.fps()
    if SHOW_FPS:
        draw_text(img, 2, 2, f'{fps:.1f}FPS f{frame_no} {img_w}x{img_h}', image.COLOR_BLUE)
    if TARGETS.strip():     # 填了目标才画这行（空着 = 全部认，没什么好提示的）
        seen_txt = ' '.join(sorted(seen)) if seen else '无'
        mode_txt = 'ALL' if align_mode else current_digit
        draw_text(img, 2, 2 + TEXT_H,
                  f'目标 {TARGETS}  当前 {mode_txt}  已见 {seen_txt}',
                  image.COLOR_BLUE)
    draw_text(img, 2, 2 + 2 * TEXT_H, last_tx_str, image.COLOR_GREEN)
    draw_text(img, 2, 2 + 3 * TEXT_H, f'RX:{last_rx_str}', image.COLOR_GREEN)
    draw_text(img, 2, 2 + 4 * TEXT_H, f'圆{ring_src}:{ring_txt}', image.COLOR_GREEN)
    if ring_mode and (ring_pts[1] is not None):
        draw_text(img, 2, 2 + 5 * TEXT_H,
                  f'C2 {ring_pts[1][0]},{ring_pts[1][1]}  d{ring_pts[1][0]-RING_ALIGN_TX},{ring_pts[1][1]-RING_ALIGN_TY}  T{RING_ALIGN_TX},{RING_ALIGN_TY}',
                  image.COLOR_RED)

    disp.show(img)
    frame_no += 1
