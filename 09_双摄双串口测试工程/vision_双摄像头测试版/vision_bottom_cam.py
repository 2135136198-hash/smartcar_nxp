import sensor
import image
import time
import ml
import math
import uos
import gc
import display
from machine import UART
import ustruct
from machine import PWM

# ========= Tunable params =========

TARGET_LABEL_1 = "shabao"
TARGET_LABEL_2 = "wangqiu"
TARGET_LABEL_3 = "taidi"

frame_id = 0
frame_id_2 = 0

lcd = display.SPIDisplay(True, True)

target_thresholds = [
                (28, 80, -10, 8, 21, 59)   # 胶带阈值
        ]


LED_LIGHT = PWM("LED_LIGHT", freq=100000, duty_u16=0)
LED_LIGHT.duty_u16(0)

K0_state = False





# 物品ID映射（用于串口协议）
OBJECT_ID_MAP = {
    "shabao": 1,
    "wangqiu": 2,
    "taidi": 3
}

USE_GRAYSCALE = True

# ========= Camera role =========
# Use one script for two cameras:
# - BOTTOM: keep original view direction (same as old program), wire to car LPUART8(id=7, D22/D23)
# - TOP: reverse view relative to old program
CAM_ROLE = "BOTTOM"  # "BOTTOM" or "TOP"
CAM_ROLE = CAM_ROLE.upper()
IS_TOP_CAMERA = (CAM_ROLE == "TOP")

# ========= Print switches (split by camera role) =========
# You can tune separately for top and bottom cameras.
TOP_PRINT_ENABLE = False
BOTTOM_PRINT_ENABLE = False
PRINT_ENABLE = TOP_PRINT_ENABLE if IS_TOP_CAMERA else BOTTOM_PRINT_ENABLE
DEBUG = PRINT_ENABLE

# ========= 串口协议配置 =========
HEAD0, HEAD1 = 0x2C, 0x12
TAIL = 0x5B
uart1 = UART(1, 460800, timeout_char=1)
seq = 0
PROTO_X_MAX = 240
PROTO_Y_MAX = 240


class LightKalmanFilter:
    def __init__(self, dt=1.0):
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.dt = dt

        # 协方差变量（仅保留关键项，避免P32）
        self.P00 = 1000.0
        self.P01 = 0.0
        self.P02 = 0.0
        self.P03 = 0.0
        self.P11 = 1000.0
        self.P12 = 0.0
        self.P13 = 0.0
        self.P22 = 1000.0
        self.P23 = 0.0
        self.P33 = 1000.0

        self.Q_x = 0.01
        self.Q_y = 0.01
        self.Q_vx = 0.1
        self.Q_vy = 0.1
        self.R_x = 25.0
        self.R_y = 25.0

    def predict(self):
        self.x += self.vx * self.dt
        self.y += self.vy * self.dt

        self.P00 += self.P22 * self.dt*self.dt + self.Q_x
        self.P01 += self.P23 * self.dt*self.dt
        self.P02 += self.P22 * self.dt
        self.P03 += self.P23 * self.dt
        self.P11 += self.P33 * self.dt*self.dt + self.Q_y
        self.P12 += self.P23 * self.dt  # 修正为P23
        self.P13 += self.P33 * self.dt
        self.P22 += self.Q_vx
        self.P33 += self.Q_vy
        return (int(self.x), int(self.y))

    def update(self, measurement):
        if measurement is None:
            return (int(self.x), int(self.y))
        meas_x, meas_y = measurement

        Sx = self.P00 + self.R_x
        Sy = self.P11 + self.R_y
        Kx = self.P00 / Sx
        Ky = self.P11 / Sy

        dx = meas_x - self.x
        dy = meas_y - self.y
        self.x += Kx * dx
        self.y += Ky * dy

        self.P00 *= (1 - Kx)
        self.P11 *= (1 - Ky)
        return (int(self.x), int(self.y))

kf = LightKalmanFilter(dt=1.0)

kf_2= LightKalmanFilter(dt=1.0)


def clamp(x, a, b):
    return a if x < a else (b if x > b else x)


def xor_chk(data_bytes):
    c = 0
    for v in data_bytes:
        c ^= v
    return c & 0xFF


def send_object_data(obj_id, x_coord, y_coord, weight, usable, seq):

    obj_id = clamp(obj_id, 0, 255)
    x_int = clamp(int(x_coord), 0, PROTO_X_MAX)
    y_int = clamp(int(y_coord), 0, PROTO_Y_MAX)
    weight_int = clamp(int(weight * 100), 0, 255)
    usable_int = 1 if usable else 0

    core = ustruct.pack(">BBBHHBBB",
                        HEAD0, HEAD1,
                        obj_id,
                        x_int,
                        y_int,
                        weight_int,
                        usable_int,
                        seq)

    chk = xor_chk(core)
    pkt = core + ustruct.pack(">BB", chk, TAIL)
    uart1.write(pkt)


    if PRINT_ENABLE and seq % 10 == 0:
        print("[UART] Send: id=%d x=%d y=%d w=%.2f u=%d seq=%d" % (obj_id, x_int, y_int, weight, usable_int, seq))




NN_MIN_CONF = 0.14
LOCK_SCORE_MIN = 0.40
LOCK_SCORE_FLOOR = 0.5    #沙包阈值
LOCK_SCORE_FLOOR_2=0.6




ROI_MARGIN_TRACK = 20      #roi=bbox+ROI_MARGIN_TRACK
ROI_MARGIN_SEARCH = 20
VERIFY_EVERY = 3
MISS_LIMIT = 14

SEARCH_TILE_ENABLE = True
SEARCH_TILE_SIZE = 120
SEARCH_TILE_STEP = 60
SEARCH_TILE_SCORE_MIN = 0.24


EMA_ALPHA = 0.35
PRED_GAIN = 1.0

PRINT_EVERY_N = 2
MODEL_PATH = "trained.tflite"
LABEL_PATH = "labels.txt"
MODEL_PATH_2="trained_2.tflite"
LABEL_PATH_2="labels_2.txt"

STATE_SEARCH = 0
STATE_TRACK = 1
STATE_SEARCH_2 = 0
STATE_TRACK_2 = 1

def log(msg):
    if DEBUG:
        print(msg)





def expand_rect(rect, margin, img_w, img_h):
    x, y, w, h = rect
    x1 = int(max(0, x - margin))
    y1 = int(max(0, y - margin))
    x2 = int(min(img_w, x + w + margin))
    y2 = int(min(img_h, y + h + margin))
    return (x1, y1, max(1, x2 - x1), max(1, y2 - y1))


def clip_rect(rect, img_w, img_h):
    x, y, w, h = rect
    x = int(max(0, min(x, img_w - 1)))
    y = int(max(0, min(y, img_h - 1)))
    w = int(max(1, min(w, img_w - x)))
    h = int(max(1, min(h, img_h - y)))
    return (x, y, w, h)


def center_of(rect):
    x, y, w, h = rect
    return (x + (w // 2), y + (h // 2))


def blend_rect(old_rect, new_rect, alpha):
    ox, oy, ow, oh = old_rect
    nx, ny, nw, nh = new_rect
    x = int((1.0 - alpha) * ox + alpha * nx)
    y = int((1.0 - alpha) * oy + alpha * ny)
    w = int((1.0 - alpha) * ow + alpha * nw)
    h = int((1.0 - alpha) * oh + alpha * nh)
    return (x, y, max(1, w), max(1, h))


def center_in_roi(rect, roi):
    if roi is None:
        return True
    x, y, w, h = rect
    cx = x + (w // 2)
    cy = y + (h // 2)
    rx, ry, rw, rh = roi
    return (cx >= rx) and (cy >= ry) and (cx <= (rx + rw)) and (cy <= (ry + rh))



def load_nn():
    model_candidates = [MODEL_PATH, "ei-12-openmv-v2/trained.tflite", "/trained.tflite"]
    label_candidates = [LABEL_PATH, "ei-12-openmv-v2/labels.txt", "/labels.txt"]

    model_real = None
    for p in model_candidates:
        try:
            uos.stat(p)
            model_real = p
            break
        except Exception:
            pass
    if model_real is None:
        raise OSError("model not found: %s" % str(model_candidates))

    label_real = None
    for p in label_candidates:
        try:
            uos.stat(p)
            label_real = p
            break
        except Exception:
            pass
    if label_real is None:
        raise OSError("labels not found: %s" % str(label_candidates))
    use_fb = uos.stat(model_real)[6] > (gc.mem_free() - (64 * 1024))
    net = ml.Model(model_real, load_to_fb=use_fb)
    labels = [line.rstrip("\n") for line in open(label_real)]

    target_idx = -1
    target_label = None
    for i, lb in enumerate(labels):
        if lb == TARGET_LABEL_1:
            target_idx = i
            target_label = lb
            break
    # log("[NN] model=%s labels=%s target=%s idx=%d" % (model_real, label_real, TARGET_LABEL_1, target_idx))
    return net, target_idx, target_label


def load_nn_2():
    model_candidates = [MODEL_PATH_2, "ei-12-openmv-v2/trained.tflite", "/trained_2.tflite"]
    label_candidates = [LABEL_PATH_2, "ei-12-openmv-v2/labels.txt", "/labels_2.txt"]

    model_real = None
    for p in model_candidates:
        try:
            uos.stat(p)
            model_real = p
            break
        except Exception:
            pass
    if model_real is None:
        raise OSError("model not found: %s" % str(model_candidates))

    label_real = None
    for p in label_candidates:
        try:
            uos.stat(p)
            label_real = p
            break
        except Exception:
            pass
    if label_real is None:
        raise OSError("labels not found: %s" % str(label_candidates))

    use_fb = uos.stat(model_real)[6] > (gc.mem_free() - (64 * 1024))
    net = ml.Model(model_real, load_to_fb=use_fb)
    labels = [line.rstrip("\n") for line in open(label_real)]

    target_idx = -1
    target_label = None
    for i, lb in enumerate(labels):
        if lb == TARGET_LABEL_2:
            target_idx = i
            target_label = lb
            break
    return net, target_idx, target_label


def fomo_post_process(model, inputs, outputs):
    _, oh, ow, oc = model.output_shape[0]
    x_scale = inputs[0].roi[2] / ow
    y_scale = inputs[0].roi[3] / oh
    scale = min(x_scale, y_scale)
    x_offset = ((inputs[0].roi[2] - (ow * scale)) / 2) + inputs[0].roi[0]
    y_offset = ((inputs[0].roi[3] - (oh * scale)) / 2) + inputs[0].roi[1]

    out = [[] for _ in range(oc)]
    threshold_list = [(math.ceil(NN_MIN_CONF * 255), 255)]
    for i in range(oc):
        heat = image.Image(outputs[0][0, :, :, i] * 255)
        blobs = heat.find_blobs(threshold_list, x_stride=1, y_stride=1, area_threshold=1, pixels_threshold=1)
        for b in blobs:
            x, y, w, h = b.rect()
            score = heat.get_statistics(thresholds=threshold_list, roi=b.rect()).l_mean() / 255.0
            x = int((x * scale) + x_offset)
            y = int((y * scale) + y_offset)
            w = int(w * scale)
            h = int(h * scale)
            out[i].append((x, y, w, h, score))
    return out


def nn_detect(img, net, target_idx, roi=None):
    best_rect = None
    best_score = 0.0
    for i, det_list in enumerate(net.predict([img], callback=fomo_post_process)):
        if i == 0:
            continue
        if target_idx >= 0 and i != target_idx:
            continue
        if not det_list:
            continue
        for x, y, w, h, score in det_list:
            rect = (x, y, w, h)
            if not center_in_roi(rect, roi):
                continue
            if score > best_score:
                best_score = score
                best_rect = rect
    return best_rect, best_score


def nn_detect_in_crop(img, net, target_idx, crop_rect):   #roi查找
    cx, cy, cw, ch = crop_rect
    patch = img.copy(roi=crop_rect)
    rect_l, score = nn_detect(patch, net, target_idx, roi=None)
    if rect_l is None:
        return None, 0.0
    lx, ly, lw, lh = rect_l
    return (lx + cx, ly + cy, lw, lh), score

def nn_detect_in_crop_2(img, net, target_idx, crop_rect):   #roi查找
    cx, cy, cw, ch = crop_rect
    patch = img.copy(roi=crop_rect)
    rect_l, score = nn_detect(patch, net, target_idx, roi=None)
    if rect_l is None:
        return None, 0.0
    lx, ly, lw, lh = rect_l
    return (lx + cx, ly + cy, lw, lh), score


sensor.reset()
sensor.set_pixformat(sensor.RGB565)#GRAYSCALE if USE_GRAYSCALE else sensor.
sensor.set_framesize(sensor.QVGA)
sensor.set_windowing((320, 240))
sensor.skip_frames(time=1200)
sensor.set_auto_gain(False)
if IS_TOP_CAMERA:
    # Top camera: reverse view vs old program.
    sensor.set_vflip(False)
    sensor.set_hmirror(False)
else:
    # Bottom camera: keep old program behavior.
    sensor.set_vflip(True)
    sensor.set_hmirror(True)
try:
    # Keep auto exposure enabled to reduce scene brightness sensitivity.
    sensor.set_auto_exposure(True)
except Exception:
    pass

if PRINT_ENABLE:
    if IS_TOP_CAMERA:
        print("[CAM] role=TOP, view=reversed_vs_old")
    else:
        print("[CAM] role=BOTTOM, view=same_as_old, car_rx=LPUART8(id=7,D22/D23)")

net, target_idx, target_label = load_nn()
# net_2, target_idx_2, target_label_2 = load_nn_2()

state = STATE_SEARCH
state_2 = STATE_SEARCH
clock = time.clock()

bbox = None
bbox_2 = None
roi = None
roi_2= None
pred_dx = 0
pred_dy = 0
miss_cnt = 0
miss_cnt_2 = 0
nn_s = 0.0
nn_global_s = 0.0

blob_w_sum=0
blob_w_sum_last=0
c=0
blob_nb=0
blob_sb=False

tile_idx = 0

while True:
    clock.tick()
    img = sensor.snapshot().histeq(adaptive=True, clip_limit=3)

    blob_nb=0

    blobs = img.find_blobs(target_thresholds,pixels_threshold=25, area_threshold=30, merge=True)     #像素阈值25，面积阈值25，可接受的最小色块大小

    if blobs:
        blob_w_sum_last_2=blob_w_sum
        blob_w_sum=0

    for blob in blobs:                                                       # 找到追踪目标                                    # 挑选最大的一个
        if  blob.w()*blob.h()>1000:
            img.draw_rectangle(blob.rect(),color=( 0,255, 0))           # 根据色块边界框 框选目标
            img.draw_cross(blob.cx(), blob.cy(),color=(0, 0, 255))      # 根据色块中心位置画十字
            blob_nb+=1

            blob_w_sum=blob_w_sum+blob.w()


    if   blob_nb>=2:
        blob_sb=True
    else:blob_sb=False
    if blob_sb==False and blobs:
        blob_w_sum_last=blob_w_sum_last_2

    frame_id += 1
    send_data = (0, 0.0, 0.0, 0.0, False)  # (obj_id, x_coord, y_coord, weight, usable)
    # send_data_2= (0, 0.0, 0.0, 0.0, False)
    if state == STATE_SEARCH:
        rect, s = nn_detect(img, net, target_idx, roi=None)
        nn_s = s
        if rect and s >= LOCK_SCORE_FLOOR:
            bbox = clip_rect(rect, img.width(), img.height())
            roi = expand_rect(bbox, ROI_MARGIN_TRACK, img.width(), img.height())
            pred_dx = 0
            pred_dy = 0
            miss_cnt = 0
            state = STATE_TRACK

    else:
        if bbox:
            bx, by, bw, bh = bbox
            pred_box = clip_rect((bx + int(pred_dx * PRED_GAIN), by + int(pred_dy * PRED_GAIN), bw, bh), img.width(), img.height())
            local_roi = expand_rect(pred_box, ROI_MARGIN_TRACK, img.width(), img.height())
        else:
            local_roi = None

        if local_roi:
            crop = expand_rect(local_roi, ROI_MARGIN_TRACK, img.width(), img.height())
            rect_l, s_l = nn_detect_in_crop(img, net, target_idx, crop)
        else:
            rect_l, s_l = nn_detect(img, net, target_idx, roi=None)
        nn_s = s_l

        if rect_l and s_l >= LOCK_SCORE_FLOOR:
            new_box = clip_rect(rect_l, img.width(), img.height())
            frame_id=1
            if bbox:
                ocx, ocy = center_of(bbox)
                ncx, ncy = center_of(new_box)
                pred_dx = (ncx - ocx)
                pred_dy = (ncy - ocy)
                bbox = blend_rect(bbox, new_box, EMA_ALPHA)
            else:
                bbox = new_box
                pred_dx = 0
                pred_dy = 0
            roi = expand_rect(bbox, ROI_MARGIN_TRACK, img.width(), img.height())
            miss_cnt = 0
        else:
            miss_cnt += 1

    if frame_id % VERIFY_EVERY == 0:
        rect_g, s_g = nn_detect(img, net, target_idx, roi=None)

        if  rect_g and s_g >= LOCK_SCORE_FLOOR:
            gbox = clip_rect(rect_g, img.width(), img.height())
            if bbox:
                ocx, ocy = center_of(bbox)
                ncx, ncy = center_of(gbox)
                pred_dx = (ncx - ocx)
                pred_dy = (ncy - ocy)
                bbox = blend_rect(bbox, gbox, EMA_ALPHA)
            else:
                bbox = gbox
            roi = expand_rect(bbox, ROI_MARGIN_TRACK, img.width(), img.height())
            miss_cnt = 0

        if miss_cnt >= MISS_LIMIT:
            state = STATE_SEARCH
            bbox = None
            roi = None
            pred_dx = 0
            pred_dy = 0
            miss_cnt = 0

    if bbox and state == STATE_TRACK and frame_id % VERIFY_EVERY != 0:

        img.draw_rectangle(bbox, color=255)
        img.draw_cross(int(bbox[0] + bbox[2] / 2), int(bbox[1] + bbox[3] / 2), color=255, size=8)

        center_x = int(bbox[0] + bbox[2] / 2)
        center_y = int(bbox[1] + bbox[3] / 2)
        meas_pos = (center_x, center_y)
        est_pos = kf.update(meas_pos)
        center_y=est_pos[1]
        center_x=est_pos[0]
        size_score = min(1.0, (bbox[2] * bbox[3]) / (60.0 * 60.0))
        conf_score = min(1.0, nn_s / 0.8)
        weight = 0.6 * conf_score + 0.4 * size_score

        obj_id = OBJECT_ID_MAP.get(target_label, 0)

        send_data = (obj_id, center_x, center_y, weight, True)
    if roi and state == STATE_TRACK:
        img.draw_rectangle(roi, color=(255,0,0))

    # 发送串口数据
    obj_id, x_coord, y_coord, weight, usable = send_data
    send_object_data(obj_id, x_coord, y_coord, weight, usable, seq)
    seq = (seq + 1) & 0xFF





    # frame_id_2 += 1


    # if state_2 == STATE_SEARCH:
    #     rect_2, s_2 = nn_detect(img, net_2, target_idx_2, roi=None)
    #     nn_s_2 = s_2
    #     if rect_2 and s_2 >= LOCK_SCORE_FLOOR_2:
    #         bbox_2 = clip_rect(rect_2, img.width(), img.height())
    #         roi_2 = expand_rect(bbox_2, ROI_MARGIN_TRACK, img.width(), img.height())
    #         pred_dx_2 = 0
    #         pred_dy_2 = 0
    #         miss_cnt_2 = 0
    #         state_2 = STATE_TRACK

    # else:
    #     if bbox_2:
    #         bx_2, by_2, bw_2, bh_2 = bbox_2
    #         pred_box_2 = clip_rect((bx_2 + int(pred_dx_2 * PRED_GAIN), by_2 + int(pred_dy_2 * PRED_GAIN), bw_2, bh_2), img.width(), img.height())
    #         local_roi_2 = expand_rect(pred_box_2, ROI_MARGIN_TRACK, img.width(), img.height())
    #     else:
    #         local_roi_2 = None

    #     if local_roi_2:
    #         crop_2 = expand_rect(local_roi_2, ROI_MARGIN_TRACK, img.width(), img.height())
    #         rect_l_2, s_l_2 = nn_detect_in_crop_2(img, net_2, target_idx_2, crop_2)
    #     else:
    #         rect_l_2, s_l_2 = nn_detect(img, net_2, target_idx_2, roi=None)
    #     nn_s_2 = s_l_2

    #     if rect_l_2 and s_l_2 >= LOCK_SCORE_FLOOR_2:
    #         new_box_2 = clip_rect(rect_l_2, img.width(), img.height())
    #         frame_id_2=1
    #         if bbox_2:
    #             ocx_2, ocy_2 = center_of(bbox_2)
    #             ncx_2, ncy_2 = center_of(new_box_2)
    #             pred_dx_2 = (ncx_2 - ocx_2)
    #             pred_dy_2 = (ncy_2 - ocy_2)
    #             bbox_2 = blend_rect(bbox_2, new_box_2, EMA_ALPHA)
    #         else:
    #             bbox_2 = new_box_2
    #             pred_dx_2 = 0
    #             pred_dy_2 = 0
    #         roi_2 = expand_rect(bbox_2, ROI_MARGIN_TRACK, img.width(), img.height())
    #         miss_cnt_2 = 0
    #     else:
    #         miss_cnt_2 += 1

    # if frame_id_2 % VERIFY_EVERY == 0:
    #     rect_g_2, s_g_2 = nn_detect(img, net_2, target_idx_2, roi=None)

    #     if rect_g_2 and s_g_2 >= LOCK_SCORE_FLOOR_2:
    #         gbox_2 = clip_rect(rect_g_2, img.width(), img.height())
    #         if bbox_2:
    #             ocx_2, ocy_2 = center_of(bbox_2)
    #             ncx_2, ncy_2 = center_of(gbox_2)
    #             pred_dx_2 = (ncx_2 - ocx_2)
    #             pred_dy_2 = (ncy_2 - ocy_2)
    #             bbox_2 = blend_rect(bbox_2, gbox_2, EMA_ALPHA)
    #         else:
    #             bbox_2 = gbox_2
    #         roi_2 = expand_rect(bbox_2, ROI_MARGIN_TRACK, img.width(), img.height())
    #         miss_cnt_2 = 0

    #     if miss_cnt_2 >= MISS_LIMIT:
    #         state_2 = STATE_SEARCH
    #         bbox_2 = None
    #         roi_2 = None
    #         pred_dx_2 = 0
    #         pred_dy_2 = 0
    #         miss_cnt_2 = 0

    # if bbox_2 and state_2 == STATE_TRACK and frame_id_2 % VERIFY_EVERY != 0:

    #     img.draw_rectangle(bbox_2, color=255)
    #     img.draw_cross(int(bbox_2[0] + bbox_2[2] / 2), int(bbox_2[1] + bbox_2[3] / 2), color=255, size=8)


    #     center_x_2 = int(bbox_2[0] + bbox_2[2] / 2)
    #     center_y_2 = int(bbox_2[1] + bbox_2[3] / 2)
    #     meas_pos_2 = (center_x_2, center_y_2)
    #     est_pos_2 = kf_2.update(meas_pos_2)
    #     center_y_2=est_pos_2[1]
    #     center_x_2=est_pos_2[0]
    #     size_score_2 = min(1.0, (bbox_2[2] * bbox_2[3]) / (60.0 * 60.0))
    #     conf_score_2 = min(1.0, nn_s_2 / 0.8)
    #     weight_2 = 0.6 * conf_score_2 + 0.4 * size_score_2

    #     obj_id_2 = OBJECT_ID_MAP.get(target_label_2, 0)

    #     send_data_2 = (obj_id_2, center_x_2, center_y_2, weight_2, True)
    # if roi_2 and state_2 == STATE_TRACK:
    #     img.draw_rectangle(roi_2, color=(231,239,168))

    # # 发送串口数据
    # obj_id_2, x_coord_2, y_coord_2, weight_2, usable_2 = send_data_2
    # send_object_data(obj_id_2, x_coord_2, y_coord_2, weight_2, usable_2, seq)

    if blob_sb and bbox :
        if  blob_w_sum+bbox[2]>=blob_w_sum_last-50 and blob_w_sum+bbox[2]<=blob_w_sum_last+50:
            # uart1.write(11)
            print(11)
    # if blob_sb and bbox_2 :
    #     if blob_w_sum+bbox_2[2]>=blob_w_sum_last-100 and blob_w_sum+bbox_2[2]<=blob_w_sum_last+100:
    #         # uart1.write(11)
    #         print(11)

















