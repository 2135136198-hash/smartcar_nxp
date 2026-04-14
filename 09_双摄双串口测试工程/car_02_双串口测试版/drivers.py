# -*- coding: utf-8 -*-
# Driver and IO related functions.
#
# =============================================================

def dbg_print(msg):
    if PRINT_ENABLE:
        print(msg)


# TXT
LOG_DIR = "/flash"
LOG_FILE_NAME = "bag_trace_log.txt"
log_file = None
log_last_ms = 0
power_on_tag = ""
last_orbit_log_ms = 0

# ===================== IMUt =====================
DT_DEFAULT = 0.01  # dt10ms
DT_MIN = 0.001
DT_MAX = 0.05

Gyro_Gr = 0.0010653
Acc_Gr = 1 / 4096.0

FILTER_NUM = 5
Kp = 2.0
Ki = 0.01

yaw_ref = 0.0
yaw_ref_valid = False
yaw_init_count = 0

q0, q1, q2, q3 = 1.0, 0.0, 0.0, 0.0
exInt, eyInt, ezInt = 0.0, 0.0, 0.0
AngleOffset_Pit = 0.0
AngleOffset_Rol = 0.0
AngleOffset_Yaw = 0.0

acc_buf = [[0.0] * 3 for _ in range(FILTER_NUM)]
gyro_buf = [[0.0] * 3 for _ in range(FILTER_NUM)]

current_yaw = 0.0
current_pitch = 0.0
current_roll = 0.0
gyro_z = 0.0

last_calc_us = 0

# 
yaw_err_filt = 0.0
YAW_ERR_ALPHA = 0.2

place_out = 0.0
cycle_count = 0

pos_x = 0.0
pos_y = 0.0
yaw_world_offset = 0.0
yaw_world = 0.0  # yaw_world
last_odo_ms = 0


kf_yaw = 0.0
kf_bias = 0.0

P00, P01 = 1.0, 0.0
P10, P11 = 0.0, 0.1

# 
Q_yaw = 0.001
Q_bias = 0.02
R_static = 0.01

# ===================== ART1 =====================
HEAD0, HEAD1 = 0x2C, 0x12
TAIL = 0x5B
FRAME_LEN = 12

target_id = -1
target_x = 0
target_y = 0
target_weight = 0.0
target_usable = 0
target_seq = 0
last_rx_ms = 0

# ===== =====
obj_x_filt = 0.0  # x
obj_y_filt = 0.0  # y
obj_dx_disp = 0.0
obj_dy_disp = 0.0
obj_ctrl_x_dir = "HOLD"
obj_ctrl_y_dir = "HOLD"

OBJ_ALPHA_X = 0.22  # x
OBJ_ALPHA_Y = 0.28  # y

# ===== =====
TARGET_X = 160.0  # x
OBJ_X_MAX = 320
OBJ_Y_MAX = 240

OBJ_DB_X = 11.0  # x
OBJ_DB_Y = 14.0  # y

KX_ALIGN = 0.12
KY_TOP = 0.14
KY_BOTTOM = 0.14
MAX_VY_TOP = 14.0
MAX_VY_BOTTOM = 12.0
BOTTOM_APPROACH_MIN_VY = 12.0

MAX_VC = 60.0
ENABLE_MIN_CMD_COMP = True  # TrueFalse
MIN_VX_CMD = 6.5  # x
MIN_VY_CMD_TOP = 5.5
# End-game boost (TOP): when y is already aligned but x still has residual error,
# raise minimum x command to overcome stiction and avoid "stuck near target".
TOP_X_END_BOOST_ERR = 26.0
TOP_X_END_BOOST_MIN_VX = 8.0
LOW_VC_NO_YAW_CORR = 2.0

OBJ_TIMEOUT_MS = 350  #

# =====  =====
OBJ_W_MIN = 0.06

#
SRC_NONE = 0
SRC_NEAR = 1  # TOP camera -> UART5
SRC_FAR = 2   # BOTTOM camera -> UART8(LPUART8 id=7, D22/D23)
SRC_TOP = SRC_NEAR
SRC_BOTTOM = SRC_FAR
SRC_SWITCH_TO_FAR_MS = 260
SRC_SWITCH_HOLD_MS = 180

target_source = SRC_NONE
target_source_label = "NONE"
last_source_switch_ms = 0
src_switch_count = 0
cam_select_override = None

# Source-selection diagnostics (for TXT trace).
log_src_mode = "AUTO"
log_src_desired = SRC_NONE
log_src_allow_switch = 0
log_src_reason = "INIT"
log_src_near_age_ms = -1
log_src_far_age_ms = -1
log_src_near_fresh = 0
log_src_far_fresh = 0
log_src_near_ok = 0
log_src_far_ok = 0

near_id = -1
near_x = 0
near_y = 0
near_weight = 0.0
near_usable = 0
near_seq = 0
near_last_rx_ms = 0

far_id = -1
far_x = 0
far_y = 0
far_weight = 0.0
far_usable = 0
far_seq = 0
far_last_rx_ms = 0

obj_st = 0
obj_idx = 0
obj_fr = bytearray(FRAME_LEN)
obj_far_st = 0
obj_far_idx = 0
obj_far_fr = bytearray(FRAME_LEN)

uart_obj = None
uart_obj_far = None





# =====================  =====================
S_IDLE = 0
S_ALIGN_OBJ = 1
S_DONE = 2
nav_state = S_IDLE

ALIGN_PHASE_BOTTOM = 0
ALIGN_PHASE_TOP_LOCK = 1
align_phase = ALIGN_PHASE_BOTTOM
top_lock_seen_cnt = 0
top_lock_lost_cnt = 0
TOP_LOCK_SEEN_NEED = 3
TOP_LOCK_LOST_NEED = 8

# Dual-camera minimal tuning:
# - Bottom camera: fast approach only.
# - Top camera: precise align and stop.
TUNE_ALIGN = {
    "OBJ_SEEN_NEED": 3,
    "TOP_ALIGNED_NEED": 4,
    "ALIGN_TARGET_Y_TOP": 108.0,
    "ALIGN_TARGET_Y_BOTTOM": 148.0,
}

# Kept only for log-column compatibility.
rotated_once = False

obj_seen_cnt = 0
obj_aligned_cnt = 0
realign_cnt = 0

# Alignment/stop diagnostics (for TXT trace).
log_align_state = "INIT"
log_align_x_err_raw = 0.0
log_align_y_err_raw = 0.0
log_align_x_err_db = 0.0
log_align_y_err_db = 0.0
log_align_db_x = OBJ_DB_X
log_align_db_y = OBJ_DB_Y
log_align_deadband_x = 0
log_align_deadband_y = 0
log_aligned_cnt = 0
log_aligned_need = TUNE_ALIGN["TOP_ALIGNED_NEED"]
log_realign_cnt = 0
log_realign_need = 0


# =====================  =====================
BASE_TICK = 10
ENC_PERIOD = 5
PRINT_CYCLE = 10

#
TARGET_SPEED_1 = 0
TARGET_SPEED_2 = 0
TARGET_SPEED_3 = 0

# PWM
PWM_FF_GAIN_1 = 270
PWM_FF_GAIN_2 = 270
PWM_FF_GAIN_3 = 270

# I
Kp1 = 20.0
Ki1 = 0.05
Kp2 = 20.0
Ki2 = 0.05
Kp3 = 15.0
Ki3 = 0.03

# PWM
PWM_MIN = -7500
PWM_MAX = 7500

# PI
INTEGRAL_LIMIT = 1000.0

#
err_1 = err_1_last = 0
err_2 = err_2_last = 0
err_3 = err_3_last = 0
out_1 = 0.0
out_2 = 0.0
out_3 = 0.0
integral_1 = 0.0
integral_2 = 0.0
integral_3 = 0.0
speed_1 = speed_2 = speed_3 = 0
ticker_count = 0
print_flag = False

place_kp = 0.2
place_gyro_kd = 0.05
DIR_OUT_MAX = 8.0
DIR_OUT_MIN = -8.0
ERROR_DEAD_ZONE = 0.2
ENABLE_MIN_DIR_OUT = False
MIN_DIR_OUT = 1.0

#
move_params = {
    "Vc": 0.0,
    "theta": 90.0,
    "Z_base": 0.0  #
}

#
SPEED_SMOOTH_ALPHA = 0.30
last_Vc = 0.0
last_theta = 90.0

current_step = "IDLE"  #
obj_detected = False
wireless = None  #



def update_lcd_running_data():
    """LCD"""
    global lcd, current_pitch, current_roll, current_yaw, yaw_ref
    global speed_1, speed_2, speed_3, out_1, out_2, out_3
    global yaw_ref_valid, yaw_err_filt, place_out, move_params, pos_x, pos_y, yaw_world
    global obj_x_filt, obj_y_filt, obj_dx_disp, obj_dy_disp, obj_ctrl_x_dir, obj_ctrl_y_dir

    ref_status = "Locked" if yaw_ref_valid else "Unlocked"
    line1 = "Yaw Ref:%.2f(%8s)" % (yaw_ref, ref_status)
    line1_fixed = fixed_length_str(line1, 28)
    lcd.str16(0, 0, line1_fixed, 0xFFE0)

    line2 = "Pitch:%.2f  Roll:%.2f" % (current_pitch, current_roll)
    line2_fixed = fixed_length_str(line2, 28)
    lcd.str16(0, 20, line2_fixed, 0xFFFF)

    line3 = "Yaw:%.2f  Err:%.2f" % (current_yaw, yaw_err_filt)
    line3_fixed = fixed_length_str(line3, 28)
    lcd.str16(0, 40, line3_fixed, 0x07FF)

    line4 = "Spd1:%.1f  Spd2:%.1f  Spd3:%.1f" % (speed_1, speed_2, speed_3)
    line4_fixed = fixed_length_str(line4, 28)
    lcd.str16(0, 60, line4_fixed, 0xF800)

    line5 = "Vc:%.1f Dir:%.0f Z:%.2f" % (move_params["Vc"], move_params["theta"], place_out)
    line5_fixed = fixed_length_str(line5, 28)
    lcd.str16(0, 80, line5_fixed, 0x07E0)

    line6 = "ObjX:%6.1f ObjY:%6.1f" % (obj_x_filt, obj_y_filt)
    line6_fixed = fixed_length_str(line6, 28)
    lcd.str16(0, 100, line6_fixed, 0x001F)

    line7 = "dX:%5.1f %-5s dY:%5.1f %-4s" % (obj_dx_disp, obj_ctrl_x_dir, obj_dy_disp, obj_ctrl_y_dir)
    line7_fixed = fixed_length_str(line7, 28)
    lcd.str16(0, 120, line7_fixed, 0xA514)


# =====================  =====================

def fixed_length_str(s, length):
    s_trunc = s[:length]
    space_num = length - len(s_trunc)
    s_fixed = s_trunc + ' ' * space_num
    return s_fixed

def xor_chk(buf, n):
    c = 0
    for i in range(n):
        c ^= buf[i]
    return c & 0xFF

def parse_frame(fr):
    """Parse one 12-byte object frame from camera UART."""
    if fr[0] != HEAD0 or fr[1] != HEAD1 or fr[11] != TAIL:
        return None
    if fr[10] != xor_chk(fr, 10):
        return None

    obj_id = fr[2]

    # x: uint16
    x_u16 = (fr[3] << 8) | fr[4]
    x = x_u16

    # y: uint16
    y_u16 = (fr[5] << 8) | fr[6]
    y = y_u16

    weight_int = fr[7]
    usable = fr[8]
    seq = fr[9]

    if usable and (x > OBJ_X_MAX or y > OBJ_Y_MAX):
        return None

    weight = weight_int / 100.0
    return (obj_id, int(x), int(y), float(weight), int(usable), int(seq))

def _source_label(src):
    if src == SRC_NEAR:
        return "TOP@UART5"
    if src == SRC_FAR:
        return "BOTTOM@UART8"
    return "NONE"

def _cam_select_mode():
    mode = cam_select_override if cam_select_override else CAM_SELECT_MODE
    if not isinstance(mode, str):
        return "AUTO"
    mode = mode.upper()
    if mode in ("AUTO", "FORCE_TOP", "FORCE_BOTTOM"):
        return mode
    return "AUTO"


def set_cam_select_override(mode=None):
    """Set runtime camera source override. mode: AUTO/FORCE_TOP/FORCE_BOTTOM/None."""
    global cam_select_override
    if mode is None:
        cam_select_override = None
        return
    if not isinstance(mode, str):
        cam_select_override = None
        return
    mode = mode.upper()
    cam_select_override = mode if mode in ("AUTO", "FORCE_TOP", "FORCE_BOTTOM") else None

def _source_fresh(last_ms, now_ms):
    return last_ms and (time.ticks_diff(now_ms, last_ms) <= OBJ_TIMEOUT_MS)

def _source_age_ms(last_ms, now_ms):
    if not last_ms:
        return -1
    return int(time.ticks_diff(now_ms, last_ms))

def _update_source_cache(src, res, now_ms):
    global near_id, near_x, near_y, near_weight, near_usable, near_seq, near_last_rx_ms
    global far_id, far_x, far_y, far_weight, far_usable, far_seq, far_last_rx_ms

    if src == SRC_NEAR:
        near_id, near_x, near_y, near_weight, near_usable, near_seq = res
        near_last_rx_ms = now_ms
    elif src == SRC_FAR:
        far_id, far_x, far_y, far_weight, far_usable, far_seq = res
        far_last_rx_ms = now_ms


def _reset_obj_filter_for_source(src):
    global obj_x_filt, obj_y_filt
    if src == SRC_NEAR:
        obj_x_filt = float(near_x)
        obj_y_filt = float(near_y)
    elif src == SRC_FAR:
        obj_x_filt = float(far_x)
        obj_y_filt = float(far_y)

def _select_active_source(now_ms):
    global target_source, target_source_label, last_source_switch_ms, src_switch_count
    global near_usable, far_usable, near_last_rx_ms
    global near_x, near_y, far_x, far_y
    global log_src_mode, log_src_desired, log_src_allow_switch, log_src_reason
    global log_src_near_age_ms, log_src_far_age_ms, log_src_near_fresh, log_src_far_fresh
    global log_src_near_ok, log_src_far_ok

    mode = _cam_select_mode()
    near_age = _source_age_ms(near_last_rx_ms, now_ms)
    far_age = _source_age_ms(far_last_rx_ms, now_ms)
    near_fresh = _source_fresh(near_last_rx_ms, now_ms)
    far_fresh = _source_fresh(far_last_rx_ms, now_ms)
    near_ok = near_fresh and (near_usable != 0)
    far_ok = far_fresh and (far_usable != 0)

    log_src_mode = mode
    log_src_near_age_ms = near_age
    log_src_far_age_ms = far_age
    log_src_near_fresh = 1 if near_fresh else 0
    log_src_far_fresh = 1 if far_fresh else 0
    log_src_near_ok = 1 if near_ok else 0
    log_src_far_ok = 1 if far_ok else 0

    if mode == "FORCE_TOP":
        desired = SRC_NEAR
        log_src_desired = desired
        log_src_allow_switch = 1 if (target_source != desired) else 0
        log_src_reason = "MODE_FORCE_TOP"
        if target_source != desired:
            target_source = desired
            target_source_label = _source_label(desired)
            _reset_obj_filter_for_source(desired)
            last_source_switch_ms = now_ms
            src_switch_count += 1
            append_log_line("SRC_SWITCH", now_ms)
            dbg_print("[UART] source switch -> %s (mode=%s)" % (target_source_label, mode))
        return desired

    if mode == "FORCE_BOTTOM":
        desired = SRC_FAR
        log_src_desired = desired
        log_src_allow_switch = 1 if (target_source != desired) else 0
        log_src_reason = "MODE_FORCE_BOTTOM"
        if target_source != desired:
            target_source = desired
            target_source_label = _source_label(desired)
            _reset_obj_filter_for_source(desired)
            last_source_switch_ms = now_ms
            src_switch_count += 1
            append_log_line("SRC_SWITCH", now_ms)
            dbg_print("[UART] source switch -> %s (mode=%s)" % (target_source_label, mode))
        return desired

    desired = target_source
    pick_reason = "AUTO_KEEP_CURRENT"
    if near_ok:
        desired = SRC_NEAR
        pick_reason = "AUTO_NEAR_OK"
    elif far_ok:
        desired = SRC_FAR
        pick_reason = "AUTO_FAR_OK"
    elif far_fresh:
        desired = SRC_FAR
        pick_reason = "AUTO_FAR_FRESH"
    elif near_fresh:
        desired = SRC_NEAR
        pick_reason = "AUTO_NEAR_FRESH"
    else:
        log_src_desired = target_source
        log_src_allow_switch = 0
        log_src_reason = "AUTO_NO_FRESH_KEEP"
        return target_source

    log_src_desired = desired
    if desired == target_source:
        log_src_allow_switch = 0
        log_src_reason = pick_reason + "|KEEP"
        return target_source

    allow_switch = False
    gate_reason = "GATE_INIT"
    if target_source == SRC_NONE:
        if desired == SRC_NEAR and (not near_ok):
            allow_switch = False
            gate_reason = "GATE_FROM_NONE_WAIT_TOP_OK"
        else:
            allow_switch = True
            gate_reason = "GATE_FROM_NONE"
    elif desired == SRC_NEAR:
        if near_ok:
            allow_switch = True
            gate_reason = "GATE_TOP_PRIORITY_OK"
        else:
            allow_switch = False
            gate_reason = "GATE_TOP_PRIORITY_WAIT_OK"
    else:
        near_unusable = near_fresh and (near_usable == 0)
        hold_ok = (not last_source_switch_ms) or (time.ticks_diff(now_ms, last_source_switch_ms) >= SRC_SWITCH_HOLD_MS)
        if near_unusable:
            allow_switch = hold_ok
            gate_reason = "GATE_NEAR_UNUSABLE_OK" if hold_ok else "GATE_NEAR_UNUSABLE_HOLD"
        else:
            allow_switch = hold_ok and (near_age >= SRC_SWITCH_TO_FAR_MS)
            gate_reason = "GATE_NEAR_TIMEOUT_OK" if allow_switch else "GATE_NEAR_TIMEOUT_WAIT"

    log_src_allow_switch = 1 if allow_switch else 0
    log_src_reason = pick_reason + "|" + gate_reason

    if allow_switch:
        target_source = desired
        target_source_label = _source_label(desired)
        _reset_obj_filter_for_source(desired)
        last_source_switch_ms = now_ms
        src_switch_count += 1
        append_log_line("SRC_SWITCH", now_ms)
        dbg_print("[UART] source switch -> %s (mode=%s)" % (target_source_label, mode))

    return target_source

def _publish_active_target(now_ms):
    global target_id, target_x, target_y, target_weight, target_usable, target_seq, last_rx_ms
    global obj_x_filt, obj_y_filt, target_source, target_source_label

    src = _select_active_source(now_ms)

    if src == SRC_NEAR:
        if not _source_fresh(near_last_rx_ms, now_ms):
            return False
        target_id = near_id
        target_x = near_x
        target_y = near_y
        target_weight = near_weight
        target_usable = near_usable
        target_seq = near_seq
        last_rx_ms = near_last_rx_ms
    elif src == SRC_FAR:
        if not _source_fresh(far_last_rx_ms, now_ms):
            return False
        target_id = far_id
        target_x = far_x
        target_y = far_y
        target_weight = far_weight
        target_usable = far_usable
        target_seq = far_seq
        last_rx_ms = far_last_rx_ms
    else:
        return False

    target_source = src
    target_source_label = _source_label(src)
    obj_x_filt = (1.0 - OBJ_ALPHA_X) * obj_x_filt + OBJ_ALPHA_X * target_x
    obj_y_filt = (1.0 - OBJ_ALPHA_Y) * obj_y_filt + OBJ_ALPHA_Y * target_y
    return True

def _poll_uart_stream(uart_dev, st, idx, fr, src, now_ms):
    if uart_dev is None:
        return st, idx, 0

    n = uart_dev.any()
    if not n:
        return st, idx, 0

    data = uart_dev.read(n)
    if not data:
        return st, idx, 0

    parsed_count = 0
    dbg_print("[%s] Received %d bytes" % (_source_label(src), n))

    for b in data:
        if st == 0:
            if b == HEAD0:
                fr[0] = b
                st = 1
                idx = 1
        elif st == 1:
            if b == HEAD1:
                fr[1] = b
                idx = 2
                st = 2
            else:
                st = 0
                idx = 0
        else:
            fr[idx] = b
            idx += 1
            if idx >= FRAME_LEN:
                res = parse_frame(fr)
                if res:
                    _update_source_cache(src, res, now_ms)
                    parsed_count += 1
                    dbg_print("[%s] Parsed: id=%d x=%d y=%d w=%.2f u=%d seq=%d" % (
                        _source_label(src), res[0], res[1], res[2], res[3], res[4], res[5]
                    ))
                else:
                    dbg_print("[%s] Parse failed" % _source_label(src))
                st = 0
                idx = 0

    return st, idx, parsed_count

def poll_object_uart():
    """Poll both UART streams and publish active object target."""
    global obj_st, obj_idx, obj_fr, obj_far_st, obj_far_idx, obj_far_fr
    global uart_obj, uart_obj_far
    global current_step, obj_detected, wireless

    if (uart_obj is None) and (uart_obj_far is None):
        return

    now_ms = time.ticks_ms()
    obj_st, obj_idx, near_cnt = _poll_uart_stream(uart_obj, obj_st, obj_idx, obj_fr, SRC_NEAR, now_ms)
    obj_far_st, obj_far_idx, far_cnt = _poll_uart_stream(uart_obj_far, obj_far_st, obj_far_idx, obj_far_fr, SRC_FAR, now_ms)

    published = _publish_active_target(time.ticks_ms())
    if (near_cnt + far_cnt) <= 0 or (not published):
        return

    if nav_state != S_DONE:
        current_step = "OBJ_DETECTED"
    obj_detected = True
    if wireless:
        send_wireless_xy_ctrl(time.ticks_ms(), force=True)



def init_log_file():
    global log_file, power_on_tag, log_last_ms
    if not ENABLE_TXT_LOG:
        return

    try:
        os.chdir(LOG_DIR)
    except Exception:
        pass

    try:
        log_file = io.open(LOG_FILE_NAME, "r+")
    except Exception:
        log_file = io.open(LOG_FILE_NAME, "w+")

    log_file.seek(0, 2)
    power_on_tag = "PWR_%d" % time.ticks_ms()
    log_file.write("\n========== POWER_ON %s ==========\n" % power_on_tag)
    log_file.write(
        "ms,step,nav_state,rotated_once,src_mode,src_active,src_desired,src_allow,src_reason,src_sw_cnt,"
        "near_age,near_fresh,near_ok,near_u,near_x,near_y,near_w,near_seq,"
        "far_age,far_fresh,far_ok,far_u,far_x,far_y,far_w,far_seq,"
        "obj_x,obj_y,obj_seq,obj_u,obj_w,"
        "align_state,align_x_raw,align_y_raw,align_x_db,align_y_db,align_db_x,align_db_y,align_db_hit_x,align_db_hit_y,"
        "aligned_cnt,aligned_need,realign_cnt,realign_need,push_en,"
        "dx,dir_x,dy,dir_y,yaw,yaw_ref,yaw_err,z_base\n"
    )
    log_file.flush()
    log_last_ms = time.ticks_ms()

def append_log_line(step_name, now_ms=None):
    global log_file, last_orbit_log_ms
    if not ENABLE_TXT_LOG:
        return
    if not log_file:
        return
    if now_ms is None:
        now_ms = time.ticks_ms()
    if step_name == "ORBITING":
        if time.ticks_diff(now_ms, last_orbit_log_ms) < ORBIT_LOG_INTERVAL_MS:
            return
        last_orbit_log_ms = now_ms
    yaw_err = yaw_ref - current_yaw
    line = (
        "%d,%s,%d,%d,%s,%s,%s,%d,%s,%d,"
        "%d,%d,%d,%d,%d,%d,%.2f,%d,"
        "%d,%d,%d,%d,%d,%d,%.2f,%d,"
        "%d,%d,%d,%d,%.2f,"
        "%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,"
        "%d,%d,%d,%d,%d,"
        "%.1f,%s,%.1f,%s,%.2f,%.2f,%.2f,%.2f\n"
    ) % (
        now_ms,
        step_name,
        nav_state,
        1 if rotated_once else 0,
        log_src_mode,
        target_source_label,
        _source_label(log_src_desired),
        log_src_allow_switch,
        log_src_reason,
        src_switch_count,
        log_src_near_age_ms,
        log_src_near_fresh,
        log_src_near_ok,
        near_usable,
        near_x,
        near_y,
        near_weight,
        near_seq,
        log_src_far_age_ms,
        log_src_far_fresh,
        log_src_far_ok,
        far_usable,
        far_x,
        far_y,
        far_weight,
        far_seq,
        target_x,
        target_y,
        target_seq,
        target_usable,
        target_weight,
        log_align_state,
        log_align_x_err_raw,
        log_align_y_err_raw,
        log_align_x_err_db,
        log_align_y_err_db,
        log_align_db_x,
        log_align_db_y,
        log_align_deadband_x,
        log_align_deadband_y,
        log_aligned_cnt,
        log_aligned_need,
        log_realign_cnt,
        log_realign_need,
        0,
        obj_dx_disp,
        obj_ctrl_x_dir,
        obj_dy_disp,
        obj_ctrl_y_dir,
        current_yaw, yaw_ref, yaw_err, move_params["Z_base"]
    )
    try:
        log_file.write(line)
        if step_name in ("SRC_SWITCH", "REALIGN_DONE_NO_PUSH", "ENTER_DONE", "PUSH_DONE", "EXIT_KEY", "LOOP_ERR", "INIT_ERR", "POWER_OFF"):
            log_file.flush()
    except Exception:
        pass

def periodic_log(now_ms):
    global log_last_ms, log_file
    if not ENABLE_TXT_LOG:
        return
    if not log_file:
        return
    if time.ticks_diff(now_ms, log_last_ms) < LOG_INTERVAL_MS:
        return
    log_last_ms = now_ms
    append_log_line(current_step, now_ms)
    try:
        log_file.flush()
    except Exception:
        pass

def close_log_file():
    global log_file
    if not ENABLE_TXT_LOG:
        return
    if not log_file:
        return
    try:
        log_file.flush()
        log_file.close()
    except Exception:
        pass
    log_file = None



def send_wireless_xy_ctrl(now_ms=None, force=False):
    global wireless, last_uart_send_ms
    global obj_x_filt, obj_y_filt, obj_dx_disp, obj_dy_disp, obj_ctrl_x_dir, obj_ctrl_y_dir
    global target_x, target_y
    if not ENABLE_WIRELESS_TX:
        return

    if not wireless:
        return

    if now_ms is None:
        now_ms = time.ticks_ms()

    if not force and time.ticks_diff(now_ms, last_uart_send_ms) < WIRELESS_TX_INTERVAL_MS:
        return

    last_uart_send_ms = now_ms
    wireless.send_str(
        "ObjX:%.1f,ObjY:%.1f,dX:%.1f,%s,dY:%.1f,%s\n" %
        (target_x, target_y, obj_dx_disp, obj_ctrl_x_dir, obj_dy_disp, obj_ctrl_y_dir)
    )
    try:
        wireless.send_oscilloscope(target_x, target_y, obj_dx_disp, obj_dy_disp)
    except Exception:
        pass













