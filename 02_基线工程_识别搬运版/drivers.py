# -*- coding: utf-8 -*-
# Driver and IO related functions.
#
# ===================== 修改说明（动态dt） =====================
# 基于「动态dt 卡尔曼滤波 方向环.py」，为姿态解算/卡尔曼滤波引入动态dt：
# 1. 移除固定 DT/halfT/kf_dt 常量，新增 DT_DEFAULT/DT_MIN/DT_MAX 保护常量
# 2. 新增全局变量 last_calc_us，用于 pit_calc_cb() 中动态计算真实 dt
# 目的：消除定时器抖动导致的积分累积误差，改善偏航角漂移
# =============================================================

def dbg_print(msg):
    if PRINT_ENABLE:
        print(msg)


# TXT日志（上电分段）
LOG_DIR = "/flash"
LOG_FILE_NAME = "bag_trace_log.txt"
log_file = None
log_last_ms = 0
power_on_tag = ""
last_orbit_log_ms = 0

# ===================== IMU姿态解算配置（动态dt改造） =====================
DT_DEFAULT = 0.01  # 默认dt回退值（10ms），仅在首次或异常时使用
DT_MIN = 0.001     # dt下限保护（1ms）
DT_MAX = 0.05      # dt上限保护（50ms）

Gyro_Gr = 0.0010653
Acc_Gr = 1 / 4096.0

FILTER_NUM = 5
Kp = 2.0
Ki = 0.01

# ===================== 航向参考（完全移植） =====================
yaw_ref = 0.0
yaw_ref_valid = False
yaw_init_count = 0

# ===================== 全局状态（移植+三轮适配） =====================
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
gyro_z = 0.0  # 原始陀螺Z轴数据（°/s）

# 动态dt时间戳（微秒）
last_calc_us = 0

# 航向误差滤波（移植）
yaw_err_filt = 0.0
YAW_ERR_ALPHA = 0.2

# 方向环输出（适配三轮：作为Z轴旋转修正量）
place_out = 0.0
cycle_count = 0  # 主循环计数

# ===================== 新增：全局定位状态（修正问题1） =====================
pos_x = 0.0  # 世界坐标 X（cm）
pos_y = 0.0  # 世界坐标 Y（cm）
yaw_world_offset = 0.0  # 上电时的世界航向参考（用于定义"正方向"）
yaw_world = 0.0  # 新增：全局声明yaw_world，解决作用域问题
# ✅ 新增：里程计积分时间戳
last_odo_ms = 0  # 上一次里程计积分的时间戳（ms）

# ================= YAW KALMAN FILTER（三轮适配修改，动态dt） =================
# kf_dt 已移除，改为函数参数动态传入

# 卡尔曼状态
kf_yaw = 0.0
kf_bias = 0.0

# 协方差矩阵 P
P00, P01 = 1.0, 0.0
P10, P11 = 0.0, 0.1

# 噪声参数
Q_yaw = 0.001
Q_bias = 0.02
R_static = 0.01

# ===================== 新增：UART1接收物体追踪数据（沙包追踪） =====================
# UART1初始化参数
HEAD0, HEAD1 = 0x2C, 0x12
TAIL = 0x5B
FRAME_LEN = 12

# ===== 物体追踪接收结果（全局）=====
target_id = -1
target_x = 0  # 图像x坐标（uint16）
target_y = 0  # 图像y坐标（uint16）
target_weight = 0.0
target_usable = 0
target_seq = 0
last_rx_ms = 0

# ===== 沙包滤波（像素）=====
obj_x_filt = 0.0  # x滤波
obj_y_filt = 0.0  # y滤波
obj_dx_disp = 0.0
obj_dy_disp = 0.0
obj_ctrl_x_dir = "HOLD"
obj_ctrl_y_dir = "HOLD"

OBJ_ALPHA_X = 0.22  # x滤波系数（略增大，减少迟滞）
OBJ_ALPHA_Y = 0.28  # y滤波系数（略增大，减少迟滞）

# ===== 沙包控制参数（像素）=====
TARGET_X = 160.0  # 目标x位置（图像中心）
TARGET_Y = 165.0  # 目标y位置（靠近小车）  185.0  已经拆分了
OBJ_X_MAX = 240
OBJ_Y_MAX = 240

OBJ_DB_X = 11.0  # x死区（像素）
OBJ_DB_Y = 14.0  # y死区（像素）

Kx = 0.13  # 横向增益（小幅提高响应）
Ky = 0.17  # 纵向增益

MAX_VC = 60.0
ENABLE_MIN_CMD_COMP = True  # 最小速度补偿开关：True开启，False关闭
MIN_VX_CMD = 10.0  # x方向最小有效速度补偿
MIN_VY_CMD = 10.0

OBJ_TIMEOUT_MS = 350  # 超时时间

# ===== 质量门控 =====
OBJ_W_MIN = 0.06  # 最小weight阈值

# 串口状态机
SRC_NONE = 0
SRC_NEAR = 1  # TOP camera -> UART5
SRC_FAR = 2   # BOTTOM camera -> UART8(LPUART8 id=7, D22/D23)
SRC_TOP = SRC_NEAR
SRC_BOTTOM = SRC_FAR
SRC_SWITCH_TO_FAR_MS = 150
SRC_SWITCH_HOLD_MS = 80

target_source = SRC_NONE
target_source_label = "NONE"
last_source_switch_ms = 0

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





# ===================== 状态机 =====================
S_IDLE = 0
S_ALIGN_OBJ = 1  # 对准沙包
S_DONE = 2
S_ORBIT_90 = 3  # 对准后绕目标公转90度
S_REALIGN = 4     # 公转后对正沙包
S_PUSH = 5        # 推沙包前进
nav_state = S_IDLE

# 常调参数集中区：按功能拆分，优先只改这里
TUNE_ALIGN = {
    "OBJ_SEEN_NEED": 4,  # 改大:更稳但更慢进入对准；改小:更快但易误触发
    "OBJ_ALIGNED_NEED": 4,  # 改大:对准更稳；改小:完成更快但抖动风险增加
    "ALIGN_TARGET_Y": 140.0,  # 改小:进公转前更远；改大:更靠近目标
}

TUNE_ORBIT = {
    # 流程/方向
    "ENABLE_ROTATE_90": True,  # False可关闭公转，直接对准后完成
    "ROTATE_CCW": True,  # True逆时针，False顺时针
    "ROTATE_ANGLE_DEG": 90.0,  # 公转目标角度（按任务可调，不固定）
    "ORBIT_TARGET_Y": 155.0,  # 公转期保距目标Y（与对准目标Y解耦）
    # 角速度曲线
    "ROTATE_Z_BASE": 5.6,  # 改大:整体更快，过冲风险上升
    "ROTATE_Z_MIN": 1.4,  # was 1.9,  # 改大:末段更有力，改小:末段更柔和
    # 停止判定（软停+硬停）
    "ORBIT_IMU_STOP_DEG": 80.0,  # was 84.0,  # 改小:更保守提前停；改大:更接近目标角
    "ORBIT_IMU_HARD_STOP_DEG": 88.8,  # was 91.0,  # 改小:强制更早停；改大:容忍更大角度
    # 公转平移与纠偏
    "ROTATE_ORBIT_VXY_MAX": 12.0,  # 改大:平移更激进，改小:轨迹更保守
    # x方向统一纠偏增益（由旧 ROTATE_ORBIT_KX + ORBIT_X_TRIM_K 合并）
    "ROTATE_ORBIT_KX_TOTAL": 0.31,
    "ROTATE_ORBIT_KY": 0.28,  # 改大:y纠偏更快，距离恢复更快
    "ROTATE_ORBIT_KZ": 0.05,  # was 0.035,  # 改大:朝向纠偏更强，可能角速波动
    # 切向速度前馈
    "ORBIT_VT_GAIN": 0.10,  # 切向速度与目标距离代理的比例
    "ROTATE_ORBIT_ERR_SLOW": 40.0,  # 改小:更容易触发降速，改大:更激进
    # 旋转期视觉跟踪死区
    "ROTATE_TRACK_DB_X": 16.0,  # was 4.0,  # 改小:x跟踪更灵敏，改大:更抗噪
    # 说明：Y方向跟踪死区由 X 方向死区按比例推导，避免重复参数。
    # 进入公转窗口（防止过近/过偏就开转）
    "ORBIT_ENTRY_X_TOL": 12.0,  # 改小:更严格，改大:更容易进公转
    # 说明：Y 窗口由 ORBIT_TARGET_Y 自动推导（min=target-25, max=target）。
}

TUNE_SEARCH = {
    "ORBIT_SEARCH_Z": 2.2,  # 改大:找回更快，可能扰动更大
    "ORBIT_SEARCH_VY": -3.5,  # 负值更后退扩视野，绝对值改大:后退更明显
    "ORBIT_SEARCH_Z_ONLY_MS": 450,  # 丢目标前段只转向，后段再平移
    "ORBIT_LOST_ABORT_MS": 2000,  # 改大:搜索更久再重试；改小:更快回到重对准
}

TUNE_PUSH = {
    "PUSH_DIST_CM": 150.0,
    "PUSH_VC": 20.0,
    "PUSH_LOST_COAST_MS": 500,
    # 说明：推沙横向死区与 REALIGN 连续命中阈值均复用主对准逻辑。
}



rotated_once = False  # 本轮是否已执行过旋转
rot_progress_deg = 0.0  # 公转已累计角度（每周期按IMU累积）
rot_prev_yaw = 0.0  # 上一帧yaw（仅用于累计角度）
orbit_last_seen_ms = 0  # 最近一次看到目标时间
orbit_radius_proxy = 60.0  # 对准时记录的半径代理量
orbit_vt_ref = 5.0  # 几何前馈切向速度

# 连续看到物体计数（防止抖动）
obj_seen_cnt = 0
obj_aligned_cnt = 0  # 连续对准计数
orbit_entry_cnt = 0  # 进公转窗口连续命中计数

push_start_x = 0.0
push_start_y = 0.0
push_lost_ms = 0
push_last_vx = 0.0
push_last_vy = 0.0
realign_cnt = 0


# ===================== 三轮速度环参数（保留原三轮配置） =====================
BASE_TICK = 10
ENC_PERIOD = 5
PRINT_CYCLE = 10

# 初始目标速度
TARGET_SPEED_1 = 0
TARGET_SPEED_2 = 0
TARGET_SPEED_3 = 0

# PWM前馈参数
PWM_FF_GAIN_1 = 270
PWM_FF_GAIN_2 = 270
PWM_FF_GAIN_3 = 270

# 弱PI参数
Kp1 = 20.0
Ki1 = 0.05
Kp2 = 20.0
Ki2 = 0.05
Kp3 = 15.0
Ki3 = 0.03

# PWM限幅
PWM_MIN = -7500
PWM_MAX = 7500

# PI积分限幅（与小车走正方行一致）
INTEGRAL_LIMIT = 1000.0

# 三轮全局变量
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

# 🛠️ 必须修1：将方向环参数和move_params移到place_pid()之前
# ===================== 方向环参数（适配三轮） =====================
place_kp = 0.2  # ✅ 建议改3：降低方向环增益，减少平移干扰
place_gyro_kd = 0.05
DIR_OUT_MAX = 8.0  # 三轮Z轴旋转量上限（适配move函数的Z范围）
DIR_OUT_MIN = -8.0
ERROR_DEAD_ZONE = 0.2
ENABLE_MIN_DIR_OUT = False
MIN_DIR_OUT = 1.0

# ===================== 新增：全向移动动态参数（替代原固定base_Vc/base_theta） =====================
# 全局运动参数
move_params = {
    "Vc": 0.0,  # 线速度（0~20，根据小车性能调整）
    "theta": 90.0,  # 运动方向（度）：90°前/0°左/180°右/270°后
    "Z_base": 0.0  # 基础旋转量（主动旋转时使用）
}

# 速度平滑参数
SPEED_SMOOTH_ALPHA = 0.30  # 🔧 降低响应速度，增加平滑性（原0.45→0.30）
last_Vc = 0.0
last_theta = 90.0

# ===================== 上位机状态变量 =====================
current_step = "IDLE"  # 当前步骤
obj_detected = False  # 是否识别到物体
wireless = None  # 无线串口对象


# ===================== 卡尔曼更新函数（三轮适配：静止判断改为三轮速+线速度） =====================

def update_lcd_running_data():
    """更新LCD显示三轮小车运行数据（新增物体追踪数据显示）"""
    global lcd, current_pitch, current_roll, current_yaw, yaw_ref
    global speed_1, speed_2, speed_3, out_1, out_2, out_3
    global yaw_ref_valid, yaw_err_filt, place_out, move_params, pos_x, pos_y, yaw_world
    global obj_x_filt, obj_y_filt, obj_dx_disp, obj_dy_disp, obj_ctrl_x_dir, obj_ctrl_y_dir

    # 第一行：航向相关（黄色 0xFFE0）
    ref_status = "Locked" if yaw_ref_valid else "Unlocked"
    line1 = "Yaw Ref:%.2f°(%8s)" % (yaw_ref, ref_status)
    line1_fixed = fixed_length_str(line1, 28)
    lcd.str16(0, 0, line1_fixed, 0xFFE0)

    # 第二行：姿态角（白色 0xFFFF）
    line2 = "Pitch:%.2f°  Roll:%.2f°" % (current_pitch, current_roll)
    line2_fixed = fixed_length_str(line2, 28)
    lcd.str16(0, 20, line2_fixed, 0xFFFF)

    # 第三行：卡尔曼Yaw+误差（青色 0x07FF）
    line3 = "Yaw:%.2f°  Err:%.2f°" % (current_yaw, yaw_err_filt)
    line3_fixed = fixed_length_str(line3, 28)
    lcd.str16(0, 40, line3_fixed, 0x07FF)

    # 第四行：三轮速（红色 0xF800）
    line4 = "Spd1:%.1f  Spd2:%.1f  Spd3:%.1f" % (speed_1, speed_2, speed_3)
    line4_fixed = fixed_length_str(line4, 28)
    lcd.str16(0, 60, line4_fixed, 0xF800)

    # 第五行：运动参数+Z修正量（绿色 0x07E0）
    line5 = "Vc:%.1f Dir:%.0f° Z:%.2f" % (move_params["Vc"], move_params["theta"], place_out)
    line5_fixed = fixed_length_str(line5, 28)
    lcd.str16(0, 80, line5_fixed, 0x07E0)

    # 第六行：X/Y坐标（蓝色 0x001F）
    line6 = "ObjX:%6.1f ObjY:%6.1f" % (obj_x_filt, obj_y_filt)
    line6_fixed = fixed_length_str(line6, 28)
    lcd.str16(0, 100, line6_fixed, 0x001F)

    # 第七行：物体滤波后数据（紫色 0xA514）
    line7 = "dX:%5.1f %-5s dY:%5.1f %-4s" % (obj_dx_disp, obj_ctrl_x_dir, obj_dy_disp, obj_ctrl_y_dir)
    line7_fixed = fixed_length_str(line7, 28)
    lcd.str16(0, 120, line7_fixed, 0xA514)


# ===================== 三轮全向正运动学函数 =====================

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
    """解析物体追踪数据帧"""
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

    # 防呆：有效目标时坐标必须在图像范围内，超范围判为协议不匹配/坏帧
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

def _source_fresh(last_ms, now_ms):
    return last_ms and (time.ticks_diff(now_ms, last_ms) <= OBJ_TIMEOUT_MS)

def _update_source_cache(src, res, now_ms):
    global near_id, near_x, near_y, near_weight, near_usable, near_seq, near_last_rx_ms
    global far_id, far_x, far_y, far_weight, far_usable, far_seq, far_last_rx_ms

    if src == SRC_NEAR:
        near_id, near_x, near_y, near_weight, near_usable, near_seq = res
        near_last_rx_ms = now_ms
    elif src == SRC_FAR:
        far_id, far_x, far_y, far_weight, far_usable, far_seq = res
        far_last_rx_ms = now_ms

def _select_active_source(now_ms):
    global target_source, target_source_label, last_source_switch_ms
    global near_usable, far_usable, near_last_rx_ms

    near_fresh = _source_fresh(near_last_rx_ms, now_ms)
    far_fresh = _source_fresh(far_last_rx_ms, now_ms)
    near_ok = near_fresh and (near_usable != 0)
    far_ok = far_fresh and (far_usable != 0)

    desired = target_source
    if near_ok:
        desired = SRC_NEAR
    elif far_ok:
        desired = SRC_FAR
    elif near_fresh:
        desired = SRC_NEAR
    elif far_fresh:
        desired = SRC_FAR
    else:
        return target_source

    if desired == target_source:
        return target_source

    allow_switch = False
    if target_source == SRC_NONE:
        allow_switch = True
    elif desired == SRC_NEAR:
        allow_switch = True
    else:
        near_age = 0x7FFFFFFF if not near_last_rx_ms else time.ticks_diff(now_ms, near_last_rx_ms)
        near_unusable = near_fresh and (near_usable == 0)
        hold_ok = (not last_source_switch_ms) or (time.ticks_diff(now_ms, last_source_switch_ms) >= SRC_SWITCH_HOLD_MS)
        if near_unusable:
            allow_switch = hold_ok
        else:
            allow_switch = hold_ok and (near_age >= SRC_SWITCH_TO_FAR_MS)

    if allow_switch:
        target_source = desired
        target_source_label = _source_label(desired)
        last_source_switch_ms = now_ms
        dbg_print("[UART] source switch -> %s" % target_source_label)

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
    """轮询双UART接收物体追踪数据"""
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


# ===================== 运行日志（TXT） =====================

def init_log_file():
    global log_file, power_on_tag, log_last_ms
    if not ENABLE_TXT_LOG:
        return

    try:
        os.chdir(LOG_DIR)
    except Exception:
        pass

    try:
        # 先尝试以 r+ 打开，避免 w+ 覆盖原日志（参考文件读写例程）
        log_file = io.open(LOG_FILE_NAME, "r+")
    except Exception:
        log_file = io.open(LOG_FILE_NAME, "w+")

    # 统一追加到文件末尾
    log_file.seek(0, 2)
    power_on_tag = "PWR_%d" % time.ticks_ms()
    log_file.write("\n========== POWER_ON %s ==========\n" % power_on_tag)
    log_file.write("ms,step,nav_state,rotated_once,obj_x,obj_y,dx,dir_x,dy,dir_y,usable,weight,yaw,yaw_ref,yaw_err,z_base\n")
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
    line = "%d,%s,%d,%d,%.1f,%.1f,%.1f,%s,%.1f,%s,%d,%.2f,%.2f,%.2f,%.2f,%.2f\n" % (
        now_ms,
        step_name,
        nav_state,
        1 if rotated_once else 0,
        target_x, target_y,
        obj_dx_disp, obj_ctrl_x_dir,
        obj_dy_disp, obj_ctrl_y_dir,
        target_usable, target_weight,
        current_yaw, yaw_ref, yaw_err, move_params["Z_base"]
    )
    try:
        log_file.write(line)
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


# ===================== 新增：物体追踪控制相关函数（核心新增） =====================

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










