

# ===================== 导入必要库（整合三轮+两轮IMU/LCD） =====================
from machine import *
from seekfree import IMU660RX, MOTOR_CONTROLLER
from smartcar import ticker, encoder
from display import *
import gc
import time
import math
import os
import io

# ===================== IMU姿态解算配置（完全移植） =====================
DT_DEFAULT = 0.01  # 10ms
DT_MIN = 0.001
DT_MAX = 0.05
last_calc_us = 0
last_dt_ms = DT_DEFAULT * 1000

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

# ===================== 目标位置控制 =====================
target_x = 0.0
target_y = 0.0
move_active = False
square_active = False
square_step = 0
SQUARE_SIDE_CM = 150.0
SQUARE_SPEED = 22.0

# ===================== 运行日志配置（参考 E08 文件读写示例） =====================
LOG_DIR = "/flash"
LOG_FILE_NAME = "car_run_log.csv"
LOG_INTERVAL_MS = 1000
LOG_FLUSH_EVERY = 5
log_file = None
log_last_ms = 0
log_pending_count = 0

# ===================== 修复问题3：航向漂移抑制参数 =====================
# ===================== 漂移抑制参数 =====================
DRIFT_CFG = {
    "PURE_DIRECTION_RATIO": 5.0,     # 纯方向判断的阈值：主方向/其他方向 > ratio
    "VEL_THRESH": 0.5,               # 最小速度阈值（cm/s）
    "SUPPRESSION_FACTOR": 0.1        # 漂移抑制因子：0.1保留10%
}

# 历史运动状态（用于平滑判断）
vx_body_filtered = 0.0  # 滤波后的车体X速度
vy_body_filtered = 0.0  # 滤波后的车体Y速度
VELOCITY_FILTER_ALPHA = 0.2  # 速度滤波系数

# 到达判断参数（简化版）
ARRIVAL_THRESHOLD = 2.5  # 到达判断阈值（cm）

# ================= YAW KALMAN FILTER（三轮适配修改） =================

# 卡尔曼状态
kf_yaw = 0.0
kf_bias = 0.0

# 协方差矩阵 P
P00, P01 = 1.0, 0.0
P10, P11 = 0.0, 0.1

# 噪声参数（优化以提高航向精度）
Q_yaw = 0.001
Q_bias = 0.015  # 略减小，让bias更快收敛
R_static = 0.008  # 略减小，更强约束静止时的yaw

# ===================== 新增：运动模式配置（核心修改） =====================
# 定义运动模式列表（静止为第一个）
MODES = [
    {"name": "STOP", "func": lambda: stop_move(), "text": "Stopped"},
    {"name": "FORWARD", "func": lambda: move_forward(10.0), "text": "Moving Forward"},
    {"name": "DIAG_45", "func": lambda: move_diag_forward_left(8.0), "text": "Diag 45° Forward"},
    {"name": "LEFT", "func": lambda: move_left(8.0), "text": "Moving Left"},
    {"name": "RIGHT", "func": lambda: move_right(8.0), "text": "Moving Right"},

]
current_mode_idx = 0  # 当前模式索引（初始为静止）


# 卡尔曼更新函数（三轮适配：静止判断改为三轮速+线速度）
def yaw_kalman_update(gyro_z, speed_1, speed_2, speed_3, Vc, dt):
    global kf_yaw, kf_bias
    global P00, P01, P10, P11

    # 保存预测前的yaw
    yaw_pred = kf_yaw

    # 1. 预测（原有逻辑不变）
    kf_yaw += (gyro_z - kf_bias) * dt

    # 协方差预测
    P00 += dt * (dt * P11 - P01 - P10 + Q_yaw)
    P01 -= dt * P11
    P10 -= dt * P11
    P11 += Q_bias

    # 2. 三轮静止判断（适配修改）
    static_cond = (
            abs(gyro_z) < 0.5 and  # 陀螺Z轴无转动
            Vc < 1.0 and  # 线速度接近0
            abs(speed_1) < 1.0 and abs(speed_2) < 1.0 and abs(speed_3) < 1.0  # 三轮速都极小
    )

    if static_cond:
        # 3. 观测更新（约束Δyaw≈0）
        z = kf_yaw - yaw_pred  # Δyaw，期望其接近0

        S = P00 + R_static
        K0 = P00 / S
        K1 = P10 / S

        # 更新状态
        kf_yaw -= K0 * z
        kf_bias -= K1 * z

        # 协方差更新
        P00 -= K0 * P00
        P01 -= K0 * P01
        P10 -= K1 * P00
        P11 -= K1 * P01

        # 条件阻尼
        kf_bias *= 0.999

    return kf_yaw


# ===================== 新增：三轮全向正运动学函数 =====================
def omni_forward_kinematics(s1, s2, s3):
    """
    三轮全向正运动学（与move_with_heading互逆）
    输入：三个轮速（encoder速度）
    输出：车体坐标系速度 vx_body, vy_body
    """
    vx = (2.0 / 3.0) * (s3 - 0.5 * s1 - 0.5 * s2)
    vy = (2.0 / 3.0) * (math.sqrt(3) / 2.0) * (s1 - s2)
    return vx, vy


# ===================== 辅助函数（完全移植） =====================
def fixed_length_str(s, length):
    s_trunc = s[:length]
    space_num = length - len(s_trunc)
    s_fixed = s_trunc + ' ' * space_num
    return s_fixed


# ===================== IMU滤波+姿态解算（完全移植） =====================
def sliding_filter(new_acc, new_gyro):
    global acc_buf, gyro_buf
    acc_buf.pop(0)
    gyro_buf.pop(0)
    acc_buf.append(list(new_acc))
    gyro_buf.append(list(new_gyro))

    avg_acc = [
        sum(s[0] for s in acc_buf) / FILTER_NUM,
        sum(s[1] for s in acc_buf) / FILTER_NUM,
        sum(s[2] for s in acc_buf) / FILTER_NUM
    ]
    return avg_acc, new_gyro


def mahony_update(gyro, acc, dt):
    global q0, q1, q2, q3, exInt, eyInt, ezInt, gyro_z

    # 转换单位（rad/s）
    gx, gy, gz = [v * Gyro_Gr for v in gyro]
    ax, ay, az = [v * Acc_Gr for v in acc]

    # 归一化加速度
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 1e-6:
        return 0, 0, 0
    ax /= norm
    ay /= norm
    az /= norm

    # 四元数重力向量
    vx = 2 * (q1 * q3 - q0 * q2)
    vy = 2 * (q0 * q1 + q2 * q3)
    vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3

    # 误差计算
    ex = ay * vz - az * vy
    ey = az * vx - ax * vz
    ez = ax * vy - ay * vx

    # 积分零漂补偿
    exInt += ex * Ki * dt
    eyInt += ey * Ki * dt
    ezInt += ez * Ki * dt

    # 修正陀螺仪读数
    gx += Kp * ex + exInt
    gy += Kp * ey + eyInt
    gz += Kp * ez + ezInt

    # 四元数微分更新
    halfT = dt * 0.5
    q0 += (-q1 * gx - q2 * gy - q3 * gz) * halfT
    q1 += (q0 * gx + q2 * gz - q3 * gy) * halfT
    q2 += (q0 * gy - q1 * gz + q3 * gx) * halfT
    q3 += (q0 * gz + q1 * gy - q2 * gx) * halfT

    # 四元数归一化
    norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    if norm > 1e-6:
        q0 /= norm
        q1 /= norm
        q2 /= norm
        q3 /= norm

    # 转换为欧拉角（度）
    roll = math.degrees(math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q0 * q2 - q3 * q1)))))
    mahony_yaw = math.degrees(math.atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)))

    # 仅保留陀螺Z轴原始数据（转换为°/s）
    gyro_z = math.degrees(gz)

    return pitch, roll, mahony_yaw


def pose_calculate(imu_data, dt):
    global current_yaw, current_pitch, current_roll, gyro_z

    if sum(abs(v) for v in imu_data) < 1e-6:
        return current_pitch, current_roll, current_yaw

    # IMU660RX 坐标系映射
    imu_ax, imu_ay, imu_az = imu_data[0], imu_data[1], imu_data[2]
    imu_gx, imu_gy, imu_gz = imu_data[3], imu_data[4], imu_data[5]

    # 坐标转换（Mahony要求机体系）
    raw_acc = (imu_ay, -imu_ax, -imu_az)
    raw_gyro = (imu_gy, -imu_gx, -imu_gz)

    # 加速度滑动滤波
    filt_acc, raw_gyro = sliding_filter(raw_acc, raw_gyro)

    # 姿态解算（仅用Mahony解算Pitch/Roll，Yaw由卡尔曼提供）
    pitch, roll, mahony_yaw = mahony_update(raw_gyro, filt_acc, dt)

    # 减去零漂初始偏移（仅Pitch/Roll）
    pitch -= AngleOffset_Pit
    roll -= AngleOffset_Rol

    # 更新全局姿态角
    current_pitch = pitch
    current_roll = roll

    return pitch, roll, mahony_yaw


# ---------------------- 初始偏移校准（新增蜂鸣器提示） ----------------------
def calibrate_offset(imu, sample_times=50):
    global AngleOffset_Pit, AngleOffset_Rol, AngleOffset_Yaw, lcd, beep
    pit_sum, rol_sum, yaw_sum = 0.0, 0.0, 0.0

    # LCD显示校准提示
    lcd.clear(0x0000)
    lcd.str24(10, 20, "Calibrating Offset...", 0xFFFF)
    lcd.str16(10, 50, "Keep IMU Still!", 0x07E0)
    print("正在校准初始偏移，请保持IMU静止...")

    for _ in range(sample_times):
        imu_data = imu.get()
        pitch, roll, yaw = pose_calculate(imu_data, DT_DEFAULT)
        pit_sum += pitch
        rol_sum += roll
        yaw_sum += yaw
        time.sleep_ms(10)

    # 平均偏移量
    AngleOffset_Pit = pit_sum / sample_times
    AngleOffset_Rol = rol_sum / sample_times
    AngleOffset_Yaw = yaw_sum / sample_times

    # LCD显示校准完成
    lcd.clear(0x0000)
    lcd.str24(10, 20, "Offset Calibrated", 0xFFFF)
    lcd.str16(10, 50, f"Pitch:{AngleOffset_Pit:.2f}°", 0xF800)
    lcd.str16(10, 70, f"Roll:{AngleOffset_Rol:.2f}°", 0x07E0)
    lcd.str16(10, 90, f"Yaw:{AngleOffset_Yaw:.2f}°", 0x001F)
    time.sleep_ms(1000)

    # 新增：校准完成后蜂鸣器响一声
    beep.high()
    time.sleep_ms(100)
    beep.low()

    print(f"初始偏移校准完成 - 偏移量：Pitch={AngleOffset_Pit:.2f}, Roll={AngleOffset_Rol:.2f}, Yaw={AngleOffset_Yaw:.2f}")


# ===================== 方向环参数（适配三轮） =====================
place_kp = 0.5  # 三轮适配：适当减小，避免旋转过强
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
SPEED_SMOOTH_ALPHA = 0.2  # 0~1，越小越平滑
last_Vc = 0.0
last_theta = 90.0


# 动态设置运动参数函数
def set_move_params(Vc, theta, Z_base=0.0):
    """
    动态设置全向移动参数
    :param Vc: 线速度（建议0~20）
    :param theta: 运动方向（度）
    :param Z_base: 基础旋转速度
    """
    global move_params
    move_params["Vc"] = max(0.0, min(float(Vc), 22.0))  # 限幅
    move_params["theta"] = float(theta) % 360.0  # 角度归一化
    move_params["Z_base"] = float(Z_base)
    print(f"运动参数更新：线速度={move_params['Vc']}, 方向={move_params['theta']:.0f}°, 基础旋转={move_params['Z_base']}")


# ===================== 新增：常用全向移动指令（易用性封装） =====================
def move_forward(Vc):
    """向前移动（保持航向）"""
    set_move_params(Vc, 90.0)


def move_left(Vc):
    """向左平移（保持航向）"""
    set_move_params(Vc, 180.0)


def move_right(Vc):
    """向右平移（保持航向）"""
    set_move_params(Vc, 0.0)


def move_backward(Vc):
    """向后移动（保持航向）"""
    set_move_params(Vc, 270.0)


def move_diag_forward_left(Vc):
    """斜前左移动（45°）"""
    set_move_params(Vc, 45.0)


def move_diag_forward_right(Vc):
    """斜前右移动（135°）"""
    set_move_params(Vc, 135.0)


def stop_move():
    """停止移动（保留航向参考）- 修正问题2：移除未定义的stop()调用"""
    set_move_params(0.0, 90.0, 0.0)


def init_log_file():
    global log_file

    try:
        os.chdir(LOG_DIR)
    except Exception:
        pass

    try:
        # 先尝试以 r+ 打开，避免 w+ 覆盖原数据（参考 E08 注释）
        log_file = io.open(LOG_FILE_NAME, "r+")
    except Exception:
        log_file = io.open(LOG_FILE_NAME, "w+")

    log_file.seek(0, 0)
    first_line = log_file.readline()
    if not first_line:
        log_file.seek(0, 0)
        log_file.write \
            ("t_ms,pos_x_cm,pos_y_cm,yaw_deg,yaw_err_deg,vc,theta_deg,z_corr,spd1,spd2,spd3,tgt1,tgt2,tgt3,move_active,square_active,square_step,target_x_cm,target_y_cm,err_x_cm,err_y_cm,dt_ms\n")
        log_file.flush()

    # 后续统一追加到文件末尾
    log_file.seek(0, 2)
    print("日志文件已就绪：/flash/" + LOG_FILE_NAME)


def log_key_params():
    global log_last_ms, log_pending_count

    if log_file is None:
        return

    now_ms = time.ticks_ms()
    if time.ticks_diff(now_ms, log_last_ms) < LOG_INTERVAL_MS:
        return
    log_last_ms = now_ms

    move_flag = 1 if move_active else 0
    square_flag = 1 if square_active else 0
    dx_err = target_x - pos_x
    dy_err = target_y - pos_y
    line = (
            "%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f\n" % (
                now_ms, pos_x, pos_y, current_yaw, yaw_err_filt,
                move_params["Vc"], move_params["theta"], place_out,
                speed_1, speed_2, speed_3,
                TARGET_SPEED_1, TARGET_SPEED_2, TARGET_SPEED_3,
                move_flag, square_flag, square_step, target_x, target_y, dx_err, dy_err, last_dt_ms)
    )
    log_file.write(line)
    log_pending_count += 1
    if log_pending_count >= LOG_FLUSH_EVERY:
        log_file.flush()
        log_pending_count = 0


def start_square():
    global square_active, square_step, move_active, target_x, target_y
    square_active = True
    square_step = 0
    target_x = pos_x
    target_y = pos_y + SQUARE_SIDE_CM
    move_forward(SQUARE_SPEED)
    move_active = True
    print("C9: 开始1m正方形路径 1/4")


def advance_square():
    global square_active, square_step, move_active, target_x, target_y
    square_step += 1

    if square_step >= 4:
        square_active = False
        move_active = False
        stop_move()
        print("C9: 1m正方形路径完成")
        return

    if square_step == 1:
        target_x = pos_x + SQUARE_SIDE_CM
        target_y = pos_y
        move_right(SQUARE_SPEED)
    elif square_step == 2:
        target_x = pos_x
        target_y = pos_y - SQUARE_SIDE_CM
        move_backward(SQUARE_SPEED)
    else:
        target_x = pos_x - SQUARE_SIDE_CM
        target_y = pos_y
        move_left(SQUARE_SPEED)

    move_active = True
    print(f"C9: 1m正方形路径 {square_step + 1}/4")


# ===================== 三轮速度环参数（保留原三轮配置） =====================
BASE_TICK = 10
ENC_PERIOD = 2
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

# 三轮全局变量（修复PI：新增积分变量）
err_1 = err_1_last = 0
err_2 = err_2_last = 0
err_3 = err_3_last = 0
out_1 = 0
out_2 = 0
out_3 = 0
speed_1 = speed_2 = speed_3 = 0
ticker_count = 0
print_flag = False

# ===================== 修复PI：新增积分变量 =====================
integral_1 = 0.0
integral_2 = 0.0
integral_3 = 0.0
INTEGRAL_LIMIT = 1000.0  # 积分限幅，防止积分饱和

# ===================== 方向环PID（适配三轮） =====================
def place_pid(error):
    global place_out

    if abs(error) < ERROR_DEAD_ZONE:
        error = 0.0

    # 方向环输出：作为Z轴旋转修正量
    place_out = place_kp * error - place_gyro_kd * gyro_z

    # 最小输出保持（适配动态Vc）
    if ENABLE_MIN_DIR_OUT and error != 0.0 and abs(move_params["Vc"]) < 5:
        if 0 < place_out < MIN_DIR_OUT:
            place_out = MIN_DIR_OUT
        elif -MIN_DIR_OUT < place_out < 0:
            place_out = -MIN_DIR_OUT

    # 限幅（适配三轮Z轴范围）
    place_out = max(DIR_OUT_MIN, min(place_out, DIR_OUT_MAX))


# ===================== 优化：带速度平滑的全向运动函数 =====================
def move_with_heading(Vc, theta, Z_base=0):
    """
    带航向保持的三轮全向运动函数（新增速度平滑+Vc=0原地旋转）
    :param Vc: 线速度
    :param theta: 运动方向（度）
    :param Z_base: 基础旋转速度
    """
    global TARGET_SPEED_1, TARGET_SPEED_2, TARGET_SPEED_3, place_out, last_Vc, last_theta

    theta = float(theta) % 360.0

    # 关键修复：从静止起步时，方向角不再沿用历史值平滑，避免首段“斜着起步”
    if abs(last_Vc) < 0.5 and Vc > 0:
        last_theta = theta

    # 速度平滑过渡（避免急加减速抖动）
    smooth_Vc = (1 - SPEED_SMOOTH_ALPHA) * last_Vc + SPEED_SMOOTH_ALPHA * Vc
    smooth_theta = (1 - SPEED_SMOOTH_ALPHA) * last_theta + SPEED_SMOOTH_ALPHA * theta
    last_Vc = smooth_Vc
    last_theta = smooth_theta

    # 叠加方向环修正量（低速时降低修正强度）
    Z_corr = place_out * (1.0 if smooth_Vc > 0 else 0.8)
    Z = Z_base + Z_corr

    theta_rad = math.radians(smooth_theta)

    # 分解小车整体速度到x/y轴
    vx = smooth_Vc * math.cos(theta_rad)
    vy = smooth_Vc * math.sin(theta_rad)

    # 标准全向轮速度分解公式
    t1 = -vx * math.sin(math.radians(30)) + vy * math.cos(math.radians(30)) + Z
    t2 = -vx * math.sin(math.radians(150)) + vy * math.cos(math.radians(150)) + Z
    t3 = -vx * math.sin(math.radians(270)) + vy * math.cos(math.radians(270)) + Z

    # 修正方向（原前进后退反的问题）
    t1 = -t1
    t2 = -t2
    t3 = -t3

    # Vc>0时才归一化（避免原地旋转速度被缩放）
    if smooth_Vc > 0:
        max_v = max(abs(t1), abs(t2), abs(t3))
        if max_v > smooth_Vc:
            scale = smooth_Vc / max_v
            t1 *= scale
            t2 *= scale
            t3 *= scale

    # 更新目标速度
    TARGET_SPEED_1 = int(round(t1))
    TARGET_SPEED_2 = int(round(t2))
    TARGET_SPEED_3 = int(round(t3))


# ===================== 紧急停止函数 =====================
def stop():
    """紧急停止小车"""
    global TARGET_SPEED_1, TARGET_SPEED_2, TARGET_SPEED_3
    TARGET_SPEED_1 = TARGET_SPEED_2 = TARGET_SPEED_3 = 0
    motor_1.duty(0)
    motor_2.duty(0)
    motor_3.duty(0)
    print("🛑 小车已停止")


# ===================== 定时器采集（IMU+三轮编码器） =====================
def pit_capture_cb(t):
    global imu_data_cache, encoder_1_cache, encoder_2_cache, encoder_3_cache, capture_flag
    try:
        imu_data_cache = imu.get()
        encoder_1_cache = encoder_1.get()
        encoder_2_cache = encoder_2.get()
        encoder_3_cache = encoder_3.get()
        capture_flag = True
    except Exception as e:
        print(f"采集数据出错：{e}")
        capture_flag = False


# ===================== 定时器计算（整合姿态+卡尔曼+方向环+速度环+航向漂移抑制） =====================
def pit_calc_cb(t):
    global speed_1, speed_2, speed_3, out_1, out_2, out_3
    global err_1_last, err_2_last, err_3_last, ticker_count, print_flag
    global yaw_ref, yaw_ref_valid, yaw_init_count, current_yaw
    global yaw_err_filt, gyro_z, running, pos_x, pos_y, yaw_world_offset, yaw_world  # 修正问题1：添加yaw_world到global
    global integral_1, integral_2, integral_3  # 修复PI：添加积分变量
    global vx_body_filtered, vy_body_filtered  # 修复问题3：用于漂移检测
    global move_active, target_x, target_y, square_active, square_step  # 添加缺失的global声明
    global last_calc_us, last_dt_ms

    if not running or not capture_flag:
        stop()
        return

    now_us = time.ticks_us()
    if last_calc_us == 0:
        dt = DT_DEFAULT
    else:
        dt = time.ticks_diff(now_us, last_calc_us) * 1e-6
        if dt < DT_MIN or dt > DT_MAX:
            dt = DT_DEFAULT
    global last_calc_us, last_dt_ms
    last_calc_us = now_us
    last_dt_ms = dt * 1000

    # 1. 姿态解算（更新Pitch/Roll、Gyro_Z）
    pitch, roll, mahony_yaw = pose_calculate(imu_data_cache, dt)

    # 2. 卡尔曼更新yaw（三轮适配：传入动态Vc）
    current_yaw = yaw_kalman_update(gyro_z, speed_1, speed_2, speed_3, move_params["Vc"], dt)

    # 3. 航向参考初始化
    if not yaw_ref_valid:
        yaw_init_count += 1
        if yaw_init_count >= 50:
            yaw_ref = current_yaw
            yaw_world_offset = current_yaw  # 新增：记录世界正方向零点
            yaw_ref_valid = True
            print(f"航向参考已锁定（世界0°）：{yaw_ref:.2f}°")
            # 初始化默认运动参数（静止）
            stop_move()
        else:
            return

    yaw_world = current_yaw - yaw_world_offset
    if yaw_world > 180:
        yaw_world -= 360
    elif yaw_world < -180:
        yaw_world += 360

    # 4. 航向误差计算+滤波（修正方向）
    err = yaw_ref - current_yaw
    if err > 180:
        err -= 360
    elif err < -180:
        err += 360
    yaw_err_filt = (1 - YAW_ERR_ALPHA) * yaw_err_filt + YAW_ERR_ALPHA * err

    # 5. 方向环PID计算（输出Z轴修正量）
    place_pid(yaw_err_filt)

    # 6. 三轮速度环计算（修复PI：标准PI控制）
    ticker_count += 1
    if ticker_count % ENC_PERIOD == 0:
        # 读取编码器速度
        speed_1 = encoder_1_cache
        speed_2 = encoder_2_cache
        speed_3 = encoder_3_cache

        # 计算PWM前馈
        pwm_ff_1 = TARGET_SPEED_1 * PWM_FF_GAIN_1
        pwm_ff_2 = TARGET_SPEED_2 * PWM_FF_GAIN_2
        pwm_ff_3 = TARGET_SPEED_3 * PWM_FF_GAIN_3

        # 计算误差
        err_1 = TARGET_SPEED_1 - speed_1
        err_2 = TARGET_SPEED_2 - speed_2
        err_3 = TARGET_SPEED_3 - speed_3

        # ===================== 修复PI：标准PI控制算法 =====================
        # 积分项累积（乘以时间步长DT）
        integral_1 += Ki1 * err_1 * dt
        integral_2 += Ki2 * err_2 * dt
        integral_3 += Ki3 * err_3 * dt

        # 积分限幅
        integral_1 = max(-INTEGRAL_LIMIT, min(integral_1, INTEGRAL_LIMIT))
        integral_2 = max(-INTEGRAL_LIMIT, min(integral_2, INTEGRAL_LIMIT))
        integral_3 = max(-INTEGRAL_LIMIT, min(integral_3, INTEGRAL_LIMIT))

        # 最终输出 = 比例项 + 积分项
        out_1 = Kp1 * err_1 + integral_1
        out_2 = Kp2 * err_2 + integral_2
        out_3 = Kp3 * err_3 + integral_3

        # 最终PWM
        pwm_1 = pwm_ff_1 + out_1
        pwm_2 = pwm_ff_2 + out_2
        pwm_3 = pwm_ff_3 + out_3

        # PWM限幅
        pwm_1 = min(max(pwm_1, PWM_MIN), PWM_MAX)
        pwm_2 = min(max(pwm_2, PWM_MIN), PWM_MAX)
        pwm_3 = min(max(pwm_3, PWM_MIN), PWM_MAX)

        # 输出到电机
        motor_1.duty(int(pwm_1))
        motor_2.duty(int(pwm_2))
        motor_3.duty(int(pwm_3))

        # X/Y方向独立缩放因子（根据你的实测值计算）
        wheel_speed_scale_x = 1.111  # X轴（右移）标定值
        wheel_speed_scale_y = 1.114  # Y轴（前进）标定值

        # 1. 三轮轮速 → 车体坐标系速度（基础转换）
        vx_body, vy_body = omni_forward_kinematics(
            speed_1,
            speed_2,
            speed_3
        )

        # 2. 速度滤波（用于漂移检测）
        vx_body_filtered = (1 - VELOCITY_FILTER_ALPHA) * vx_body_filtered + VELOCITY_FILTER_ALPHA * vx_body
        vy_body_filtered = (1 - VELOCITY_FILTER_ALPHA) * vy_body_filtered + VELOCITY_FILTER_ALPHA * vy_body

        # 3. 车体速度 → 世界坐标系速度（坐标变换 + 方向取反 + 独立缩放）
        yaw_rad = math.radians(yaw_world)
        # X轴：坐标变换 + 取反 + X方向缩放
        vx_world = (vx_body * math.cos(yaw_rad) - vy_body * math.sin(yaw_rad)) * -1 * wheel_speed_scale_x
        # Y轴：坐标变换 + 取反 + Y方向缩放
        vy_world = (vx_body * math.sin(yaw_rad) + vy_body * math.cos(yaw_rad)) * -1 * wheel_speed_scale_y

        # 4. ===================== 修复问题3：航向漂移抑制 =====================
        # 检测运动方向：判断当前是纯X、纯Y还是斜向运动
        abs_vx = abs(vx_body_filtered)
        abs_vy = abs(vy_body_filtered)

        vel_thresh = DRIFT_CFG["VEL_THRESH"]
        pure_ratio = DRIFT_CFG["PURE_DIRECTION_RATIO"]

        # 判断运动方向
        is_pure_x = abs_vx > vel_thresh and abs_vx > pure_ratio * abs_vy  # 纯X方向
        is_pure_y = abs_vy > vel_thresh and abs_vy > pure_ratio * abs_vx  # 纯Y方向

        # 应用漂移抑制
        if is_pure_x:
            # 纯X运动时，抑制Y方向的漂移（理论上vy应该为0）
            vy_world *= DRIFT_CFG["SUPPRESSION_FACTOR"]  # 保留10%的Y分量，消除90%
        elif is_pure_y:
            # 纯Y运动时，抑制X方向的漂移（理论上vx应该为0）
            vx_world *= DRIFT_CFG["SUPPRESSION_FACTOR"]  # 保留10%的X分量，消除90%
        # 如果是斜向运动或静止，不进行抑制

        # 5. 积分更新位置（乘以ENC_PERIOD，实际周期为10ms）
        pos_x += vx_world * dt * ENC_PERIOD
        pos_y += vy_world * dt * ENC_PERIOD

        print_flag = True
        led.toggle()

    # 7. 执行带航向保持的运动（使用动态参数）
    move_with_heading(move_params["Vc"], move_params["theta"], move_params["Z_base"])

    # 8. ===================== 简化到达检测 =====================
    if move_active:
        dx = target_x - pos_x
        dy = target_y - pos_y
        dist = math.sqrt(dx * dx + dy * dy)
        theta_cmd = move_params["theta"] % 360.0
        reached = False

        # 按指令方向进行轴向到达判定（并允许轻微越过即判定到达）
        if abs(theta_cmd - 0.0) < 1.0:            # RIGHT: X increases
            reached = pos_x >= (target_x - ARRIVAL_THRESHOLD)
        elif abs(theta_cmd - 180.0) < 1.0:        # LEFT: X decreases
            reached = pos_x <= (target_x + ARRIVAL_THRESHOLD)
        elif abs(theta_cmd - 90.0) < 1.0:         # 前进：Y 递增
            reached = pos_y >= (target_y - ARRIVAL_THRESHOLD)
        elif abs(theta_cmd - 270.0) < 1.0:        # 后退：Y 递减
            reached = pos_y <= (target_y + ARRIVAL_THRESHOLD)
        else:
            # 其他方向保留原欧氏距离判定
            reached = dist < ARRIVAL_THRESHOLD

        if reached:
            stop_move()
            move_active = False
            print(f"到达目标，误差: {dist:.2f}cm")
            if square_active:
                advance_square()


# ===================== LCD显示（适配三轮数据） =====================
def update_lcd_running_data():
    """更新LCD显示三轮小车运行数据（核心修改：YawW单独一行，X/Y独立显示）"""
    global lcd, current_pitch, current_roll, current_yaw, yaw_ref
    global speed_1, speed_2, speed_3, out_1, out_2, out_3
    global yaw_ref_valid, yaw_err_filt, place_out, move_params, pos_x, pos_y, yaw_world

    # 第一行：航向相关（黄色 0xFFE0）
    ref_status = "Locked" if yaw_ref_valid else "Unlocked"
    line1 = f"Yaw Ref:{yaw_ref:.2f}°({ref_status:8})"
    line1_fixed = fixed_length_str(line1, 28)
    lcd.str16(0, 0, line1_fixed, 0xFFE0)

    # 第二行：姿态角（白色 0xFFFF）
    line2 = f"Pitch:{current_pitch:.2f}°  Roll:{current_roll:.2f}°"
    line2_fixed = fixed_length_str(line2, 28)
    lcd.str16(0, 20, line2_fixed, 0xFFFF)

    # 第三行：卡尔曼Yaw+误差（青色 0x07FF）
    line3 = f"Yaw:{current_yaw:.2f}°  Err:{yaw_err_filt:.2f}°"
    line3_fixed = fixed_length_str(line3, 28)
    lcd.str16(0, 40, line3_fixed, 0x07FF)

    # 第四行：三轮速（红色 0xF800）
    line4 = f"Spd1:{speed_1:.1f}  Spd2:{speed_2:.1f}  Spd3:{speed_3:.1f}"
    line4_fixed = fixed_length_str(line4, 28)
    lcd.str16(0, 60, line4_fixed, 0xF800)

    # 第五行：运动参数+Z修正量（绿色 0x07E0）
    line5 = f"Vc:{move_params['Vc']:.1f} Dir:{move_params['theta']:.0f}° Z:{place_out:.2f}"
    line5_fixed = fixed_length_str(line5, 28)
    lcd.str16(0, 80, line5_fixed, 0x07E0)

    # 第六行仅显示X/Y坐标（蓝色 0x001F），扩大显示空间
    line6 = f"X:{pos_x:10.1f}cm  Y:{pos_y:10.1f}cm"
    line6_fixed = fixed_length_str(line6, 28)
    lcd.str16(0, 100, line6_fixed, 0x001F)

    # 第七行单独显示YawW（紫色 0xA514），避免拥挤
    line7 = f"Yaw World: {yaw_world:8.1f}°"
    line7_fixed = fixed_length_str(line7, 28)
    lcd.str16(0, 120, line7_fixed, 0xA514)


# ===================== 硬件初始化（新增蜂鸣器+拆分双按键） =====================
print("开始硬件初始化...")
running = True
capture_flag = False

try:
    # 基础IO
    led = Pin('C4', Pin.OUT, pull=Pin.PULL_UP_47K, value=True)
    # 新增：蜂鸣器初始化（D24引脚）
    beep = Pin('D24', Pin.OUT, value=False)
    # ========== 核心修改：替换按键初始化 ==========
    switch_forward = Pin('C15', Pin.IN, pull=Pin.PULL_UP_47K)
    switch_right = Pin('C14', Pin.IN, pull=Pin.PULL_UP_47K)
    switch_square = Pin('C9', Pin.IN, pull=Pin.PULL_UP_47K)
    switch_exit = Pin('D9', Pin.IN, pull=Pin.PULL_UP_47K)

    state_forward = switch_forward.value()
    state_right = switch_right.value()
    state_square = switch_square.value()
    state_exit = switch_exit.value()

    # 三轮编码器初始化
    encoder_1 = encoder("D15", "D16", True)
    encoder_2 = encoder("D13", "D14", )
    encoder_3 = encoder("C2", "C3")

    # 三轮电机初始化
    motor_1 = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C30_DIR_C31, 13000, duty=0, invert=True)
    motor_2 = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C28_DIR_C29, 13000, duty=0, invert=False)
    motor_3 = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_D4_DIR_D5, 13000, duty=0, invert=True)

    # LCD初始化
    print("初始化LCD屏幕...")
    cs = Pin('B29', Pin.OUT, value=True)
    cs.high()
    cs.low()
    rst = Pin('B31', Pin.OUT, value=True)
    dc = Pin('B5', Pin.OUT, value=True)
    blk = Pin('C21', Pin.OUT, value=True)
    drv = LCD_Drv(SPI_INDEX=2, BAUDRATE=60000000, DC_PIN=dc, RST_PIN=rst, LCD_TYPE=LCD_Drv.LCD200_TYPE)
    lcd = LCD(drv)
    lcd.color(0xFFFF, 0x0000)
    lcd.mode(2)
    lcd.clear(0x0000)
    lcd.str24(10, 40, "Hardware Init...", 0xFFFF)
    time.sleep_ms(500)

    # IMU初始化
    imu = IMU660RX()
    imu.info()
    time.sleep_ms(500)

    # 初始化滤波缓冲区
    try:
        imu_data = imu.get()
        init_acc = (imu_data[1], -imu_data[0], -imu_data[2])
        init_gyro = (imu_data[4], -imu_data[3], -imu_data[5])
        for _ in range(FILTER_NUM):
            sliding_filter(init_acc, init_gyro)
    except Exception as e:
        print(f"初始化滤波缓冲区出错：{e}")

    # IMU零漂校准
    calibrate_offset(imu)
    init_log_file()

    # 定时器初始化
    print("启动定时器...")
    # 采集定时器（10ms）
    pit_capture = ticker(1)
    pit_capture.capture_list(imu, encoder_1, encoder_2, encoder_3)
    pit_capture.callback(pit_capture_cb)
    pit_capture.start(10)

    # 计算定时器（10ms）
    pit_calc = ticker(2)
    pit_calc.callback(pit_calc_cb)
    pit_calc.start(10)

    # LCD提示初始化完成
    lcd.clear(0x0000)
    lcd.str24(10, 20, "Init Complete", 0xFFFF)
    lcd.str16(10, 50, "3WD Car Ready!", 0x07E0)
    time.sleep_ms(1000)
    lcd.clear(0x0000)

    # 打印按键提示
    print("初始化完成，程序启动！")
    print("📌 按键功能：C15=前进200cm | C16=右移200cm")

except Exception as e:
    print(f"硬件初始化出错：{e}")
    running = False

# ===================== 主循环（核心修改：替换为目标位置控制逻辑） =====================
while running:
    try:

        cycle_count += 1
        # 100ms更新一次LCD和打印
        if cycle_count % 10 == 0:
            cycle_count = 0
            # 打印运行状态
            ref_status = "已锁定" if yaw_ref_valid else "未锁定"
            print(
                f"参考状态：{ref_status} | Pitch={current_pitch:.2f}° | Roll={current_roll:.2f}° | Yaw={current_yaw:.2f}° | 轮速1={speed_1:.1f} | 轮速2={speed_2:.1f} | 轮速3={speed_3:.1f} | Z修正={place_out:.2f} | Vc={move_params['Vc']:.1f} | 方向={move_params['theta']:.0f}° | X={pos_x:.1f}cm | Y={pos_y:.1f}cm | YawW={yaw_world:.1f}°")
            # 更新LCD显示
            update_lcd_running_data()

        # ========== 前进200cm按键逻辑 ==========
        current_forward = switch_forward.value()
        if current_forward != state_forward:
            time.sleep_ms(50)  # 消抖
            if switch_forward.value() != state_forward:
                state_forward = current_forward
                if not current_forward:  # 按键按下（上拉输入，按下为低）
                    target_x = pos_x
                    target_y = pos_y + 200.0
                    move_forward(22)
                    move_active = True
                    print("前进200cm")

        # ========== 右移200cm按键逻辑 ==========
        current_right = switch_right.value()
        if current_right != state_right:
            time.sleep_ms(50)  # 消抖
            if switch_right.value() != state_right:
                state_right = current_right
                if not current_right:  # 按键按下（上拉输入，按下为低）
                    target_x = pos_x + 200.0
                    target_y = pos_y
                    move_right(22)
                    move_active = True
                    print("右移200cm")

        # ========== C9按键逻辑：走1m正方形 ==========
        current_square = switch_square.value()
        if current_square != state_square:
            time.sleep_ms(50)  # 消抖
            if switch_square.value() != state_square:
                state_square = current_square
                if not current_square:  # 按键按下（上拉输入，按下为低）
                    start_square()

        # 参照 E01_gpio_demo：拨码状态变化即退出程序
        if switch_exit.value() != state_exit:
            print("拨码退出触发，程序停止。")
            running = False
            break

        # 关键参数低频日志（1s 一次，避免频繁写 Flash）
        log_key_params()

        gc.collect()
        time.sleep_ms(1)

    except Exception as e:
        print(f"主循环出错：{e}")
        running = False

# 程序退出清理
print("程序退出，清理资源...")
try:
    pit_capture.stop()
    pit_calc.stop()
    if log_file is not None:
        log_file.flush()
        log_file.close()
    stop()
    led.value(True)
    beep.low()  # 确保蜂鸣器关闭
    lcd.clear(0x0000)
    lcd.str24(10, 40, "Program Exited", 0xFFFF)
except:
    pass

print("程序已退出")




















