# -*- coding: utf-8 -*-
# Algorithm and control functions.
#
# ===================== 修改说明（动态dt） =====================
# 基于「动态dt 卡尔曼滤波 方向环.py」，为以下函数引入动态dt参数：
# 1. yaw_kalman_update() 新增 dt 参数，替换原 kf_dt 固定常量
# 2. mahony_update() 新增 dt 参数，halfT/Ki积分均使用动态 dt
# 3. pose_calculate() 新增 dt 参数，透传给 mahony_update()
# 4. pit_calc_cb() 中用 time.ticks_us() 动态计算 dt，传递给上述函数
# 5. calibrate_offset() 校准阶段使用 DT_DEFAULT 作为回退值
# 6. 速度环PI积分中的固定 DT 也替换为动态 dt
# 目的：消除定时器抖动导致的积分累积误差，改善偏航角漂移
# =============================================================

def yaw_kalman_update(gyro_z, speed_1, speed_2, speed_3, Vc, dt):
    global kf_yaw, kf_bias
    global P00, P01, P10, P11

    # 保存预测前的yaw
    yaw_pred = kf_yaw

    # 1. 预测（使用动态dt）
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


# ===================== 动态设置运动参数函数（注释掉print避免刷屏） =====================

def set_move_params(Vc, theta, Z_base=0.0):
    """
    动态设置全向移动参数
    :param Vc: 线速度（建议0~20）
    :param theta: 运动方向（度）
    :param Z_base: 基础旋转速度
    """
    global move_params
    # 🛠️ 必须修3：Vc限幅使用MAX_VC常量，而非硬编码60.0
    move_params["Vc"] = max(0.0, min(float(Vc), MAX_VC))  # 限幅
    move_params["theta"] = float(theta) % 360.0  # 角度归一化
    move_params["Z_base"] = float(Z_base)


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
    """停止移动（保留航向参考）"""
    set_move_params(0.0, 90.0, 0.0)


# ===================== 优化：带速度平滑的全向运动函数 =====================

def move_with_heading(Vc, theta, Z_base=0):
    """
    带航向保持的三轮全向运动函数（新增速度平滑+Vc=0原地旋转）
    :param Vc: 线速度
    :param theta: 运动方向（度）
    :param Z_base: 基础旋转速度
    """
    global TARGET_SPEED_1, TARGET_SPEED_2, TARGET_SPEED_3, place_out, last_Vc, last_theta

    # 速度平滑过渡（避免急加减速抖动）
    theta = float(theta) % 360.0
    if abs(last_Vc) < 0.5 and Vc > 0:
        last_theta = theta
    smooth_Vc = (1 - SPEED_SMOOTH_ALPHA) * last_Vc + SPEED_SMOOTH_ALPHA * Vc
    smooth_theta = (1 - SPEED_SMOOTH_ALPHA) * last_theta + SPEED_SMOOTH_ALPHA * theta
    last_Vc = smooth_Vc
    last_theta = smooth_theta

    # 纯旋转阶段（Vc接近0且给了Z_base）不叠加航向环，避免互相抵消
    pure_rotate = (abs(smooth_Vc) < 0.5 and abs(Z_base) > 0.01)
    # 视觉闭环公转阶段也禁用航向环，避免被yaw_ref强行拉回
    orbit_mode = (nav_state == S_ORBIT_90)
    # 🛠️ 修改：低速时弱化航向修正，避免搜索/对准时自旋
    Z_corr = 0.0 if (pure_rotate or orbit_mode) else place_out * (1.0 if smooth_Vc > 0 else 0.8)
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

    # 仅在“平移主导”时归一化，纯旋转时不做Vc归一化（否则会把旋转压小）
    if smooth_Vc > 0 and abs(Z_base) < 0.01:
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
    motor_a = globals().get("motor_1", None)
    motor_b = globals().get("motor_2", None)
    motor_c = globals().get("motor_3", None)
    if motor_a:
        motor_a.duty(0)
    if motor_b:
        motor_b.duty(0)
    if motor_c:
        motor_c.duty(0)
    print("🛑 小车已停止")


# ===================== 定时器采集（IMU+三轮编码器） =====================
# 全局缓存变量
imu_data_cache = None
capture_flag = False

def pit_capture_cb(t):
    global imu_data_cache, capture_flag
    try:
        imu_data_cache = imu.get()
        capture_flag = True
    except Exception as e:
        print(f"采集数据出错：{e}")
        capture_flag = False


# ===================== 定时器计算（整合姿态+卡尔曼+方向环+速度环） =====================

def pit_calc_cb(t):
    global speed_1, speed_2, speed_3, out_1, out_2, out_3, integral_1, integral_2, integral_3
    global err_1_last, err_2_last, err_3_last, ticker_count, print_flag
    global yaw_ref, yaw_ref_valid, yaw_init_count, current_yaw
    global yaw_err_filt, gyro_z, running, pos_x, pos_y, yaw_world_offset, yaw_world
    global last_odo_ms  # 里程计时间戳
    global last_calc_us
    global WHEEL_SPEED_SCALE_X, WHEEL_SPEED_SCALE_Y

    if not running or not capture_flag:
        stop()
        return

    # ========== 动态计算真实dt ==========
    now_us = time.ticks_us()
    if last_calc_us == 0:
        dt = DT_DEFAULT  # 首次调用，使用默认值
    else:
        dt = time.ticks_diff(now_us, last_calc_us) * 1e-6
        # 防止异常值（定时器抖动/溢出保护）
        if dt < DT_MIN or dt > DT_MAX:
            dt = DT_DEFAULT
    last_calc_us = now_us

    # 1. 姿态解算（传入动态dt）
    pitch, roll, mahony_yaw = pose_calculate(imu_data_cache, dt)

    # 2. 卡尔曼更新yaw（三轮适配：传入动态Vc和动态dt）
    current_yaw = yaw_kalman_update(gyro_z, speed_1, speed_2, speed_3, move_params["Vc"], dt)

    # 3. 航向参考初始化
    if not yaw_ref_valid:
        yaw_init_count += 1
        if yaw_init_count >= 50:
            yaw_ref = current_yaw
            yaw_world_offset = current_yaw  # 新增：记录世界正方向零点
            yaw_ref_valid = True
            last_odo_ms = time.ticks_ms()  # ✅ 初始化里程计时间戳
            print("航向参考已锁定（世界0°）：%.2f°" % yaw_ref)
            # 初始化默认运动参数（静止）
            stop_move()
        else:
            return

    # 修正问题1：计算yaw_world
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

    # 6. 三轮速度环计算（保留原前馈+弱PI）
    ticker_count += 1
    if ticker_count % ENC_PERIOD == 0:
        # 直接读取编码器速度（50ms周期）
        speed_1 = encoder_1.get()
        speed_2 = encoder_2.get()
        speed_3 = encoder_3.get()

        # 计算PWM前馈
        pwm_ff_1 = TARGET_SPEED_1 * PWM_FF_GAIN_1
        pwm_ff_2 = TARGET_SPEED_2 * PWM_FF_GAIN_2
        pwm_ff_3 = TARGET_SPEED_3 * PWM_FF_GAIN_3

        # 极弱PI修正
        err_1 = TARGET_SPEED_1 - speed_1
        err_2 = TARGET_SPEED_2 - speed_2
        err_3 = TARGET_SPEED_3 - speed_3

        # 与小车走正方行一致：标准PI积分逻辑（使用动态dt）
        integral_1 += Ki1 * err_1 * dt
        integral_2 += Ki2 * err_2 * dt
        integral_3 += Ki3 * err_3 * dt

        integral_1 = max(-INTEGRAL_LIMIT, min(integral_1, INTEGRAL_LIMIT))
        integral_2 = max(-INTEGRAL_LIMIT, min(integral_2, INTEGRAL_LIMIT))
        integral_3 = max(-INTEGRAL_LIMIT, min(integral_3, INTEGRAL_LIMIT))

        out_1 = Kp1 * err_1 + integral_1
        out_2 = Kp2 * err_2 + integral_2
        out_3 = Kp3 * err_3 + integral_3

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

        # 新增：全局位置积分（修正问题3+4 + X/Y方向取反）
        # 🚨 修改1：动态计算积分时间差，替代固定DT*ENC_PERIOD
        now_ms = time.ticks_ms()
        dt_ms = time.ticks_diff(now_ms, last_odo_ms)
        last_odo_ms = now_ms
        dt = dt_ms / 1000.0  # 转换为秒

        # 🚨 修改：基于 2 m 实测（实际/里程计）尺度
        # Y方向: 平均显示≈199.6 cm，实测≈210.0 cm → 比例 ≈1.052
        # X方向: 平均显示≈199.9 cm，实测≈217.6 cm → 比例 ≈1.089
        WHEEL_SPEED_SCALE_X = 1.209  # 横向（右移）缩放
        WHEEL_SPEED_SCALE_Y = 1.172  # 纵向（前进）缩放

        # 1. 三轮轮速 → 车体坐标系速度（不在轮速侧缩放）
        vx_body, vy_body = omni_forward_kinematics(
            speed_1,
            speed_2,
            speed_3
        )
        # 2. 车体速度 → 世界坐标系速度（坐标变换）
        yaw_rad = math.radians(yaw_world)
        vx_world = vx_body * math.cos(yaw_rad) - vy_body * math.sin(yaw_rad)
        vy_world = vx_body * math.sin(yaw_rad) + vy_body * math.cos(yaw_rad)

        # 核心修改1：X/Y方向取反并分别缩放，匹配物理正方向与标定
        scale_x = globals().get("TUNE_WHEEL_SPEED_SCALE_X", WHEEL_SPEED_SCALE_X)
        scale_y = globals().get("TUNE_WHEEL_SPEED_SCALE_Y", WHEEL_SPEED_SCALE_Y)
        vx_world = -vx_world * scale_x
        vy_world = -vy_world * scale_y

        # 3. 积分更新位置（✅ 关键修改：使用动态dt，而非固定DT*ENC_PERIOD）
        pos_x += vx_world * dt
        pos_y += vy_world * dt

        print_flag = True
        led.toggle()

    # 7. 执行带航向保持的运动（使用动态参数）
    move_with_heading(move_params["Vc"], move_params["theta"], move_params["Z_base"])


# ===================== LCD显示（适配三轮数据+新增物体追踪数据） =====================

def omni_forward_kinematics(s1, s2, s3):
    """
    三轮全向正运动学（与move_with_heading互逆）
    输入：三个轮速（encoder速度）
    输出：车体坐标系速度 vx_body, vy_body
    """
    vx = (2.0 / 3.0) * (s3 - 0.5 * s1 - 0.5 * s2)
    vy = (2.0 / 3.0) * (math.sqrt(3) / 2.0) * (s1 - s2)
    return vx, vy


# ===================== 辅助函数（仅保留一份，删除重复定义） =====================

def sliding_filter(new_acc, new_gyro):
    global acc_buf, gyro_buf
    # Update buffers in-place to reduce temporary allocations in tight loops.
    for i in range(FILTER_NUM - 1):
        acc_buf[i][0] = acc_buf[i + 1][0]
        acc_buf[i][1] = acc_buf[i + 1][1]
        acc_buf[i][2] = acc_buf[i + 1][2]
        gyro_buf[i][0] = gyro_buf[i + 1][0]
        gyro_buf[i][1] = gyro_buf[i + 1][1]
        gyro_buf[i][2] = gyro_buf[i + 1][2]

    acc_buf[FILTER_NUM - 1][0] = new_acc[0]
    acc_buf[FILTER_NUM - 1][1] = new_acc[1]
    acc_buf[FILTER_NUM - 1][2] = new_acc[2]
    gyro_buf[FILTER_NUM - 1][0] = new_gyro[0]
    gyro_buf[FILTER_NUM - 1][1] = new_gyro[1]
    gyro_buf[FILTER_NUM - 1][2] = new_gyro[2]

    avg_acc = [
        sum(s[0] for s in acc_buf) / FILTER_NUM,
        sum(s[1] for s in acc_buf) / FILTER_NUM,
        sum(s[2] for s in acc_buf) / FILTER_NUM
    ]
    return avg_acc, new_gyro

def mahony_update(gyro, acc, dt):
    global q0, q1, q2, q3, exInt, eyInt, ezInt, gyro_z

    halfT = dt * 0.5  # 动态半周期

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

    # 积分零漂补偿（使用动态dt）
    exInt += ex * Ki * dt
    eyInt += ey * Ki * dt
    ezInt += ez * Ki * dt

    # 修正陀螺仪读数
    gx += Kp * ex + exInt
    gy += Kp * ey + eyInt
    gz += Kp * ez + ezInt

    # 四元数微分更新（使用动态halfT）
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

    # 姿态解算（使用动态dt）
    pitch, roll, mahony_yaw = mahony_update(raw_gyro, filt_acc, dt)

    # 减去零漂初始偏移（仅Pitch/Roll）
    pitch -= AngleOffset_Pit
    roll -= AngleOffset_Rol

    # 更新全局姿态角
    current_pitch = pitch
    current_roll = roll

    return pitch, roll, mahony_yaw


# ---------------------- 初始偏移校准（校准阶段使用 DT_DEFAULT） ----------------------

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
    lcd.str16(10, 50, "Pitch:%.2f°" % AngleOffset_Pit, 0xF800)
    lcd.str16(10, 70, "Roll:%.2f°" % AngleOffset_Rol, 0x07E0)
    lcd.str16(10, 90, "Yaw:%.2f°" % AngleOffset_Yaw, 0x001F)
    time.sleep_ms(1000)

    # 新增：校准完成后蜂鸣器响一声
    beep.high()
    time.sleep_ms(100)
    beep.low()

    print("初始偏移校准完成 - 偏移量：Pitch=%.2f, Roll=%.2f, Yaw=%.2f" % (AngleOffset_Pit, AngleOffset_Rol, AngleOffset_Yaw))


# ===================== 新增：物体追踪解析相关函数（核心新增） =====================

def clamp(x, a, b):
    return a if x < a else (b if x > b else x)

def wrap180(angle):
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle

def set_move_by_vxvy(vx, vy, Z_base=0.0):
    """
    把 (vx,vy) 转成 (Vc,theta) 喂给现有move_with_heading
    约定：vx>0 左移，vy>0 前进（与theta定义一致）
    """
    Vc = math.sqrt(vx * vx + vy * vy)
    if Vc < 0.01:
        set_move_params(0.0, 90.0, Z_base)
        return

    theta = math.degrees(math.atan2(vy, vx)) % 360.0
    Vc = clamp(Vc, 0.0, MAX_VC)
    set_move_params(Vc, theta, Z_base)


# 🚨 新增：世界坐标速度转车体坐标

def set_move_by_vxvy_world(vx_w, vy_w, Z_base=0.0):
    """
    输入世界坐标速度(vx_w, vy_w)：vx_w>0 向右，vy_w>0 向上(朝Tag)
    内部转换到车体坐标，再调用 set_move_by_vxvy
    """
    # yaw_world 是"车体相对世界的角度"
    yaw_rad = math.radians(yaw_world)

    # 世界 -> 车体（旋转 -yaw）
    vx_b = vx_w * math.cos(yaw_rad) + vy_w * math.sin(yaw_rad)
    vy_b = -vx_w * math.sin(yaw_rad) + vy_w * math.cos(yaw_rad)

    set_move_by_vxvy(vx_b, vy_b, Z_base)

def obj_align_xy():
    """
    沙包对准函数：同时控制x和y位置
    目标：x=TARGET_X（图像中心），y=TUNE_ALIGN["ALIGN_TARGET_Y"]（进公转前站位）
    """
    global last_tag_dbg_ms, obj_x_filt, obj_y_filt, obj_aligned_cnt
    global current_step, obj_detected, wireless, last_uart_send_ms
    global obj_dx_disp, obj_dy_disp, obj_ctrl_x_dir, obj_ctrl_y_dir

    if not yaw_ref_valid:
        stop_move()
        return False

    now = time.ticks_ms()

    # 0) 伪物体过滤
    fake_obj = (
            target_usable == 0 or
            (abs(target_weight) < 0.01 and target_x == 0 and target_y == 0) or
            (target_id == 0 and target_weight == 0.0)
    )

    # 1) 超时/无效：停止
    lost = (not last_rx_ms) or (time.ticks_diff(now, last_rx_ms) > OBJ_TIMEOUT_MS) or fake_obj
    if lost:
        obj_aligned_cnt = 0
        obj_dx_disp = 0.0
        obj_dy_disp = 0.0
        obj_ctrl_x_dir = "HOLD"
        obj_ctrl_y_dir = "HOLD"
        stop_move()
        current_step = "OBJ_LOST"
        obj_detected = False
        send_wireless_xy_ctrl(now)
        return False

    # 2) 质量门控
    if target_weight < OBJ_W_MIN:
        obj_aligned_cnt = 0
        obj_dx_disp = 0.0
        obj_dy_disp = 0.0
        obj_ctrl_x_dir = "HOLD"
        obj_ctrl_y_dir = "HOLD"
        stop_move()
        current_step = "LOW_WEIGHT"
        obj_detected = True
        send_wireless_xy_ctrl(now)
        return False

    # 3) 滤波x和y
    obj_x_filt = (1.0 - OBJ_ALPHA_X) * obj_x_filt + OBJ_ALPHA_X * target_x
    obj_y_filt = (1.0 - OBJ_ALPHA_Y) * obj_y_filt + OBJ_ALPHA_Y * target_y

    # 4) 计算误差
    x_err = obj_x_filt - TARGET_X
    y_err = obj_y_filt - TUNE_ALIGN["ALIGN_TARGET_Y"]
    obj_dx_disp = x_err
    obj_dy_disp = y_err

    # 5) 死区
    if abs(x_err) < OBJ_DB_X:
        x_err = 0.0
    if abs(y_err) < OBJ_DB_Y:
        y_err = 0.0

    # 6) 控制（vx控制横向，vy控制纵向）
    vx_cmd = Kx * x_err  # 修正左右方向：翻转横向控制符号
    vy_cmd = -Ky * y_err  # y误差正（物体在下方）→后退

    # 小误差最小速度补偿：避免静摩擦导致“有误差但推不动”
    if ENABLE_MIN_CMD_COMP:
        if x_err != 0.0 and abs(vx_cmd) < MIN_VX_CMD:
            vx_cmd = MIN_VX_CMD if vx_cmd > 0 else -MIN_VX_CMD
        if y_err != 0.0 and abs(vy_cmd) < MIN_VY_CMD:
            vy_cmd = MIN_VY_CMD if vy_cmd > 0 else -MIN_VY_CMD

    obj_ctrl_x_dir = "LEFT" if vx_cmd > 0.1 else ("RIGHT" if vx_cmd < -0.1 else "HOLD")
    obj_ctrl_y_dir = "FWD" if vy_cmd > 0.1 else ("BWD" if vy_cmd < -0.1 else "HOLD")

    # 限速
    vx_cmd = max(-22.0, min(vx_cmd, 22.0))
    vy_cmd = max(-22.0, min(vy_cmd, 22.0))

    set_move_by_vxvy(vx_cmd, vy_cmd, Z_base=0.0)

    # 7) 对准判断
    if x_err == 0.0 and y_err == 0.0:
        obj_aligned_cnt += 1
    else:
        obj_aligned_cnt = 0

    aligned = (obj_aligned_cnt >= TUNE_ALIGN["OBJ_ALIGNED_NEED"])

    if PRINT_ENABLE and time.ticks_diff(now, last_tag_dbg_ms) > 200:
        last_tag_dbg_ms = now
        print("Obj x:%.1f y:%.1f target_x:%.1f target_y:%.1f x_err:%.1f y_err:%.1f vx:%.1f vy:%.1f aligned_cnt:%d/%d" %
              (obj_x_filt, obj_y_filt, TARGET_X, TUNE_ALIGN["ALIGN_TARGET_Y"], x_err, y_err, vx_cmd, vy_cmd,
               obj_aligned_cnt, TUNE_ALIGN["OBJ_ALIGNED_NEED"]))

    current_step = "ALIGNED" if aligned else "ALIGNING"
    obj_detected = True
    send_wireless_xy_ctrl(now)

    return aligned

def obj_track_xy_cmd(now_ms):
    """
    旋转阶段视觉测量：返回目标是否可用与图像误差。
    返回：(ok, x_err, y_err)
    """
    global obj_x_filt, obj_y_filt, obj_dx_disp, obj_dy_disp, obj_ctrl_x_dir, obj_ctrl_y_dir

    fake_obj = (
            target_usable == 0 or
            (abs(target_weight) < 0.01 and target_x == 0 and target_y == 0) or
            (target_id == 0 and target_weight == 0.0)
    )
    lost = (not last_rx_ms) or (time.ticks_diff(now_ms, last_rx_ms) > OBJ_TIMEOUT_MS) or fake_obj
    if lost or (target_weight < OBJ_W_MIN):
        obj_dx_disp = 0.0
        obj_dy_disp = 0.0
        obj_ctrl_x_dir = "HOLD"
        obj_ctrl_y_dir = "HOLD"
        return False, 0.0, 0.0

    # 与对准阶段保持同一套滤波，公转使用独立Y目标
    obj_x_filt = (1.0 - OBJ_ALPHA_X) * obj_x_filt + OBJ_ALPHA_X * target_x
    obj_y_filt = (1.0 - OBJ_ALPHA_Y) * obj_y_filt + OBJ_ALPHA_Y * target_y

    x_err = obj_x_filt - TARGET_X
    y_err = obj_y_filt - TUNE_ORBIT["ORBIT_TARGET_Y"]
    obj_dx_disp = x_err
    obj_dy_disp = y_err

    # 旋转阶段使用更小死区，Y 死区由 X 死区按比例推导。
    track_db_y = max(4.0, TUNE_ORBIT["ROTATE_TRACK_DB_X"] * 0.5)
    if abs(x_err) < TUNE_ORBIT["ROTATE_TRACK_DB_X"]:
        x_err = 0.0
    if abs(y_err) < track_db_y:
        y_err = 0.0

    return True, x_err, y_err

def object_valid_now(now_ms):
    """当前周期目标是否可用（去伪目标+超时+质量门控）。"""
    fake_obj = (
            target_usable == 0 or
            (abs(target_weight) < 0.01 and target_x == 0 and target_y == 0) or
            (target_id == 0 and target_weight == 0.0)
    )
    obj_fresh = last_rx_ms and (time.ticks_diff(now_ms, last_rx_ms) <= OBJ_TIMEOUT_MS)
    return (not fake_obj) and obj_fresh and (target_weight >= OBJ_W_MIN)

def enter_orbit_90(now_ms):
    """从对准态进入公转态。"""
    global last_Vc, rot_prev_yaw, rot_progress_deg
    global orbit_last_seen_ms, orbit_radius_proxy, orbit_vt_ref
    global rotated_once, obj_aligned_cnt, nav_state, current_step

    last_Vc = 0.0
    rot_prev_yaw = current_yaw
    rot_progress_deg = 0.0
    orbit_last_seen_ms = now_ms

    # 对准后记录距离代理量（图像y越大通常越近）
    y_now = obj_y_filt if obj_y_filt > 1.0 else float(target_y)
    orbit_radius_proxy = max(0.0, 240.0 - y_now)
    orbit_vt_ref = max(2.0, TUNE_ORBIT["ORBIT_VT_GAIN"] * orbit_radius_proxy)

    rotated_once = True
    obj_aligned_cnt = 0
    nav_state = S_ORBIT_90
    current_step = "ORBIT_90"
    append_log_line("ORBIT_90", now_ms)
    print(">> Start orbit %.1f deg..." % TUNE_ORBIT["ROTATE_ANGLE_DEG"])
    send_wireless_xy_ctrl(now_ms, force=True)

def enter_done_state(beep, now_ms):
    """进入完成态并停车。"""
    global nav_state, current_step
    stop_move()
    nav_state = S_DONE
    append_log_line("ENTER_DONE", now_ms)
    print(">> Enter S_DONE (object aligned)")
    try:
        beep.high()
        time.sleep_ms(120)
        beep.low()
    except Exception:
        pass
    current_step = "DONE"
    send_wireless_xy_ctrl(now_ms, force=True)

def done_beep_once():
    """Final completion beep for all finish paths."""
    try:
        b = globals().get("beep", None)
        if b:
            b.high()
            time.sleep_ms(120)
            b.low()
    except Exception:
        pass


# ===================== 起点导航至扫描区 =====================

def _nav_reset(now_ms):
    global nav_phase, nav_phase_start_ms
    nav_phase = 0
    nav_phase_start_ms = now_ms

def _nav_fail(now_ms, step_name="NAV_FAIL"):
    global nav_state, current_step
    stop_move()
    nav_state = S_IDLE
    current_step = step_name
    append_log_line(step_name, now_ms)
    send_wireless_xy_ctrl(now_ms, force=True)

def handle_nav_state(now_ms):
    """
    简化导航流程：
    0) Y轴前进到约100 cm
    1) X轴右移到约100 cm
    2) 从(1,1)沿 +X 单向平移到(2,1) 扫描，发现物体后切入对准流程
    超时或到达终点未找到则停在原地等待人工处理。
    """
    global nav_state, current_step, nav_phase, nav_phase_start_ms
    global obj_seen_cnt, obj_aligned_cnt, orbit_entry_cnt, rotated_once

    if not yaw_ref_valid:
        stop_move()
        current_step = "NAV_WAIT_YAW"
        return

    if nav_phase_start_ms == 0:
        _nav_reset(now_ms)
        append_log_line("NAV_START", now_ms)

    timeout_ms = TUNE_NAV["SEG_TIMEOUT_MS"] if nav_phase <= 1 else TUNE_NAV["SCAN_TIMEOUT_MS"]
    if time.ticks_diff(now_ms, nav_phase_start_ms) > timeout_ms:
        _nav_fail(now_ms, "NAV_FAIL_TIMEOUT")
        return

    if nav_phase == 0:
        if pos_y >= TUNE_NAV["TARGET_Y_CM"]:
            stop_move()
            nav_phase = 1
            nav_phase_start_ms = now_ms
            current_step = "NAV_Y_DONE"
            append_log_line("NAV_Y_DONE", now_ms)
            return
        set_move_by_vxvy_world(0.0, TUNE_NAV["NAV_VC"])
        current_step = "NAV_Y"
        return

    if nav_phase == 1:
        if pos_x >= TUNE_NAV["TARGET_X_CM"]:
            stop_move()
            nav_phase = 2
            nav_phase_start_ms = now_ms
            current_step = "NAV_X_DONE"
            append_log_line("NAV_X_DONE", now_ms)
            return
        set_move_by_vxvy_world(TUNE_NAV["NAV_VC"], 0.0)
        current_step = "NAV_X"
        return

    # nav_phase == 2: 单向平移扫描 (1,1)->(2,1)
    if object_valid_now(now_ms):
        stop_move()
        obj_seen_cnt = 0
        obj_aligned_cnt = 0
        orbit_entry_cnt = 0
        rotated_once = False
        nav_state = S_ALIGN_OBJ
        current_step = "NAV_FOUND"
        append_log_line("NAV_FOUND", now_ms)
        send_wireless_xy_ctrl(now_ms, force=True)
        return

    set_move_by_vxvy_world(TUNE_NAV["SCAN_VC"], 0.0)
    current_step = "NAV_SCAN"

    if pos_x >= TUNE_NAV["SCAN_X_END_CM"]:
        stop_move()
        _nav_fail(now_ms, "NAV_SCAN_END")

def handle_idle_state(now_ms):
    """等待目标出现。"""
    global obj_seen_cnt, obj_aligned_cnt, rotated_once, nav_state, current_step, obj_detected, orbit_entry_cnt

    if object_valid_now(now_ms):
        obj_seen_cnt += 1
    else:
        obj_seen_cnt = 0

    if obj_seen_cnt >= TUNE_ALIGN["OBJ_SEEN_NEED"]:
        stop_move()
        obj_aligned_cnt = 0
        orbit_entry_cnt = 0
        rotated_once = False
        nav_state = S_ALIGN_OBJ
        append_log_line("ENTER_ALIGN", now_ms)
        print(">> Enter S_ALIGN_OBJ (object detected, w=%.2f)" % target_weight)
        send_wireless_xy_ctrl(now_ms, force=True)
        return

    stop_move()
    current_step = "IDLE"
    obj_detected = False

def handle_align_state(now_ms, beep):
    """对准目标，完成后进入公转或完成态。"""
    global orbit_entry_cnt, current_step

    aligned = obj_align_xy()
    if not aligned:
        orbit_entry_cnt = 0
        return

    if TUNE_ORBIT["ENABLE_ROTATE_90"] and (not rotated_once):
        # 进入公转前再做一次窗口判定，减少“贴脸开转”
        y_now = obj_y_filt if obj_y_filt > 1.0 else float(target_y)
        gate_x_ok = (abs(obj_dx_disp) <= TUNE_ORBIT["ORBIT_ENTRY_X_TOL"])
        orbit_entry_y_max = TUNE_ORBIT["ORBIT_TARGET_Y"]
        orbit_entry_y_min = orbit_entry_y_max - 25.0
        gate_y_ok = (orbit_entry_y_min <= y_now <= orbit_entry_y_max)
        if gate_x_ok and gate_y_ok:
            orbit_entry_cnt += 1
        else:
            orbit_entry_cnt = 0

        orbit_entry_hold_need = max(1, TUNE_ALIGN["OBJ_ALIGNED_NEED"] // 2)
        if orbit_entry_cnt < orbit_entry_hold_need:
            current_step = "ALIGN_HOLD_RANGE"
            send_wireless_xy_ctrl(now_ms)
            return

        orbit_entry_cnt = 0
        enter_orbit_90(now_ms)
    else:
        orbit_entry_cnt = 0
        enter_done_state(beep, now_ms)

def handle_orbit_state(now_ms):
    """公转状态处理。"""
    global rot_prev_yaw, rot_progress_deg, nav_state, obj_aligned_cnt, current_step
    global rotated_once, orbit_last_seen_ms, obj_ctrl_x_dir, obj_ctrl_y_dir
    global yaw_ref  # 【修复】公转结束需要更新yaw_ref，必须声明global

    # IMU主判定：每周期先累计角度进度，再决定控制方式
    yaw_step = wrap180(current_yaw - rot_prev_yaw)
    rot_prev_yaw = current_yaw
    if TUNE_ORBIT["ROTATE_CCW"]:
        yaw_step = max(0.0, yaw_step)
    else:
        yaw_step = max(0.0, -yaw_step)
    if yaw_step > 8.0:
        yaw_step = 8.0
    rot_progress_deg += yaw_step
    if rot_progress_deg > 180.0:
        rot_progress_deg = 180.0

    progress = rot_progress_deg
    # Hard stop: always finish this round, do not restart orbit.
    if progress >= TUNE_ORBIT["ORBIT_IMU_HARD_STOP_DEG"]:
        stop_move()
        yaw_ref = current_yaw  # 【修复】锁定转完后的航向，避免推时转回原方向
        nav_state = S_REALIGN
        done_beep_once()
        current_step = "ORBIT_DONE_HARD_STOP"
        append_log_line("ORBIT_DONE_HARD_STOP", now_ms)
        print(">> Orbit hard stop reached, finish.")
        send_wireless_xy_ctrl(now_ms, force=True)
        return

    # Vision track during orbit.
    ok_track, x_err, y_err = obj_track_xy_cmd(now_ms)

    # Final phase: after soft-stop angle, slow down and try to re-find/re-align target.
    if progress >= TUNE_ORBIT["ORBIT_IMU_STOP_DEG"]:
        orbit_dir = 1.0 if TUNE_ORBIT["ROTATE_CCW"] else -1.0
        z_cmd = orbit_dir * TUNE_ORBIT["ROTATE_Z_MIN"]

        if ok_track:
            orbit_last_seen_ms = now_ms
            # If already facing the target, finish.
            track_db_y = max(4.0, TUNE_ORBIT["ROTATE_TRACK_DB_X"] * 0.5)
            if abs(x_err) <= TUNE_ORBIT["ROTATE_TRACK_DB_X"] and abs(y_err) <= track_db_y:
                stop_move()
                yaw_ref = current_yaw  # 【修复】锁定转完后的航向，避免推时转回原方向
                nav_state = S_REALIGN
                done_beep_once()
                current_step = "ORBIT_DONE_SOFT_LOCK"
                append_log_line("ORBIT_DONE_SOFT_LOCK", now_ms)
                print(">> Orbit final lock reached, finish.")
                send_wireless_xy_ctrl(now_ms, force=True)
                return

            # Not yet aligned: keep low-speed correction while rotating slowly.
            # Keep final-track behavior identical to pre-merge gain.
            vx_cmd = clamp(0.22 * x_err, -4.0, 4.0)
            vy_cmd = clamp(-TUNE_ORBIT["ROTATE_ORBIT_KY"] * y_err, -5.0, 5.0)
            set_move_by_vxvy(vx_cmd, vy_cmd, z_cmd)
            current_step = "ORBIT_FINAL_TRACK"
            append_log_line("ORBIT_FINAL_TRACK", now_ms)
            send_wireless_xy_ctrl(now_ms)
            return

        # Target lost in final phase: keep slow search until hard stop.
        lost_ms = time.ticks_diff(now_ms, orbit_last_seen_ms)
        if lost_ms <= TUNE_SEARCH["ORBIT_SEARCH_Z_ONLY_MS"]:
            vx_cmd = 0.0
            vy_cmd = 0.0
        else:
            vx_cmd = orbit_dir * min(abs(TUNE_SEARCH["ORBIT_SEARCH_Z"]) * 0.7, 1.5)
            vy_cmd = max(TUNE_SEARCH["ORBIT_SEARCH_VY"], -2.0)
        set_move_by_vxvy(vx_cmd, vy_cmd, z_cmd)
        current_step = "ORBIT_FINAL_SEARCH"
        append_log_line("ORBIT_FINAL_SEARCH", now_ms)
        send_wireless_xy_ctrl(now_ms)
        return

    if not ok_track:
        # 丢目标时继续按搜索轨迹走，但角度仍按IMU推进
        lost_ms = time.ticks_diff(now_ms, orbit_last_seen_ms)
        if lost_ms > TUNE_SEARCH["ORBIT_LOST_ABORT_MS"]:
            stop_move()
            # Near end of orbit, if vision is lost, keep this orbit as valid and
            # re-enter align phase instead of restarting from the beginning.
            if progress >= (TUNE_ORBIT["ORBIT_IMU_STOP_DEG"] - 5.0):
                nav_state = S_ALIGN_OBJ
                obj_aligned_cnt = 0
                current_step = "ORBIT_DONE_LOST_NEAR_END"
                append_log_line("ORBIT_DONE_LOST_NEAR_END", now_ms)
            else:
                nav_state = S_ALIGN_OBJ
                rotated_once = False
                obj_aligned_cnt = 0
                current_step = "ORBIT_RESTART_ALIGN"
                append_log_line("ORBIT_RESTART_ALIGN", now_ms)
            send_wireless_xy_ctrl(now_ms, force=True)
            return

        orbit_dir = 1.0 if TUNE_ORBIT["ROTATE_CCW"] else -1.0
        z_cmd = orbit_dir * TUNE_SEARCH["ORBIT_SEARCH_Z"]
        search_vx = min(abs(z_cmd) * 0.9, 2.2)
        if lost_ms <= TUNE_SEARCH["ORBIT_SEARCH_Z_ONLY_MS"]:
            vx_cmd = 0.0
            vy_cmd = 0.0
        else:
            vx_cmd = orbit_dir * search_vx
            vy_cmd = TUNE_SEARCH["ORBIT_SEARCH_VY"]
        set_move_by_vxvy(vx_cmd, vy_cmd, z_cmd)
        current_step = "ORBIT_SEARCH"
        append_log_line("ORBIT_SEARCH", now_ms)
        send_wireless_xy_ctrl(now_ms)
        return

    orbit_last_seen_ms = now_ms
    remain = TUNE_ORBIT["ROTATE_ANGLE_DEG"] - progress
    if remain < 0.0:
        remain = 0.0

    slow_window_deg = max(12.0, min(40.0, TUNE_ORBIT["ROTATE_ANGLE_DEG"] * 0.28))
    r = remain / slow_window_deg
    if r > 1.0:
        r = 1.0
    z_mag = TUNE_ORBIT["ROTATE_Z_MIN"] + (TUNE_ORBIT["ROTATE_Z_BASE"] - TUNE_ORBIT["ROTATE_Z_MIN"]) * r
    orbit_dir = 1.0 if TUNE_ORBIT["ROTATE_CCW"] else -1.0
    z_ff = orbit_dir * z_mag
    z_fb = -TUNE_ORBIT["ROTATE_ORBIT_KZ"] * x_err
    z_cmd = clamp(z_ff + z_fb, -TUNE_ORBIT["ROTATE_Z_BASE"], TUNE_ORBIT["ROTATE_Z_BASE"])

    # 几何前馈：v_t 与角速度同步缩放；半径由对准时记录的代理量给出
    vt_ff = orbit_vt_ref * (z_mag / TUNE_ORBIT["ROTATE_Z_BASE"])
    # 距离误差大时自动降低切向速度，优先把间距拉回
    slow = 1.0 - min(0.8, abs(y_err) / TUNE_ORBIT["ROTATE_ORBIT_ERR_SLOW"])
    if slow < 0.2:
        slow = 0.2
    vx_cmd = orbit_dir * vt_ff * slow + TUNE_ORBIT["ROTATE_ORBIT_KX_TOTAL"] * x_err
    vy_cmd = -TUNE_ORBIT["ROTATE_ORBIT_KY"] * y_err
    vx_cmd = clamp(vx_cmd, -TUNE_ORBIT["ROTATE_ORBIT_VXY_MAX"], TUNE_ORBIT["ROTATE_ORBIT_VXY_MAX"])
    orbit_vy_max = TUNE_ORBIT["ROTATE_ORBIT_VXY_MAX"] * (4.0 / 3.0)
    vy_cmd = clamp(vy_cmd, -orbit_vy_max, orbit_vy_max)

    obj_ctrl_x_dir = "LEFT" if vx_cmd > 0.1 else ("RIGHT" if vx_cmd < -0.1 else "HOLD")
    obj_ctrl_y_dir = "FWD" if vy_cmd > 0.1 else ("BWD" if vy_cmd < -0.1 else "HOLD")
    set_move_by_vxvy(vx_cmd, vy_cmd, z_cmd)
    current_step = "ORBITING"
    append_log_line("ORBITING", now_ms)
    send_wireless_xy_ctrl(now_ms)


def handle_realign_state(now_ms):
    global realign_cnt, nav_state, current_step
    global push_start_x, push_start_y

    aligned = obj_align_xy()
    if aligned:
        realign_cnt += 1
    else:
        realign_cnt = 0

    realign_need = max(2, TUNE_ALIGN["OBJ_ALIGNED_NEED"] - 1)
    if realign_cnt >= realign_need:
        realign_cnt = 0
        push_start_x = pos_x
        push_start_y = pos_y
        nav_state = S_PUSH
        current_step = "PUSH"
        append_log_line("ENTER_PUSH", now_ms)
        print(">> Enter S_PUSH (start pushing)")
        send_wireless_xy_ctrl(now_ms, force=True)
        return

    current_step = "REALIGNING"
    send_wireless_xy_ctrl(now_ms)

def handle_push_state(now_ms):
    global nav_state, current_step, push_lost_ms
    global push_last_vx, push_last_vy

    # 1. 距离判定
    dx_dist = pos_x - push_start_x
    dy_dist = pos_y - push_start_y
    dist = math.sqrt(dx_dist * dx_dist + dy_dist * dy_dist)

    if dist >= TUNE_PUSH["PUSH_DIST_CM"]:
        stop_move()
        nav_state = S_DONE
        done_beep_once()
        current_step = "PUSH_DONE"
        append_log_line("PUSH_DONE", now_ms)
        print(">> Push complete, dist=%.1f cm" % dist)
        send_wireless_xy_ctrl(now_ms, force=True)
        return

    # 2. 视觉检测
    ok = object_valid_now(now_ms)

    if ok:
        push_lost_ms = 0
        x_err = obj_x_filt - TARGET_X
        push_db_x = max(8.0, OBJ_DB_X * 0.75)
        if abs(x_err) < push_db_x:
            x_err = 0.0

        # Reuse the main lateral gain to avoid duplicated push-stage Kx tuning.
        vx_cmd = Kx * x_err
        vy_cmd = TUNE_PUSH["PUSH_VC"]
        vx_cmd = clamp(vx_cmd, -10.0, 10.0)

        push_last_vx = vx_cmd
        push_last_vy = vy_cmd
        set_move_by_vxvy(vx_cmd, vy_cmd)
        current_step = "PUSHING"
    else:
        if push_lost_ms == 0:
            push_lost_ms = now_ms
        lost_dur = time.ticks_diff(now_ms, push_lost_ms)
        if lost_dur <= TUNE_PUSH["PUSH_LOST_COAST_MS"]:
            set_move_by_vxvy(push_last_vx, push_last_vy)
            current_step = "PUSH_COAST"
        else:
            stop_move()
            current_step = "PUSH_LOST"

    append_log_line(current_step, now_ms)
    send_wireless_xy_ctrl(now_ms)


# ===================== 主程序入口 =====================

