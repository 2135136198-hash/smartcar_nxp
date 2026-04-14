# -*- coding: utf-8 -*-
# Algorithm and control functions.
#
# 1. yaw_kalman_update()  dt  kf_dt 
# =============================================================

def yaw_kalman_update(gyro_z, speed_1, speed_2, speed_3, Vc, dt):
    global kf_yaw, kf_bias
    global P00, P01, P10, P11

    # yaw
    yaw_pred = kf_yaw

    kf_yaw += (gyro_z - kf_bias) * dt

    P00 += dt * (dt * P11 - P01 - P10 + Q_yaw)
    P01 -= dt * P11
    P10 -= dt * P11
    P11 += Q_bias

    static_cond = (
            abs(gyro_z) < 0.5 and  # 
            Vc < 1.0 and  # 0
            abs(speed_1) < 1.0 and abs(speed_2) < 1.0 and abs(speed_3) < 1.0  # 
    )

    if static_cond:
        z = kf_yaw - yaw_pred  # yaw0

        S = P00 + R_static
        K0 = P00 / S
        K1 = P10 / S

        kf_yaw -= K0 * z
        kf_bias -= K1 * z

        P00 -= K0 * P00
        P01 -= K0 * P01
        P10 -= K1 * P00
        P11 -= K1 * P01

        # 
        kf_bias *= 0.999

    return kf_yaw



def place_pid(error):
    global place_out

    if abs(error) < ERROR_DEAD_ZONE:
        error = 0.0

    # Z
    place_out = place_kp * error - place_gyro_kd * gyro_z

    if ENABLE_MIN_DIR_OUT and error != 0.0 and abs(move_params["Vc"]) < 5:
        if 0 < place_out < MIN_DIR_OUT:
            place_out = MIN_DIR_OUT
        elif -MIN_DIR_OUT < place_out < 0:
            place_out = -MIN_DIR_OUT

    # Z
    place_out = max(DIR_OUT_MIN, min(place_out, DIR_OUT_MAX))



def set_move_params(Vc, theta, Z_base=0.0):
    """
    Update motion command parameters.
    :param Vc: linear speed command [0, MAX_VC]
    :param theta: movement direction in degrees
    :param Z_base: base yaw-rate command
    """
    global move_params
    move_params["Vc"] = max(0.0, min(float(Vc), MAX_VC))  # 
    move_params["theta"] = float(theta) % 360.0
    move_params["Z_base"] = float(Z_base)


# =====================  =====================

def move_forward(Vc):
    """"""
    set_move_params(Vc, 90.0)

def move_left(Vc):
    """"""
    set_move_params(Vc, 180.0)

def move_right(Vc):
    """"""
    set_move_params(Vc, 0.0)

def move_backward(Vc):
    """"""
    set_move_params(Vc, 270.0)

def move_diag_forward_left(Vc):
    """Move diagonally forward-left (45 deg)."""
    set_move_params(Vc, 45.0)

def move_diag_forward_right(Vc):
    """Move diagonally forward-right (135 deg)."""
    set_move_params(Vc, 135.0)

def stop_move():
    """"""
    set_move_params(0.0, 90.0, 0.0)



def move_with_heading(Vc, theta, Z_base=0):
    """
    Convert (Vc, theta, yaw command) into three wheel target speeds.
    :param Vc: linear speed magnitude
    :param theta: movement direction in degrees
    :param Z_base: open-loop yaw-rate command
    """
    global TARGET_SPEED_1, TARGET_SPEED_2, TARGET_SPEED_3, place_out, last_Vc, last_theta

    # 
    theta = float(theta) % 360.0
    if abs(last_Vc) < 0.5 and Vc > 0:
        last_theta = theta
    smooth_Vc = (1 - SPEED_SMOOTH_ALPHA) * last_Vc + SPEED_SMOOTH_ALPHA * Vc
    smooth_theta = (1 - SPEED_SMOOTH_ALPHA) * last_theta + SPEED_SMOOTH_ALPHA * theta
    last_Vc = smooth_Vc
    last_theta = smooth_theta

    # Vc0_base
    pure_rotate = (abs(smooth_Vc) < 0.5 and abs(Z_base) > 0.01)
    low_speed_hold = (abs(smooth_Vc) < LOW_VC_NO_YAW_CORR and abs(Z_base) < 0.01)
    # yaw_ref
    Z_corr = 0.0 if (pure_rotate or low_speed_hold) else place_out * (1.0 if smooth_Vc > 0 else 0.8)
    Z = Z_base + Z_corr

    theta_rad = math.radians(smooth_theta)

    vx = smooth_Vc * math.cos(theta_rad)
    vy = smooth_Vc * math.sin(theta_rad)

    # 
    t1 = -vx * math.sin(math.radians(30)) + vy * math.cos(math.radians(30)) + Z
    t2 = -vx * math.sin(math.radians(150)) + vy * math.cos(math.radians(150)) + Z
    t3 = -vx * math.sin(math.radians(270)) + vy * math.cos(math.radians(270)) + Z

    t1 = -t1
    t2 = -t2
    t3 = -t3

    if smooth_Vc > 0 and abs(Z_base) < 0.01:
        max_v = max(abs(t1), abs(t2), abs(t3))
        if max_v > smooth_Vc:
            scale = smooth_Vc / max_v
            t1 *= scale
            t2 *= scale
            t3 *= scale

    # 
    TARGET_SPEED_1 = int(round(t1))
    TARGET_SPEED_2 = int(round(t2))
    TARGET_SPEED_3 = int(round(t3))



def stop():
    """Emergency stop."""
    global TARGET_SPEED_1, TARGET_SPEED_2, TARGET_SPEED_3
    TARGET_SPEED_1 = TARGET_SPEED_2 = TARGET_SPEED_3 = 0
    motor_1.duty(0)
    motor_2.duty(0)
    motor_3.duty(0)
    print("car stopped")


# ===================== IMU+ =====================
# 
imu_data_cache = None
capture_flag = False

def pit_capture_cb(t):
    global imu_data_cache, capture_flag
    try:
        imu_data_cache = imu.get()
        capture_flag = True
    except Exception as e:
        print("capture error: %s" % e)
        capture_flag = False



def pit_calc_cb(t):
    global speed_1, speed_2, speed_3, out_1, out_2, out_3, integral_1, integral_2, integral_3
    global err_1_last, err_2_last, err_3_last, ticker_count, print_flag
    global yaw_ref, yaw_ref_valid, yaw_init_count, current_yaw
    global yaw_err_filt, gyro_z, running, pos_x, pos_y, yaw_world_offset, yaw_world
    global last_odo_ms  # 
    global last_calc_us

    if not running or not capture_flag:
        stop()
        return

    # ========== t ==========
    now_us = time.ticks_us()
    if last_calc_us == 0:
        dt = DT_DEFAULT
    else:
        dt = time.ticks_diff(now_us, last_calc_us) * 1e-6
        if dt < DT_MIN or dt > DT_MAX:
            dt = DT_DEFAULT
    last_calc_us = now_us

    pitch, roll, mahony_yaw = pose_calculate(imu_data_cache, dt)

    current_yaw = yaw_kalman_update(gyro_z, speed_1, speed_2, speed_3, move_params["Vc"], dt)

    # 3. 
    if not yaw_ref_valid:
        yaw_init_count += 1
        if yaw_init_count >= 50:
            yaw_ref = current_yaw
            yaw_world_offset = current_yaw  # 
            yaw_ref_valid = True
            last_odo_ms = time.ticks_ms()
            print("yaw_ref initialized: %.2f" % yaw_ref)
            stop_move()
        else:
            return

    # 1aw_world
    yaw_world = current_yaw - yaw_world_offset
    if yaw_world > 180:
        yaw_world -= 360
    elif yaw_world < -180:
        yaw_world += 360

    # 4. +
    err = yaw_ref - current_yaw
    if err > 180:
        err -= 360
    elif err < -180:
        err += 360
    yaw_err_filt = (1 - YAW_ERR_ALPHA) * yaw_err_filt + YAW_ERR_ALPHA * err

    place_pid(yaw_err_filt)

    ticker_count += 1
    if ticker_count % ENC_PERIOD == 0:
        speed_1 = encoder_1.get()
        speed_2 = encoder_2.get()
        speed_3 = encoder_3.get()

        # PWM
        pwm_ff_1 = TARGET_SPEED_1 * PWM_FF_GAIN_1
        pwm_ff_2 = TARGET_SPEED_2 * PWM_FF_GAIN_2
        pwm_ff_3 = TARGET_SPEED_3 * PWM_FF_GAIN_3

        # PI
        err_1 = TARGET_SPEED_1 - speed_1
        err_2 = TARGET_SPEED_2 - speed_2
        err_3 = TARGET_SPEED_3 - speed_3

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

        # PWM
        pwm_1 = min(max(pwm_1, PWM_MIN), PWM_MAX)
        pwm_2 = min(max(pwm_2, PWM_MIN), PWM_MAX)
        pwm_3 = min(max(pwm_3, PWM_MIN), PWM_MAX)

        motor_1.duty(int(pwm_1))
        motor_2.duty(int(pwm_2))
        motor_3.duty(int(pwm_3))

        #  1T*ENC_PERIOD
        now_ms = time.ticks_ms()
        dt_ms = time.ticks_diff(now_ms, last_odo_ms)
        last_odo_ms = now_ms
        dt = dt_ms / 1000.0  # 

        # Wheel-speed scale calibrated on 0.5m test.
        WHEEL_SPEED_SCALE_X = 1.111
        WHEEL_SPEED_SCALE_Y = 1.114  # 

        # 1) wheel speed -> body-frame velocity
        vx_body, vy_body = omni_forward_kinematics(
            speed_1,
            speed_2,
            speed_3
        )
        yaw_rad = math.radians(yaw_world)
        vx_world = vx_body * math.cos(yaw_rad) - vy_body * math.sin(yaw_rad)
        vy_world = vx_body * math.sin(yaw_rad) + vy_body * math.cos(yaw_rad)

        # 1/Y
        vx_world = -vx_world * WHEEL_SPEED_SCALE_X
        vy_world = -vy_world * WHEEL_SPEED_SCALE_Y

        pos_x += vx_world * dt
        pos_y += vy_world * dt

        print_flag = True
        led.toggle()

    # 7. 
    move_with_heading(move_params["Vc"], move_params["theta"], move_params["Z_base"])



def omni_forward_kinematics(s1, s2, s3):
    """
    Convert three wheel speeds to body-frame velocity.
    Returns (vx_body, vy_body).
    """
    vx = (2.0 / 3.0) * (s3 - 0.5 * s1 - 0.5 * s2)
    vy = (2.0 / 3.0) * (math.sqrt(3) / 2.0) * (s1 - s2)
    return vx, vy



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

    halfT = dt * 0.5  # 

    gx, gy, gz = [v * Gyro_Gr for v in gyro]
    ax, ay, az = [v * Acc_Gr for v in acc]

    # 
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 1e-6:
        return 0, 0, 0
    ax /= norm
    ay /= norm
    az /= norm

    vx = 2 * (q1 * q3 - q0 * q2)
    vy = 2 * (q0 * q1 + q2 * q3)
    vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3

    # 
    ex = ay * vz - az * vy
    ey = az * vx - ax * vz
    ez = ax * vy - ay * vx

    exInt += ex * Ki * dt
    eyInt += ey * Ki * dt
    ezInt += ez * Ki * dt

    # 
    gx += Kp * ex + exInt
    gy += Kp * ey + eyInt
    gz += Kp * ez + ezInt

    q0 += (-q1 * gx - q2 * gy - q3 * gz) * halfT
    q1 += (q0 * gx + q2 * gz - q3 * gy) * halfT
    q2 += (q0 * gy - q1 * gz + q3 * gx) * halfT
    q3 += (q0 * gz + q1 * gy - q2 * gx) * halfT

    norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
    if norm > 1e-6:
        q0 /= norm
        q1 /= norm
        q2 /= norm
        q3 /= norm

    roll = math.degrees(math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q0 * q2 - q3 * q1)))))
    mahony_yaw = math.degrees(math.atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)))

    gyro_z = math.degrees(gz)

    return pitch, roll, mahony_yaw

def pose_calculate(imu_data, dt):
    global current_yaw, current_pitch, current_roll, gyro_z

    if sum(abs(v) for v in imu_data) < 1e-6:
        return current_pitch, current_roll, current_yaw

    imu_ax, imu_ay, imu_az = imu_data[0], imu_data[1], imu_data[2]
    imu_gx, imu_gy, imu_gz = imu_data[3], imu_data[4], imu_data[5]

    # ahony
    raw_acc = (imu_ay, -imu_ax, -imu_az)
    raw_gyro = (imu_gy, -imu_gx, -imu_gz)

    # 
    filt_acc, raw_gyro = sliding_filter(raw_acc, raw_gyro)

    pitch, roll, mahony_yaw = mahony_update(raw_gyro, filt_acc, dt)

    pitch -= AngleOffset_Pit
    roll -= AngleOffset_Rol

    # 
    current_pitch = pitch
    current_roll = roll

    return pitch, roll, mahony_yaw



def calibrate_offset(imu, sample_times=50):
    global AngleOffset_Pit, AngleOffset_Rol, AngleOffset_Yaw, lcd, beep
    pit_sum, rol_sum, yaw_sum = 0.0, 0.0, 0.0

    # LCD
    lcd.clear(0x0000)
    lcd.str24(10, 20, "Calibrating Offset...", 0xFFFF)
    lcd.str16(10, 50, "Keep IMU Still!", 0x07E0)
    print("IMU...")

    for _ in range(sample_times):
        imu_data = imu.get()
        pitch, roll, yaw = pose_calculate(imu_data, DT_DEFAULT)
        pit_sum += pitch
        rol_sum += roll
        yaw_sum += yaw
        time.sleep_ms(10)

    AngleOffset_Pit = pit_sum / sample_times
    AngleOffset_Rol = rol_sum / sample_times
    AngleOffset_Yaw = yaw_sum / sample_times

    # LCD
    lcd.clear(0x0000)
    lcd.str24(10, 20, "Offset Calibrated", 0xFFFF)
    lcd.str16(10, 50, "Pitch:%.2f" % AngleOffset_Pit, 0xF800)
    lcd.str16(10, 70, "Roll:%.2f" % AngleOffset_Rol, 0x07E0)
    lcd.str16(10, 90, "Yaw:%.2f" % AngleOffset_Yaw, 0x001F)
    time.sleep_ms(1000)

    beep.high()
    time.sleep_ms(100)
    beep.low()

    print(" - Pitch=%.2f, Roll=%.2f, Yaw=%.2f" % (AngleOffset_Pit, AngleOffset_Rol, AngleOffset_Yaw))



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
    Convert body-frame (vx, vy) command to (Vc, theta).
    Positive x points right, positive y points forward.
    """
    Vc = math.sqrt(vx * vx + vy * vy)
    if Vc < 0.01:
        set_move_params(0.0, 90.0, Z_base)
        return

    theta = math.degrees(math.atan2(vy, vx)) % 360.0
    Vc = clamp(Vc, 0.0, MAX_VC)
    set_move_params(Vc, theta, Z_base)



def set_move_by_vxvy_world(vx_w, vy_w, Z_base=0.0):
    """
    Convert world-frame (vx_w, vy_w) to body-frame and call set_move_by_vxvy.
    """
    yaw_rad = math.radians(yaw_world)

    vx_b = vx_w * math.cos(yaw_rad) + vy_w * math.sin(yaw_rad)
    vy_b = -vx_w * math.sin(yaw_rad) + vy_w * math.cos(yaw_rad)

    set_move_by_vxvy(vx_b, vy_b, Z_base)

def obj_align_xy():
    """
    Dual-camera simplified policy:
    - Bottom camera: approach only (no finish decision).
    - Top camera: precise alignment and stop decision.
    """
    global last_tag_dbg_ms, obj_x_filt, obj_y_filt, obj_aligned_cnt
    global current_step, obj_detected
    global obj_dx_disp, obj_dy_disp, obj_ctrl_x_dir, obj_ctrl_y_dir
    global log_align_state, log_align_x_err_raw, log_align_y_err_raw, log_align_x_err_db, log_align_y_err_db
    global log_align_db_x, log_align_db_y, log_align_deadband_x, log_align_deadband_y
    global log_aligned_cnt, log_aligned_need

    log_align_db_x = OBJ_DB_X
    log_align_db_y = OBJ_DB_Y

    if not yaw_ref_valid:
        log_align_state = "NO_YAW_REF"
        log_align_x_err_raw = 0.0
        log_align_y_err_raw = 0.0
        log_align_x_err_db = 0.0
        log_align_y_err_db = 0.0
        log_align_deadband_x = 0
        log_align_deadband_y = 0
        log_aligned_cnt = 0
        stop_move()
        return False

    now = time.ticks_ms()

    fake_obj = (
        target_usable == 0 or
        (abs(target_weight) < 0.01 and target_x == 0 and target_y == 0) or
        (target_id == 0 and target_weight == 0.0)
    )

    lost = (not last_rx_ms) or (time.ticks_diff(now, last_rx_ms) > OBJ_TIMEOUT_MS) or fake_obj
    if lost:
        obj_aligned_cnt = 0
        log_aligned_cnt = 0
        log_align_state = "OBJ_LOST"
        log_align_x_err_raw = 0.0
        log_align_y_err_raw = 0.0
        log_align_x_err_db = 0.0
        log_align_y_err_db = 0.0
        log_align_deadband_x = 0
        log_align_deadband_y = 0
        obj_dx_disp = 0.0
        obj_dy_disp = 0.0
        obj_ctrl_x_dir = "HOLD"
        obj_ctrl_y_dir = "HOLD"
        stop_move()
        current_step = "OBJ_LOST"
        obj_detected = False
        send_wireless_xy_ctrl(now)
        return False

    if target_weight < OBJ_W_MIN:
        obj_aligned_cnt = 0
        log_aligned_cnt = 0
        log_align_state = "LOW_WEIGHT"
        log_align_x_err_raw = 0.0
        log_align_y_err_raw = 0.0
        log_align_x_err_db = 0.0
        log_align_y_err_db = 0.0
        log_align_deadband_x = 0
        log_align_deadband_y = 0
        obj_dx_disp = 0.0
        obj_dy_disp = 0.0
        obj_ctrl_x_dir = "HOLD"
        obj_ctrl_y_dir = "HOLD"
        stop_move()
        current_step = "LOW_WEIGHT"
        obj_detected = True
        send_wireless_xy_ctrl(now)
        return False

    using_top = (target_source == SRC_NEAR)
    if using_top:
        y_target = TUNE_ALIGN["ALIGN_TARGET_Y_TOP"]
        ky = KY_TOP
        vy_limit = MAX_VY_TOP
        min_vy_cmd = MIN_VY_CMD_TOP
        log_aligned_need = TUNE_ALIGN["TOP_ALIGNED_NEED"]
    else:
        y_target = TUNE_ALIGN["ALIGN_TARGET_Y_BOTTOM"]
        ky = KY_BOTTOM
        vy_limit = MAX_VY_BOTTOM
        min_vy_cmd = BOTTOM_APPROACH_MIN_VY
        log_aligned_need = TUNE_ALIGN["TOP_ALIGNED_NEED"]

    x_err = obj_x_filt - TARGET_X
    y_err = obj_y_filt - y_target
    log_align_x_err_raw = x_err
    log_align_y_err_raw = y_err
    obj_dx_disp = x_err
    obj_dy_disp = y_err

    if abs(x_err) < OBJ_DB_X:
        x_err = 0.0

    if using_top and abs(y_err) < OBJ_DB_Y:
        y_err = 0.0

    log_align_x_err_db = x_err
    log_align_y_err_db = y_err
    log_align_deadband_x = 1 if x_err == 0.0 else 0
    log_align_deadband_y = 1 if (using_top and y_err == 0.0) else 0

    vx_cmd = KX_ALIGN * x_err
    vy_cmd = -ky * y_err

    if ENABLE_MIN_CMD_COMP:
        if x_err != 0.0 and abs(vx_cmd) < MIN_VX_CMD:
            vx_cmd = MIN_VX_CMD if vx_cmd > 0 else -MIN_VX_CMD
        if y_err != 0.0 and abs(vy_cmd) < min_vy_cmd:
            vy_cmd = min_vy_cmd if vy_cmd > 0 else -min_vy_cmd

    if using_top and y_err == 0.0 and x_err != 0.0 and abs(x_err) <= TOP_X_END_BOOST_ERR:
        if abs(vx_cmd) < TOP_X_END_BOOST_MIN_VX:
            vx_cmd = TOP_X_END_BOOST_MIN_VX if x_err > 0 else -TOP_X_END_BOOST_MIN_VX

    if (not using_top) and vy_cmd < 0.0:
        vy_cmd = 0.0

    vx_cmd = clamp(vx_cmd, -22.0, 22.0)
    vy_cmd = clamp(vy_cmd, -vy_limit, vy_limit)

    obj_ctrl_x_dir = "LEFT" if vx_cmd > 0.1 else ("RIGHT" if vx_cmd < -0.1 else "HOLD")
    obj_ctrl_y_dir = "FWD" if vy_cmd > 0.1 else ("BWD" if vy_cmd < -0.1 else "HOLD")

    set_move_by_vxvy(vx_cmd, vy_cmd, Z_base=0.0)

    if not using_top:
        obj_aligned_cnt = 0
        log_aligned_cnt = 0
        log_align_state = "BOTTOM_APPROACH"
        current_step = "BOTTOM_APPROACH"
        obj_detected = True
        send_wireless_xy_ctrl(now)
        return False

    if x_err == 0.0 and y_err == 0.0:
        obj_aligned_cnt += 1
    else:
        obj_aligned_cnt = 0

    log_aligned_cnt = obj_aligned_cnt
    aligned = (obj_aligned_cnt >= TUNE_ALIGN["TOP_ALIGNED_NEED"])
    log_align_state = "TOP_ALIGNED" if aligned else "TOP_ALIGNING"

    if PRINT_ENABLE and time.ticks_diff(now, last_tag_dbg_ms) > 200:
        last_tag_dbg_ms = now
        print("TopAlign x:%.1f y:%.1f target_x:%.1f target_y:%.1f x_err:%.1f y_err:%.1f vx:%.1f vy:%.1f cnt:%d/%d" %
              (obj_x_filt, obj_y_filt, TARGET_X, TUNE_ALIGN["ALIGN_TARGET_Y_TOP"], x_err, y_err, vx_cmd, vy_cmd,
               obj_aligned_cnt, TUNE_ALIGN["TOP_ALIGNED_NEED"]))

    current_step = "TOP_ALIGNED" if aligned else "TOP_ALIGNING"
    obj_detected = True
    send_wireless_xy_ctrl(now)
    return aligned


def _cached_source_valid(src, now_ms):
    """Validate cached source data directly, independent of active target source."""
    if src == SRC_NEAR:
        s_id, s_x, s_y = near_id, near_x, near_y
        s_w, s_u, s_last = near_weight, near_usable, near_last_rx_ms
    else:
        s_id, s_x, s_y = far_id, far_x, far_y
        s_w, s_u, s_last = far_weight, far_usable, far_last_rx_ms

    fake_obj = (
        s_u == 0 or
        (abs(s_w) < 0.01 and s_x == 0 and s_y == 0) or
        (s_id == 0 and s_w == 0.0)
    )
    fresh = s_last and (time.ticks_diff(now_ms, s_last) <= OBJ_TIMEOUT_MS)
    return (not fake_obj) and fresh and (s_w >= OBJ_W_MIN)


def top_valid_now(now_ms):
    return _cached_source_valid(SRC_NEAR, now_ms)


def bottom_valid_now(now_ms):
    return _cached_source_valid(SRC_FAR, now_ms)


def object_valid_now(now_ms):
    """Use both caches to determine whether we have a usable object."""
    return top_valid_now(now_ms) or bottom_valid_now(now_ms)


def _enter_bottom_approach_phase(now_ms, step_name=None):
    global align_phase, top_lock_seen_cnt, top_lock_lost_cnt, obj_aligned_cnt, log_aligned_cnt, current_step

    align_phase = ALIGN_PHASE_BOTTOM
    top_lock_seen_cnt = 0
    top_lock_lost_cnt = 0
    obj_aligned_cnt = 0
    log_aligned_cnt = 0
    set_cam_select_override("FORCE_BOTTOM")
    current_step = "BOTTOM_APPROACH"
    if step_name:
        append_log_line(step_name, now_ms)


def _enter_top_lock_phase(now_ms):
    global align_phase, top_lock_seen_cnt, top_lock_lost_cnt, obj_aligned_cnt, log_aligned_cnt, current_step

    align_phase = ALIGN_PHASE_TOP_LOCK
    top_lock_seen_cnt = 0
    top_lock_lost_cnt = 0
    obj_aligned_cnt = 0
    log_aligned_cnt = 0
    set_cam_select_override("FORCE_TOP")
    current_step = "TOP_LOCK"
    append_log_line("TOP_LOCK_ENTER", now_ms)
    print(">> Enter TOP_LOCK (force TOP camera)")


def enter_done_state(beep, now_ms):
    """"""
    global nav_state, current_step, align_phase, top_lock_lost_cnt
    stop_move()
    set_cam_select_override("FORCE_TOP")
    align_phase = ALIGN_PHASE_TOP_LOCK
    top_lock_lost_cnt = 0
    nav_state = S_DONE
    append_log_line("ENTER_DONE", now_ms)
    print(">> Enter S_DONE (top camera aligned)")
    try:
        beep.high()
        time.sleep_ms(120)
        beep.low()
    except Exception:
        pass
    current_step = "DONE"
    send_wireless_xy_ctrl(now_ms, force=True)


def handle_idle_state(now_ms):
    """"""
    global obj_seen_cnt, obj_aligned_cnt, nav_state, current_step, obj_detected
    global align_phase, top_lock_seen_cnt, top_lock_lost_cnt

    if object_valid_now(now_ms):
        obj_seen_cnt += 1
    else:
        obj_seen_cnt = 0

    if obj_seen_cnt >= TUNE_ALIGN["OBJ_SEEN_NEED"]:
        stop_move()
        obj_aligned_cnt = 0
        _enter_bottom_approach_phase(now_ms)
        nav_state = S_ALIGN_OBJ
        append_log_line("ENTER_ALIGN", now_ms)
        print(">> Enter S_ALIGN_OBJ (BOTTOM_APPROACH -> TOP_LOCK)")
        send_wireless_xy_ctrl(now_ms, force=True)
        return

    set_cam_select_override(None)
    align_phase = ALIGN_PHASE_BOTTOM
    top_lock_seen_cnt = 0
    top_lock_lost_cnt = 0
    stop_move()
    current_step = "IDLE"
    obj_detected = False


def handle_align_state(now_ms, beep):
    """"""
    global top_lock_seen_cnt, top_lock_lost_cnt

    if align_phase == ALIGN_PHASE_BOTTOM:
        if top_valid_now(now_ms):
            top_lock_seen_cnt += 1
        else:
            top_lock_seen_cnt = 0

        obj_align_xy()
        if top_lock_seen_cnt >= TOP_LOCK_SEEN_NEED:
            _enter_top_lock_phase(now_ms)
        return

    if top_valid_now(now_ms):
        top_lock_lost_cnt = 0
    else:
        top_lock_lost_cnt += 1
        if top_lock_lost_cnt >= TOP_LOCK_LOST_NEED:
            _enter_bottom_approach_phase(now_ms, "TOP_LOCK_LOST")
            print(">> Top lost, fallback to BOTTOM_APPROACH")
            return

    aligned = obj_align_xy()
    if aligned:
        enter_done_state(beep, now_ms)



