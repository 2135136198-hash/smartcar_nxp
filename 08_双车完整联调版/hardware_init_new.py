# -*- coding: utf-8 -*-
# Hardware initialization and menu-first task lifecycle.

TASK_RUNTIME_SNAPSHOT = None
TASK_ACTIVE = False
TASK_DEVICES_READY = False
EXIT_DEBOUNCE_MS = 50

TASK_RUNTIME_NAMES = (
    "last_tag_dbg_ms",
    "last_tag_ctrl_ms",
    "last_uart_send_ms",
    "log_last_ms",
    "last_orbit_log_ms",
    "yaw_ref",
    "yaw_ref_valid",
    "yaw_init_count",
    "q0",
    "q1",
    "q2",
    "q3",
    "exInt",
    "eyInt",
    "ezInt",
    "AngleOffset_Pit",
    "AngleOffset_Rol",
    "AngleOffset_Yaw",
    "acc_buf",
    "gyro_buf",
    "current_yaw",
    "current_pitch",
    "current_roll",
    "gyro_z",
    "last_calc_us",
    "yaw_err_filt",
    "place_out",
    "cycle_count",
    "pos_x",
    "pos_y",
    "yaw_world_offset",
    "yaw_world",
    "last_odo_ms",
    "kf_yaw",
    "kf_bias",
    "P00",
    "P01",
    "P10",
    "P11",
    "target_id",
    "target_x",
    "target_y",
    "target_weight",
    "target_usable",
    "target_seq",
    "last_rx_ms",
    "obj_x_filt",
    "obj_y_filt",
    "obj_dx_disp",
    "obj_dy_disp",
    "obj_ctrl_x_dir",
    "obj_ctrl_y_dir",
    "obj_st",
    "obj_idx",
    "obj_fr",
    "nav_state",
    "team_ready",
    "team_allow_near",
    "peer_role",
    "peer_state_text",
    "peer_pos_x",
    "peer_pos_y",
    "peer_yaw",
    "peer_ready",
    "peer_allow_near",
    "peer_last_rx_ms",
    "team_rx_cache",
    "team_last_tx_ms",
    "anchor_ref_x",
    "anchor_ref_y",
    "anchor_ref_yaw",
    "anchor_target_x",
    "anchor_target_y",
    "anchor_start_ms",
    "rotated_once",
    "rot_progress_deg",
    "rot_prev_yaw",
    "orbit_last_seen_ms",
    "orbit_radius_proxy",
    "orbit_vt_ref",
    "obj_seen_cnt",
    "obj_aligned_cnt",
    "orbit_entry_cnt",
    "push_start_x",
    "push_start_y",
    "push_lost_ms",
    "push_last_vx",
    "push_last_vy",
    "realign_cnt",
    "nav_phase",
    "nav_phase_start_ms",
    "TARGET_SPEED_1",
    "TARGET_SPEED_2",
    "TARGET_SPEED_3",
    "err_1",
    "err_1_last",
    "err_2",
    "err_2_last",
    "err_3",
    "err_3_last",
    "out_1",
    "out_2",
    "out_3",
    "integral_1",
    "integral_2",
    "integral_3",
    "speed_1",
    "speed_2",
    "speed_3",
    "ticker_count",
    "print_flag",
    "move_params",
    "last_Vc",
    "last_theta",
    "current_step",
    "obj_detected",
    "imu_data_cache",
    "capture_flag",
)


def _clone_state_value(value):
    if isinstance(value, dict):
        return {key: _clone_state_value(val) for key, val in value.items()}
    if isinstance(value, list):
        return [_clone_state_value(item) for item in value]
    if isinstance(value, tuple):
        return tuple(_clone_state_value(item) for item in value)
    if isinstance(value, bytearray):
        return bytearray(value)
    return value


def _take_task_runtime_snapshot():
    global TASK_RUNTIME_SNAPSHOT
    if TASK_RUNTIME_SNAPSHOT is not None:
        return

    TASK_RUNTIME_SNAPSHOT = {}
    for name in TASK_RUNTIME_NAMES:
        TASK_RUNTIME_SNAPSHOT[name] = _clone_state_value(globals()[name])


def _reset_task_runtime_state():
    if TASK_RUNTIME_SNAPSHOT is None:
        _take_task_runtime_snapshot()

    for name, value in TASK_RUNTIME_SNAPSHOT.items():
        globals()[name] = _clone_state_value(value)


def _init_basic_hardware():
    global led, beep, switch_exit, state_exit, lcd, wireless

    led = Pin("C4", Pin.OUT, pull=Pin.PULL_UP_47K, value=True)
    beep = Pin("D24", Pin.OUT, value=False)
    switch_exit = Pin("D9", Pin.IN, pull=Pin.PULL_UP_47K)
    state_exit = switch_exit.value()

    cs = Pin("B29", Pin.OUT, value=True)
    cs.high()
    cs.low()
    rst = Pin("B31", Pin.OUT, value=True)
    dc = Pin("B5", Pin.OUT, value=True)
    blk = Pin("C21", Pin.OUT, value=True)
    drv = LCD_Drv(
        SPI_INDEX=2,
        BAUDRATE=60000000,
        DC_PIN=dc,
        RST_PIN=rst,
        LCD_TYPE=LCD_Drv.LCD200_TYPE,
    )
    lcd = LCD(drv)
    lcd.color(0xFFFF, 0x0000)
    lcd.mode(2)
    lcd.clear(0x0000)

    if globals().get("TEAM_DISABLE_WIRELESS_MENU_UART", False):
        wireless = None
        print("Wireless init disabled for dual-vehicle build.")
    else:
        try:
            wireless = WIRELESS_UART(460800)
            try:
                wireless.info()
            except Exception:
                pass
            print("Wireless ready.")
        except Exception as exc:
            wireless = None
            print("Wireless init skipped: %s" % exc)

    if TEAM_ROLE == ROLE_MASTER:
        menu_init(lcd)
        menu_render(time.ticks_ms())
    else:
        if lcd:
            lcd.clear(0x0000)
            lcd.str24(10, 20, "SLAVE MODE", 0xFFE0)
            lcd.str16(10, 55, "Waiting for master", 0xFFFF)
            lcd.str16(10, 75, "RUN auto start", 0x07E0)


def _ensure_task_devices_ready():
    global encoder_1, encoder_2, encoder_3
    global motor_1, motor_2, motor_3
    global imu, uart_obj
    global TASK_DEVICES_READY

    if TASK_DEVICES_READY:
        return

    encoder_1 = encoder("D15", "D16", True)
    encoder_2 = encoder("D13", "D14")
    encoder_3 = encoder("C2", "C3")

    motor_1 = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C30_DIR_C31, 13000, duty=0, invert=True)
    motor_2 = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C28_DIR_C29, 13000, duty=0, invert=False)
    motor_3 = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_D4_DIR_D5, 13000, duty=0, invert=True)

    imu = IMU660RX()
    try:
        imu.info()
    except Exception:
        pass

    uart_obj = UART(5)
    uart_obj.init(460800)
    TASK_DEVICES_READY = True


def _prime_imu_filters():
    try:
        imu_data = imu.get()
        init_acc = (imu_data[1], -imu_data[0], -imu_data[2])
        init_gyro = (imu_data[4], -imu_data[3], -imu_data[5])
        for _ in range(FILTER_NUM):
            sliding_filter(init_acc, init_gyro)
    except Exception as exc:
        print("IMU prime failed: %s" % exc)


def _stop_task_timers():
    global pit_capture, pit_calc

    if pit_capture:
        try:
            pit_capture.stop()
        except Exception:
            pass
    if pit_calc:
        try:
            pit_calc.stop()
        except Exception:
            pass

    pit_capture = None
    pit_calc = None


def _start_task_timers():
    global pit_capture, pit_calc

    _stop_task_timers()

    pit_capture = ticker(1)
    pit_capture.capture_list(imu, encoder_1, encoder_2, encoder_3)
    pit_capture.callback(pit_capture_cb)
    pit_capture.start(10)

    pit_calc = ticker(2)
    pit_calc.callback(pit_calc_cb)
    pit_calc.start(10)


def _start_task_run():
    global TASK_ACTIVE, cycle_count, last_tag_ctrl_ms

    if TASK_ACTIVE:
        return True

    try:
        _reset_task_runtime_state()

        if TEAM_ROLE == ROLE_MASTER:
            _ensure_task_devices_ready()

        if not globals().get("log_file", None):
            init_log_file()

        menu_begin_task()
        team_open_transport()

        if TEAM_ROLE == ROLE_MASTER:
            _prime_imu_filters()
            calibrate_offset(imu)
            _start_task_timers()
        else:
            stop_move()

        TASK_ACTIVE = True
        cycle_count = 0
        last_tag_ctrl_ms = time.ticks_ms()
        append_log_line("TASK_START", last_tag_ctrl_ms)
        return True

    except Exception as exc:
        print("Task start failed: %s" % exc)
        append_log_line("TASK_INIT_ERR", time.ticks_ms())
        _stop_task_timers()
        team_close_transport()
        stop_move()
        stop()
        TASK_ACTIVE = False
        menu_return_from_task("TASK INIT FAIL")
        return False


def _stop_task_run(menu_note, log_step):
    global TASK_ACTIVE, capture_flag

    append_log_line(log_step, time.ticks_ms())
    _stop_task_timers()
    team_close_transport()
    capture_flag = False
    TASK_ACTIVE = False
    stop_move()
    stop()
    if TEAM_ROLE == ROLE_MASTER:
        menu_return_from_task(menu_note)
    else:
        if lcd:
            lcd.clear(0x0000)
            lcd.str24(10, 20, "SLAVE STOPPED", 0xF800)
            lcd.str16(10, 55, menu_note[:24], 0xFFFF)


def _task_state_name():
    return {
        S_IDLE: "IDLE",
        S_ALIGN_OBJ: "ALIGN",
        S_DONE: "DONE",
        S_ORBIT_90: "ORBIT",
        S_REALIGN: "REALIGN",
        S_PUSH: "PUSH",
        S_NAV_TO_SCAN: "NAV",
        S_ANCHOR_RETREAT: "ANCHOR",
        S_WAIT_PARTNER: "WAIT",
    }.get(nav_state, "UNKNOWN")


def _run_task_step(now_ms):
    global cycle_count, last_tag_ctrl_ms

    team_tick(now_ms)

    if TEAM_ROLE == ROLE_SLAVE:
        return

    poll_object_uart()
    cycle_count += 1

    if time.ticks_diff(now_ms, last_tag_ctrl_ms) <= 20:
        return

    last_tag_ctrl_ms = now_ms

    if nav_state == S_DONE:
        _stop_task_run("TASK DONE", "TASK_DONE")
        return

    if nav_state == S_NAV_TO_SCAN:
        handle_nav_state(now_ms)
    elif nav_state == S_IDLE:
        handle_idle_state(now_ms)
    elif nav_state == S_ALIGN_OBJ:
        handle_align_state(now_ms, beep)
    elif nav_state == S_ORBIT_90:
        handle_orbit_state(now_ms)
    elif nav_state == S_REALIGN:
        handle_realign_state(now_ms)
    elif nav_state == S_PUSH:
        handle_push_state(now_ms)
    elif nav_state == S_ANCHOR_RETREAT:
        handle_anchor_retreat_state(now_ms)
    elif nav_state == S_WAIT_PARTNER:
        handle_wait_partner_state(now_ms)
    else:
        stop_move()

    if nav_state == S_DONE:
        _stop_task_run("TASK DONE", "TASK_DONE")
        return

    if cycle_count % 10 == 0:
        cycle_count = 0
        ref_status = "LOCKED" if yaw_ref_valid else "WAIT_REF"
        print(
            "State:%s | Ref:%s | X=%.1fcm | Y=%.1fcm | YawW=%.1f | Obj x=%d y=%d"
            % (_task_state_name(), ref_status, pos_x, pos_y, yaw_world, target_x, target_y)
        )
        update_lcd_running_data()
        periodic_log(now_ms)


def _check_exit_switch():
    global state_exit

    current_exit = switch_exit.value()
    if current_exit == state_exit:
        return False

    time.sleep_ms(EXIT_DEBOUNCE_MS)
    confirmed = switch_exit.value()
    if confirmed == state_exit:
        return False

    state_exit = confirmed
    return confirmed == 0


def _request_program_exit(log_step, line2_text):
    global running, TASK_ACTIVE, capture_flag

    print("Exit requested: %s" % log_step)
    append_log_line(log_step, time.ticks_ms())
    _stop_task_timers()
    team_close_transport()
    capture_flag = False
    TASK_ACTIVE = False
    try:
        stop_move()
    except Exception:
        pass
    try:
        stop()
    except Exception:
        pass
    if lcd:
        lcd.clear(0x0000)
        lcd.str24(10, 40, "Program Exiting", 0xF800)
        lcd.str16(10, 75, line2_text[:24], 0xFFFF)
    time.sleep_ms(300)
    running = False


def run_main():
    global running
    global led, beep, switch_exit, state_exit
    global encoder_1, encoder_2, encoder_3
    global motor_1, motor_2, motor_3
    global lcd, imu, uart_obj, wireless
    global pit_capture, pit_calc
    global TASK_ACTIVE, TASK_DEVICES_READY

    running = True
    TASK_ACTIVE = False
    TASK_DEVICES_READY = False

    led = None
    beep = None
    switch_exit = None
    state_exit = 1
    encoder_1 = None
    encoder_2 = None
    encoder_3 = None
    motor_1 = None
    motor_2 = None
    motor_3 = None
    lcd = None
    imu = None
    uart_obj = None
    wireless = None
    pit_capture = None
    pit_calc = None

    try:
        print("Boot menu-first runtime...")
        _take_task_runtime_snapshot()
        _init_basic_hardware()
        if TEAM_ROLE == ROLE_MASTER:
            print("Menu ready. Waiting for RUN TASK.")
        else:
            print("Slave ready. Auto starting wait task.")
            _start_task_run()

        while running:
            now_ms = time.ticks_ms()

            if TEAM_ROLE == ROLE_MASTER:
                menu_process(now_ms)

            if TEAM_ROLE == ROLE_MASTER and menu_take_exit_request():
                _request_program_exit("MENU_EXIT", "Menu Exit")
            elif _check_exit_switch():
                _request_program_exit("EXIT_KEY", "D9 Exit")
            elif TEAM_ROLE == ROLE_MASTER and (not TASK_ACTIVE) and menu_take_run_request():
                _start_task_run()
            elif TASK_ACTIVE:
                try:
                    _run_task_step(now_ms)
                except Exception as exc:
                    print("Task loop error: %s" % exc)
                    append_log_line("TASK_LOOP_ERR", time.ticks_ms())
                    _stop_task_run("TASK ERROR", "TASK_ERROR")

            gc.collect()
            time.sleep_ms(1)

    except Exception as exc:
        print("Boot/init failed: %s" % exc)
        append_log_line("INIT_ERR", time.ticks_ms())
        running = False

    finally:
        print("Program exiting, cleanup...")
        _stop_task_timers()
        team_close_transport()
        running = False
        try:
            stop_move()
        except Exception:
            pass
        try:
            stop()
        except Exception:
            pass
        try:
            if led:
                led.value(True)
            if beep:
                beep.low()
            if lcd:
                lcd.clear(0x0000)
                lcd.str24(10, 40, "Program Exited", 0xFFFF)
            append_log_line("POWER_OFF", time.ticks_ms())
        except Exception:
            pass
        close_log_file()

    print("Program exited.")
