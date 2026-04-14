# -*- coding: utf-8 -*-
# Hardware initialization and main loop.


def run_main():
    global running
    global led, beep, switch_exit, state_exit
    global encoder_1, encoder_2, encoder_3
    global motor_1, motor_2, motor_3
    global lcd, imu, uart_obj, uart_obj_far, wireless
    global pit_capture, pit_calc
    global cycle_count, last_tag_ctrl_ms

    running = True

    # Ensure names exist for safe cleanup if init fails early.
    led = None
    beep = None
    lcd = None
    pit_capture = None
    pit_calc = None

    try:
        print('system init start')

        # Basic IO
        led = Pin('C4', Pin.OUT, pull=Pin.PULL_UP_47K, value=True)
        beep = Pin('D24', Pin.OUT, value=False)
        switch_exit = Pin('D9', Pin.IN, pull=Pin.PULL_UP_47K)
        state_exit = switch_exit.value()

        # Encoders
        encoder_1 = encoder('D15', 'D16')
        encoder_2 = encoder('D13', 'D14', True)
        encoder_3 = encoder('C2', 'C3', True)

        # Motors
        motor_1 = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C30_DIR_C31, 13000, duty=0, invert=False)
        motor_2 = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C28_DIR_C29, 13000, duty=0, invert=True)
        motor_3 = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_D4_DIR_D5, 13000, duty=0, invert=False)

        # LCD
        print('LCD init start')
        rst = Pin('B31', Pin.OUT, value=True)
        dc = Pin('B5', Pin.OUT, value=True)
        blk = Pin('C21', Pin.OUT, value=True)
        drv = LCD_Drv(SPI_INDEX=2, BAUDRATE=60000000, DC_PIN=dc, RST_PIN=rst, LCD_TYPE=LCD_Drv.LCD200_TYPE)
        lcd = LCD(drv)
        lcd.color(0xFFFF, 0x0000)
        lcd.mode(2)
        lcd.clear(0x0000)
        lcd.str24(10, 40, 'Hardware Init...', 0xFFFF)
        time.sleep_ms(500)

        # IMU
        imu = IMU660RX()
        imu.info()
        time.sleep_ms(500)

        # Prime filter buffer
        try:
            imu_data = imu.get()
            init_acc = (imu_data[1], -imu_data[0], -imu_data[2])
            init_gyro = (imu_data[4], -imu_data[3], -imu_data[5])
            for _ in range(FILTER_NUM):
                sliding_filter(init_acc, init_gyro)
        except Exception as e:
            print('IMU prime failed: %s' % e)

        calibrate_offset(imu)

        # Object UARTs
        uart_obj = UART(5)
        uart_obj.init(460800)
        print('UART5 init OK, baud=460800 (TOP cam)')
        uart_obj_far = None
        try:
            # LPUART8 (id=7), pins D22/D23 ->
            uart_obj_far = UART(7)
            uart_obj_far.init(460800)
            print('UART8 init OK, baud=460800 (BOTTOM cam, LPUART8 id=7 D22/D23)')
        except Exception as e:
            uart_obj_far = None
            print('UART8 init failed: %s' % e)

        # Wireless disabled in this build
        wireless = None

        # Logs
        init_log_file()
        append_log_line('BOOT', time.ticks_ms())

        # Timers
        print('timers init start')
        pit_capture = ticker(1)
        pit_capture.capture_list(imu, encoder_1, encoder_2, encoder_3)
        pit_capture.callback(pit_capture_cb)
        pit_capture.start(10)

        pit_calc = ticker(2)
        pit_calc.callback(pit_calc_cb)
        pit_calc.start(10)

        # LCD ready
        lcd.clear(0x0000)
        lcd.str24(10, 20, 'Init Complete', 0xFFFF)
        lcd.str16(10, 50, '3WD Car Ready!', 0x07E0)
        time.sleep_ms(1000)
        lcd.clear(0x0000)

        print('')

        while running:
            try:
                cycle_count += 1

                poll_object_uart()

                now = time.ticks_ms()
                if time.ticks_diff(now, last_tag_ctrl_ms) > 20:
                    last_tag_ctrl_ms = now

                    if nav_state == S_IDLE:
                        handle_idle_state(now)
                    elif nav_state == S_ALIGN_OBJ:
                        handle_align_state(now, beep)
                    else:
                        stop_move()

                if cycle_count % 10 == 0:
                    cycle_count = 0
                    ref_status = 'LOCKED' if yaw_ref_valid else 'UNLOCKED'
                    state_name = {
                        0: "IDLE",
                        1: "ALIGN",
                        2: "DONE",
                    }[nav_state]
                    print('[%s] | Ref=%s | X=%.1fcm | Y=%.1fcm | YawW=%.1f | Src=%s | Obj x=%d y=%d' % (
                        state_name, ref_status, pos_x, pos_y, yaw_world, target_source_label, target_x, target_y
                    ))
                    update_lcd_running_data()
                    periodic_log(now)

                current_exit = switch_exit.value()
                if current_exit != state_exit:
                    time.sleep_ms(50)
                    if switch_exit.value() != state_exit:
                        state_exit = current_exit
                        print('D9 edge detected, exiting')
                        if lcd:
                            lcd.clear(0x0000)
                            lcd.str24(10, 40, 'Program Exiting', 0xF800)
                        append_log_line('EXIT_KEY', time.ticks_ms())
                        time.sleep_ms(500)
                        running = False
                        break

                gc.collect()
                time.sleep_ms(1)

            except Exception as e:
                print('runtime error: %s' % e)
                append_log_line('LOOP_ERR', time.ticks_ms())
                running = False

    except Exception as e:
        print('runtime error: %s' % e)
        append_log_line('INIT_ERR', time.ticks_ms())
        running = False

    finally:
        print('shutdown start')
        try:
            if pit_capture:
                pit_capture.stop()
            if pit_calc:
                pit_calc.stop()
            stop()
            if led:
                led.value(True)
            if beep:
                beep.low()
            if lcd:
                lcd.clear(0x0000)
                lcd.str24(10, 40, 'Program Exited', 0xFFFF)
            append_log_line('POWER_OFF', time.ticks_ms())
        except Exception:
            pass
        close_log_file()

    print('program exited')






