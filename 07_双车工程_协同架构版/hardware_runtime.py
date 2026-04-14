# -*- coding: utf-8 -*-


def run_main():
    global running, led, switch_exit
    global team_state, team_state_enter_ms

    running = True
    team_state = TEAM_WAIT_START
    team_state_enter_ms = 0

    led = Pin("C4", Pin.OUT, pull=Pin.PULL_UP_47K, value=True)
    switch_exit = Pin("D9", Pin.IN, pull=Pin.PULL_UP_47K)
    exit_state = switch_exit.value()

    pose_reset()
    init_team_transport()

    print("Dual runtime start. role=%s test=%s" % (TEAM_CFG["ROLE_NAME"], TEAM_CFG["TEST_TASK"]))

    while running:
        now_ms = time.ticks_ms()

        protocol_tick(now_ms)
        run_team_step(now_ms)
        pose_update_stub(now_ms)

        if time.ticks_diff(now_ms, team_last_status_ms) >= 300:
            globals()["team_last_status_ms"] = now_ms
            led.toggle()
            print(
                "Local state=%s pos=(%.1f, %.1f) yaw=%.1f"
                % (team_state_name(team_state), pos_x, pos_y, yaw_world)
            )

        current_exit = switch_exit.value()
        if current_exit != exit_state:
            time.sleep_ms(50)
            if switch_exit.value() != exit_state:
                running = False
                print("Exit requested by D9.")
                break

        gc.collect()
        time.sleep_ms(20)

    stop_move()
    print("Dual runtime stopped.")
