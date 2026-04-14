# -*- coding: utf-8 -*-
# Dual-vehicle flow additions kept separate so the core single-vehicle
# algorithm file stays small enough for offline deployment.


def enter_anchor_retreat_state(now_ms):
    global nav_state, current_step, team_ready, team_allow_near
    global anchor_ref_x, anchor_ref_y, anchor_ref_yaw
    global anchor_target_x, anchor_target_y, anchor_start_ms

    anchor_ref_x = pos_x
    anchor_ref_y = pos_y
    anchor_ref_yaw = yaw_world
    anchor_start_ms = now_ms

    left_cm = TEAM_RETREAT["LEFT_CM"]
    back_cm = TEAM_RETREAT["BACK_CM"]
    yaw_rad = math.radians(anchor_ref_yaw)

    dx_world = (-left_cm * math.cos(yaw_rad)) + (back_cm * math.sin(yaw_rad))
    dy_world = (-left_cm * math.sin(yaw_rad)) - (back_cm * math.cos(yaw_rad))

    anchor_target_x = anchor_ref_x + dx_world
    anchor_target_y = anchor_ref_y + dy_world
    team_ready = False
    team_allow_near = False
    nav_state = S_ANCHOR_RETREAT
    current_step = "ANCHOR_RETREAT"
    append_log_line("ENTER_ANCHOR", now_ms)
    print(
        ">> Enter S_ANCHOR_RETREAT ref=(%.1f, %.1f, %.1f) target=(%.1f, %.1f)"
        % (anchor_ref_x, anchor_ref_y, anchor_ref_yaw, anchor_target_x, anchor_target_y)
    )


def handle_anchor_retreat_state(now_ms):
    global nav_state, current_step, team_ready, team_allow_near

    dx = anchor_target_x - pos_x
    dy = anchor_target_y - pos_y
    dist = math.sqrt(dx * dx + dy * dy)
    elapsed_ms = time.ticks_diff(now_ms, anchor_start_ms)

    if dist <= TEAM_RETREAT["ARRIVE_TOL_CM"] or elapsed_ms >= TEAM_RETREAT["TIMEOUT_MS"]:
        stop_move()
        team_ready = True
        team_allow_near = True
        nav_state = S_WAIT_PARTNER
        current_step = "WAIT_PARTNER"
        append_log_line("WAIT_PARTNER", now_ms)
        if dist <= TEAM_RETREAT["ARRIVE_TOL_CM"]:
            print(">> Anchor reached, waiting partner.")
        else:
            print(">> Anchor timeout fallback, waiting partner.")
        team_send(now_ms, force=True)
        return

    if dist > 0.001:
        scale = TEAM_RETREAT["VMAX"] / dist
        vx = dx * scale
        vy = dy * scale
    else:
        vx = 0.0
        vy = 0.0
    set_move_by_vxvy_world(vx, vy, 0.0)
    current_step = "ANCHOR_RETREAT"


def handle_wait_partner_state(now_ms):
    stop_move()
    current_step = "WAIT_PARTNER"
    team_send(now_ms)
