# -*- coding: utf-8 -*-
# Reusable single-vehicle abilities for the future dual-vehicle runtime.


def run_single_vehicle_search(now_ms):
    globals()["team_state"] = TEAM_SEARCH


def run_single_vehicle_align(now_ms):
    globals()["team_state"] = TEAM_SINGLE_ALIGN


def run_single_vehicle_orbit(now_ms):
    globals()["team_state"] = TEAM_SINGLE_ORBIT


def run_single_vehicle_realign(now_ms):
    globals()["team_state"] = TEAM_SINGLE_REALIGN


def begin_anchor_retreat():
    global anchor_ref_x, anchor_ref_y, anchor_ref_yaw
    global anchor_target_x, anchor_target_y, team_state

    anchor_ref_x = pos_x
    anchor_ref_y = pos_y
    anchor_ref_yaw = yaw_world

    left_cm = TEAM_CFG["RETREAT_LEFT_CM"]
    back_cm = TEAM_CFG["RETREAT_BACK_CM"]
    yaw_rad = math.radians(anchor_ref_yaw)

    dx_world = (-left_cm * math.cos(yaw_rad)) + (back_cm * math.sin(yaw_rad))
    dy_world = (-left_cm * math.sin(yaw_rad)) - (back_cm * math.cos(yaw_rad))

    anchor_target_x = anchor_ref_x + dx_world
    anchor_target_y = anchor_ref_y + dy_world
    team_state = TEAM_ANCHOR_RETREAT
    globals()["team_state_enter_ms"] = time.ticks_ms()
    print(
        "Anchor retreat start: ref=(%.1f, %.1f, %.1f) target=(%.1f, %.1f)"
        % (anchor_ref_x, anchor_ref_y, anchor_ref_yaw, anchor_target_x, anchor_target_y)
    )


def handle_anchor_retreat(now_ms):
    global team_state

    dx = anchor_target_x - pos_x
    dy = anchor_target_y - pos_y
    dist = math.sqrt(dx * dx + dy * dy)

    if dist <= 2.0:
        stop_move()
        team_state = TEAM_ANCHOR_HOLD
        globals()["team_state_enter_ms"] = now_ms
        print("Anchor retreat reached target, entering hold.")
        return

    vx = max(-12.0, min(12.0, dx * 0.4))
    vy = max(-12.0, min(12.0, dy * 0.4))
    set_move_by_vxvy_world(vx, vy, 0.0)


def handle_anchor_hold(now_ms):
    stop_move()
