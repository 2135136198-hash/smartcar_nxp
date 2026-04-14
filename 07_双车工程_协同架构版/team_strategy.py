# -*- coding: utf-8 -*-
# High-level collaboration strategy. Keep dual-vehicle logic here instead of
# scattering it across legacy single-vehicle files.


def _set_team_state(new_state, now_ms):
    global team_state, team_state_enter_ms
    if team_state == new_state:
        return
    team_state = new_state
    team_state_enter_ms = now_ms
    print("Team state -> %s" % team_state_name(new_state))


def run_master_anchor_broadcast_test(now_ms):
    if team_state == TEAM_WAIT_START:
        if team_state_enter_ms == 0:
            globals()["team_state_enter_ms"] = now_ms
            print("Master test armed, waiting to start anchor retreat.")
            return
        if time.ticks_diff(now_ms, team_state_enter_ms) < TEAM_CFG["MASTER_AUTO_START_DELAY_MS"]:
            stop_move()
            return
        begin_anchor_retreat()
        return

    if team_state == TEAM_ANCHOR_RETREAT:
        handle_anchor_retreat(now_ms)
        return

    if team_state == TEAM_ANCHOR_HOLD:
        handle_anchor_hold(now_ms)
        _set_team_state(TEAM_WAIT_PARTNER, now_ms)
        return

    if team_state == TEAM_WAIT_PARTNER:
        handle_anchor_hold(now_ms)
        return


def run_master_step(now_ms):
    if TEAM_CFG.get("TEST_TASK", "") == "anchor_broadcast":
        run_master_anchor_broadcast_test(now_ms)
        return

    if team_state == TEAM_WAIT_START:
        run_single_vehicle_search(now_ms)
        return

    if team_state == TEAM_SEARCH:
        if object_valid_now(now_ms):
            run_single_vehicle_align(now_ms)
        return

    if team_state == TEAM_SINGLE_ALIGN:
        run_single_vehicle_orbit(now_ms)
        return

    if team_state == TEAM_SINGLE_ORBIT:
        run_single_vehicle_realign(now_ms)
        return

    if team_state == TEAM_SINGLE_REALIGN:
        begin_anchor_retreat()
        return

    if team_state == TEAM_ANCHOR_RETREAT:
        handle_anchor_retreat(now_ms)
        return

    if team_state == TEAM_ANCHOR_HOLD:
        handle_anchor_hold(now_ms)
        globals()["team_state"] = TEAM_WAIT_PARTNER
        return

    if team_state == TEAM_WAIT_PARTNER:
        handle_anchor_hold(now_ms)
        return


def run_slave_step(now_ms):
    if TEAM_CFG.get("TEST_TASK", "") == "anchor_broadcast":
        stop_move()
        return

    if team_state == TEAM_WAIT_START:
        stop_move()
        return

    if team_state == TEAM_RENDEZVOUS:
        stop_move()
        return

    if team_state == TEAM_TOF_ALIGN:
        stop_move()
        return

    if team_state == TEAM_CAPTURE_PUSH:
        set_move_by_vxvy_world(0.0, TEAM_CFG["CAPTURE_PUSH_VC"], 0.0)
        return

    if team_state == TEAM_PUSH:
        set_move_by_vxvy_world(0.0, TUNE_PUSH["PUSH_VC"], 0.0)
        return


def run_team_step(now_ms):
    if TEAM_CFG["ROLE_NAME"] == ROLE_MASTER:
        run_master_step(now_ms)
    else:
        run_slave_step(now_ms)
