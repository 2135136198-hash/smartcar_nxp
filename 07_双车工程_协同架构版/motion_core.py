# -*- coding: utf-8 -*-
# Motion and pose interfaces kept intentionally small for clear ownership.


def set_move_by_vxvy_world(vx_w, vy_w, z_base=0.0):
    globals()["cmd_vx_w"] = vx_w
    globals()["cmd_vy_w"] = vy_w
    globals()["cmd_z"] = z_base


def stop_move():
    set_move_by_vxvy_world(0.0, 0.0, 0.0)


def pose_reset():
    global pos_x, pos_y, yaw_world, pose_last_update_ms
    pos_x = 0.0
    pos_y = 0.0
    yaw_world = 0.0
    pose_last_update_ms = 0


def pose_update_stub(now_ms):
    global pos_x, pos_y, yaw_world, pose_last_update_ms

    if not TEAM_CFG.get("USE_OPEN_LOOP_POSE", False):
        return

    if pose_last_update_ms == 0:
        pose_last_update_ms = now_ms
        return

    dt_ms = time.ticks_diff(now_ms, pose_last_update_ms)
    pose_last_update_ms = now_ms
    if dt_ms <= 0:
        return
    if dt_ms > 100:
        dt_ms = 100

    dt = dt_ms / 1000.0
    pos_x += cmd_vx_w * dt
    pos_y += cmd_vy_w * dt
    yaw_world += cmd_z * dt
