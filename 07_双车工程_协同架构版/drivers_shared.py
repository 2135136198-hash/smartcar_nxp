# -*- coding: utf-8 -*-
# Shared drivers, states and concentrated config for dual-vehicle runtime.


def dbg_print(msg):
    if PRINT_ENABLE:
        print(msg)


# Runtime role
ROLE_MASTER = "master"
ROLE_SLAVE = "slave"
ROLE_NAME = ROLE_MASTER

# Team-level states
TEAM_WAIT_START = 0
TEAM_SEARCH = 1
TEAM_SINGLE_ALIGN = 2
TEAM_SINGLE_ORBIT = 3
TEAM_SINGLE_REALIGN = 4
TEAM_ANCHOR_RETREAT = 5
TEAM_ANCHOR_HOLD = 6
TEAM_WAIT_PARTNER = 7
TEAM_RENDEZVOUS = 8
TEAM_TOF_ALIGN = 9
TEAM_CAPTURE_PUSH = 10
TEAM_PUSH = 11
TEAM_ABORT = 12
TEAM_DONE = 13

team_state = TEAM_WAIT_START

# Reuse existing tune naming wherever possible. Only add true dual-specific config here.
TEAM_CFG = {
    "ROLE_NAME": ROLE_MASTER,
    "POSE_SYNC_MS": 120,
    "TEAM_UART_ID": 5,
    "TEAM_UART_BAUD": 460800,
    "TEAM_GAP_TARGET_CM": 30.0,
    "RETREAT_LEFT_CM": 12.0,
    "RETREAT_BACK_CM": 10.0,
    "CAPTURE_PUSH_VC": 10.0,
    "ALLOW_PARTNER_NEAR_CM": 60.0,
    "MASTER_AUTO_START_DELAY_MS": 800,
    "TEST_TASK": "anchor_broadcast",
    "USE_OPEN_LOOP_POSE": True,
}

# Shared pose
pos_x = 0.0
pos_y = 0.0
yaw_world = 0.0
yaw_ref = 0.0
yaw_ref_valid = False

# Shared target info
target_id = -1
target_x = 0
target_y = 0
target_weight = 0.0
target_usable = 0
last_rx_ms = 0

# Existing single-vehicle tune groups remain the base vocabulary.
TUNE_ALIGN = {
    "OBJ_SEEN_NEED": 4,
    "OBJ_ALIGNED_NEED": 4,
    "ALIGN_TARGET_Y": 140.0,
}

TUNE_ORBIT = {
    "ENABLE_ROTATE_90": True,
    "ROTATE_CCW": True,
    "ROTATE_ANGLE_DEG": 87.0,
    "ORBIT_TARGET_Y": 155.0,
}

TUNE_PUSH = {
    "PUSH_DIST_CM": 150.0,
    "PUSH_VC": 23.0,
    "PUSH_LOST_COAST_MS": 500,
}

TUNE_NAV = {
    "TARGET_Y_CM": 100.0,
    "TARGET_X_CM": 100.0,
    "SCAN_X_END_CM": 200.0,
    "NAV_VC": 23.0,
    "SCAN_VC": 16.0,
    "SEG_TIMEOUT_MS": 7000,
    "SCAN_TIMEOUT_MS": 8000,
}

# Anchor retreat runtime
anchor_ref_x = 0.0
anchor_ref_y = 0.0
anchor_ref_yaw = 0.0
anchor_target_x = 0.0
anchor_target_y = 0.0

# Team comm cache
peer_pos_x = 0.0
peer_pos_y = 0.0
peer_yaw = 0.0
peer_ready = False
peer_allow_near = False
peer_state = TEAM_WAIT_START
peer_last_rx_ms = 0

# ToF cache
tof_gap_cm = 999.0
tof_valid = False

# Device handles
led = None
beep = None
switch_exit = None
lcd = None
imu = None
wireless = None
uart_obj = None
team_uart = None

# Transport/runtime cache
running = False
team_rx_buf = ""
team_last_tx_ms = 0
team_last_rx_print_ms = 0
team_last_status_ms = 0
team_state_enter_ms = 0

# Open-loop motion cache for the current scaffold runtime.
cmd_vx_w = 0.0
cmd_vy_w = 0.0
cmd_z = 0.0
pose_last_update_ms = 0
