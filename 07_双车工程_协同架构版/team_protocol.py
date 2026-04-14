# -*- coding: utf-8 -*-
# Compact pose/state sync protocol for dual-vehicle collaboration.


def team_state_name(state):
    return {
        TEAM_WAIT_START: "WAIT_START",
        TEAM_SEARCH: "SEARCH",
        TEAM_SINGLE_ALIGN: "SINGLE_ALIGN",
        TEAM_SINGLE_ORBIT: "SINGLE_ORBIT",
        TEAM_SINGLE_REALIGN: "SINGLE_REALIGN",
        TEAM_ANCHOR_RETREAT: "ANCHOR_RETREAT",
        TEAM_ANCHOR_HOLD: "ANCHOR_HOLD",
        TEAM_WAIT_PARTNER: "WAIT_PARTNER",
        TEAM_RENDEZVOUS: "RENDEZVOUS",
        TEAM_TOF_ALIGN: "TOF_ALIGN",
        TEAM_CAPTURE_PUSH: "CAPTURE_PUSH",
        TEAM_PUSH: "PUSH",
        TEAM_ABORT: "ABORT",
        TEAM_DONE: "DONE",
    }.get(state, "UNKNOWN")


def build_pose_packet(now_ms, ready=False, allow_near=False):
    return {
        "role": TEAM_CFG["ROLE_NAME"],
        "state": team_state,
        "x": pos_x,
        "y": pos_y,
        "yaw": yaw_world,
        "ready": 1 if ready else 0,
        "allow": 1 if allow_near else 0,
        "ts": now_ms,
    }


def apply_peer_packet(packet):
    global peer_pos_x, peer_pos_y, peer_yaw
    global peer_ready, peer_allow_near, peer_state, peer_last_rx_ms

    peer_pos_x = packet.get("x", peer_pos_x)
    peer_pos_y = packet.get("y", peer_pos_y)
    peer_yaw = packet.get("yaw", peer_yaw)
    peer_ready = bool(packet.get("ready", 0))
    peer_allow_near = bool(packet.get("allow", 0))
    peer_state = packet.get("state", peer_state)
    peer_last_rx_ms = packet.get("ts", peer_last_rx_ms)


def _protocol_uart_text(buf):
    if buf is None:
        return ""
    if isinstance(buf, str):
        return buf
    text = []
    for b in buf:
        text.append(chr(b))
    return "".join(text)


def init_team_transport():
    global team_uart, team_rx_buf, team_last_tx_ms

    team_uart = UART(TEAM_CFG["TEAM_UART_ID"])
    team_uart.init(TEAM_CFG["TEAM_UART_BAUD"])
    team_rx_buf = ""
    team_last_tx_ms = 0
    print(
        "Team UART ready: id=%d baud=%d role=%s"
        % (TEAM_CFG["TEAM_UART_ID"], TEAM_CFG["TEAM_UART_BAUD"], TEAM_CFG["ROLE_NAME"])
    )


def _serialize_pose_packet(packet):
    return "TEAM,%s,%d,%.2f,%.2f,%.2f,%d,%d,%d\n" % (
        packet["role"],
        packet["state"],
        packet["x"],
        packet["y"],
        packet["yaw"],
        packet["ready"],
        packet["allow"],
        packet["ts"],
    )


def _parse_pose_packet(line):
    parts = line.strip().split(",")
    if len(parts) != 9 or parts[0] != "TEAM":
        return None

    try:
        return {
            "role": parts[1],
            "state": int(parts[2]),
            "x": float(parts[3]),
            "y": float(parts[4]),
            "yaw": float(parts[5]),
            "ready": int(parts[6]),
            "allow": int(parts[7]),
            "ts": int(parts[8]),
        }
    except Exception:
        return None


def _allow_partner_near_now():
    return team_state in (TEAM_ANCHOR_HOLD, TEAM_WAIT_PARTNER)


def _ready_now():
    return team_state in (TEAM_ANCHOR_HOLD, TEAM_WAIT_PARTNER)


def send_pose_packet(now_ms):
    global team_last_tx_ms

    if team_uart is None:
        return

    packet = build_pose_packet(now_ms, ready=_ready_now(), allow_near=_allow_partner_near_now())
    team_uart.write(_serialize_pose_packet(packet))
    team_last_tx_ms = now_ms


def _print_peer_packet(packet):
    print(
        "RX role=%s state=%s x=%.1f y=%.1f yaw=%.1f ready=%d allow=%d ts=%d"
        % (
            packet["role"],
            team_state_name(packet["state"]),
            packet["x"],
            packet["y"],
            packet["yaw"],
            packet["ready"],
            packet["allow"],
            packet["ts"],
        )
    )


def poll_team_packets(now_ms):
    global team_rx_buf

    if team_uart is None:
        return

    n = team_uart.any()
    if not n:
        return

    team_rx_buf += _protocol_uart_text(team_uart.read(n))
    while True:
        newline_index = team_rx_buf.find("\n")
        if newline_index < 0:
            break
        line = team_rx_buf[:newline_index]
        team_rx_buf = team_rx_buf[newline_index + 1:]
        packet = _parse_pose_packet(line)
        if packet is None:
            continue
        apply_peer_packet(packet)
        if TEAM_CFG["ROLE_NAME"] == ROLE_SLAVE:
            _print_peer_packet(packet)


def protocol_tick(now_ms):
    poll_team_packets(now_ms)

    if TEAM_CFG["ROLE_NAME"] != ROLE_MASTER:
        return

    if not _allow_partner_near_now():
        return

    if time.ticks_diff(now_ms, team_last_tx_ms) < TEAM_CFG["POSE_SYNC_MS"]:
        return

    send_pose_packet(now_ms)
