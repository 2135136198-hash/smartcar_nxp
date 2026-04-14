# -*- coding: utf-8 -*-
# Team pose/state sync over the user's BLE UART module.


def team_role_name():
    return "MASTER" if TEAM_ROLE == ROLE_MASTER else "SLAVE"


def _team_nav_state_name(state):
    return {
        S_IDLE: "IDLE",
        S_ALIGN_OBJ: "ALIGN",
        S_DONE: "DONE",
        S_ORBIT_90: "ORBIT",
        S_REALIGN: "REALIGN",
        S_PUSH: "PUSH",
        S_NAV_TO_SCAN: "NAV",
        S_ANCHOR_RETREAT: "ANCHOR",
        S_WAIT_PARTNER: "WAIT_PARTNER",
    }.get(state, "UNKNOWN")


def _team_uart_decode(buf):
    if buf is None:
        return ""
    if isinstance(buf, str):
        return buf
    try:
        return buf.decode("utf-8")
    except Exception:
        text = []
        for b in buf:
            text.append(chr(b))
        return "".join(text)


def team_open_transport():
    global team_uart, team_rx_cache, team_last_tx_ms

    if team_uart is not None:
        return

    team_uart = UART(TEAM_UART_ID)
    team_uart.init(TEAM_UART_BAUD, bits=8, parity=None, stop=1)
    team_rx_cache = ""
    team_last_tx_ms = 0
    print(
        "Team BLE ready: role=%s uart=%d baud=%d"
        % (team_role_name(), TEAM_UART_ID, TEAM_UART_BAUD)
    )


def team_close_transport():
    global team_uart, team_rx_cache
    team_uart = None
    team_rx_cache = ""


def _team_build_packet(now_ms):
    return "TEAM,%s,%s,%.2f,%.2f,%.2f,%d,%d,%d\n" % (
        TEAM_ROLE,
        _team_nav_state_name(nav_state),
        pos_x,
        pos_y,
        yaw_world,
        1 if team_ready else 0,
        1 if team_allow_near else 0,
        now_ms,
    )


def _team_parse_packet(line):
    parts = line.strip().split(",")
    if len(parts) != 8 or parts[0] != "TEAM":
        return None
    try:
        return {
            "role": parts[1],
            "state_text": parts[2],
            "x": float(parts[3]),
            "y": float(parts[4]),
            "yaw": float(parts[5]),
            "ready": int(parts[6]),
            "allow": int(parts[7]),
            "ts": 0,
        }
    except Exception:
        return None


def _team_parse_packet_v2(line):
    parts = line.strip().split(",")
    if len(parts) != 9 or parts[0] != "TEAM":
        return None
    try:
        return {
            "role": parts[1],
            "state_text": parts[2],
            "x": float(parts[3]),
            "y": float(parts[4]),
            "yaw": float(parts[5]),
            "ready": int(parts[6]),
            "allow": int(parts[7]),
            "ts": int(parts[8]),
        }
    except Exception:
        return None


def _team_apply_peer_packet(packet, now_ms):
    global peer_role, peer_state_text, peer_pos_x, peer_pos_y, peer_yaw
    global peer_ready, peer_allow_near, peer_last_rx_ms

    peer_role = packet["role"]
    peer_state_text = packet["state_text"]
    peer_pos_x = packet["x"]
    peer_pos_y = packet["y"]
    peer_yaw = packet["yaw"]
    peer_ready = bool(packet["ready"])
    peer_allow_near = bool(packet["allow"])
    peer_last_rx_ms = packet["ts"] if packet["ts"] else now_ms


def _team_print_peer_packet(packet):
    print(
        "RX role=%s state=%s x=%.1f y=%.1f yaw=%.1f ready=%d allow=%d ts=%d"
        % (
            packet["role"],
            packet["state_text"],
            packet["x"],
            packet["y"],
            packet["yaw"],
            packet["ready"],
            packet["allow"],
            packet["ts"],
        )
    )


def team_poll(now_ms):
    global team_rx_cache

    if team_uart is None:
        return

    size = team_uart.any()
    if not size:
        return

    data = team_uart.read(size)
    if not data:
        return

    team_rx_cache += _team_uart_decode(data)
    while True:
        idx = team_rx_cache.find("\n")
        if idx < 0:
            break
        raw_line = team_rx_cache[:idx].strip()
        team_rx_cache = team_rx_cache[idx + 1:]
        if not raw_line:
            continue
        packet = _team_parse_packet_v2(raw_line)
        if packet is None:
            packet = _team_parse_packet(raw_line)
        if packet is None:
            continue
        append_team_log("RX", raw_line, now_ms)
        _team_apply_peer_packet(packet, now_ms)
        if TEAM_ROLE == ROLE_SLAVE:
            _team_print_peer_packet(packet)


def team_should_broadcast():
    return TEAM_ROLE == ROLE_MASTER and team_allow_near


def team_should_slave_heartbeat(now_ms):
    return (
        TEAM_ROLE == ROLE_SLAVE and
        time.ticks_diff(now_ms, team_last_slave_heartbeat_ms) >= TEAM_SLAVE_HEARTBEAT_MS
    )


def team_send(now_ms, force=False):
    global team_last_tx_ms

    if team_uart is None:
        return
    if (not force) and time.ticks_diff(now_ms, team_last_tx_ms) < TEAM_SYNC_INTERVAL_MS:
        return

    packet_text = _team_build_packet(now_ms)
    team_uart.write(packet_text)
    team_last_tx_ms = now_ms
    append_team_log("TX", packet_text.strip(), now_ms)
    print("TX %s" % packet_text.strip())


def team_tick(now_ms):
    team_poll(now_ms)
    if TEAM_ROLE == ROLE_SLAVE:
        if (not peer_last_rx_ms) and time.ticks_diff(now_ms, team_last_rx_status_ms) >= 3000:
            globals()["team_last_rx_status_ms"] = now_ms
            print("Slave waiting: no packet yet")
        if team_should_slave_heartbeat(now_ms):
            globals()["team_last_slave_heartbeat_ms"] = now_ms
            team_send(now_ms, force=True)
    if team_should_broadcast():
        team_send(now_ms)
