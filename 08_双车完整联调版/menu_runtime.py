# -*- coding: utf-8 -*-
# Non-blocking ASCII tune menu with optional wireless tuning for nav_new.

MENU_PROFILE_FILE = "/flash/tune_profile.txt"
MENU_DEBOUNCE_MS = 140
MENU_LINE_H = 16
MENU_TEXT_MAX = 24
MENU_VISIBLE_ROWS = 9
MENU_SHOW_ON_STARTUP = True
MENU_BANK_SIZE = 8
MENU_WIRELESS_SYNC_INTERVAL_MS = 180
MENU_WIRELESS_CHANNELS = 8

MENU_VISIBLE = MENU_SHOW_ON_STARTUP
MENU_STATE = "root"
MENU_CURSOR = 0
MENU_SCROLL = 0
MENU_PAGE_INDEX = 0
MENU_BANK_INDEX = 0
MENU_DIRTY = True
MENU_NOTICE = ""
MENU_NOTICE_UNTIL = 0
MENU_LAST_DRAW_MS = 0
MENU_LCD = None
MENU_KEYS = None
MENU_LAST_STATE = {}
MENU_LAST_EVENT_MS = {}
TUNE_DEFAULTS = {}
TUNE_WHEEL_SPEED_SCALE_X = 1.209
TUNE_WHEEL_SPEED_SCALE_Y = 1.172
MENU_RUN_REQUEST = False
MENU_EXIT_REQUEST = False
MENU_WIRELESS_ENABLED = False
MENU_WIRELESS_SYNC_PENDING = True
MENU_WIRELESS_LAST_SYNC_MS = 0


def _menu_global_param(label, name, min_value, max_value, step, value_type="float", on_change=None):
    return {
        "label": label,
        "kind": "global",
        "name": name,
        "min": min_value,
        "max": max_value,
        "step": step,
        "type": value_type,
        "on_change": on_change,
    }


def _menu_dict_param(label, container, key, min_value, max_value, step, value_type="float", on_change=None):
    return {
        "label": label,
        "kind": "dict",
        "container": container,
        "key": key,
        "min": min_value,
        "max": max_value,
        "step": step,
        "type": value_type,
        "on_change": on_change,
    }


TUNE_PAGES = [
    {
        "name": "NAV",
        "entries": [
            _menu_global_param("ODO_X", "TUNE_WHEEL_SPEED_SCALE_X", 0.800, 1.500, 0.005),
            _menu_global_param("ODO_Y", "TUNE_WHEEL_SPEED_SCALE_Y", 0.800, 1.500, 0.005),
            _menu_dict_param("NAV_Y", "TUNE_NAV", "TARGET_Y_CM", 60, 180, 1, "int"),
            _menu_dict_param("NAV_X", "TUNE_NAV", "TARGET_X_CM", 60, 180, 1, "int"),
            _menu_dict_param("SCAN_END", "TUNE_NAV", "SCAN_X_END_CM", 120, 260, 1, "int"),
            _menu_dict_param("NAV_VC", "TUNE_NAV", "NAV_VC", 5, 40, 1, "int", "move"),
            _menu_dict_param("SCAN_VC", "TUNE_NAV", "SCAN_VC", 5, 30, 1, "int", "move"),
            _menu_dict_param("SEG_TO", "TUNE_NAV", "SEG_TIMEOUT_MS", 2000, 15000, 100, "int"),
            _menu_dict_param("SCAN_TO", "TUNE_NAV", "SCAN_TIMEOUT_MS", 2000, 15000, 100, "int"),
        ],
    },
    {
        "name": "ALIGN",
        "entries": [
            _menu_global_param("TARGET_X", "TARGET_X", 80, 240, 1, "int"),
            _menu_dict_param("ALIGN_Y", "TUNE_ALIGN", "ALIGN_TARGET_Y", 80, 220, 1, "int"),
            _menu_global_param("ALPHA_X", "OBJ_ALPHA_X", 0.05, 0.60, 0.01),
            _menu_global_param("ALPHA_Y", "OBJ_ALPHA_Y", 0.05, 0.60, 0.01),
            _menu_global_param("DB_X", "OBJ_DB_X", 0, 40, 1, "int"),
            _menu_global_param("DB_Y", "OBJ_DB_Y", 0, 40, 1, "int"),
            _menu_global_param("KX", "Kx", 0.02, 0.60, 0.01, "float", "move"),
            _menu_global_param("KY", "Ky", 0.02, 0.60, 0.01, "float", "move"),
            _menu_global_param("MIN_VX", "MIN_VX_CMD", 0, 30, 1, "int", "move"),
            _menu_global_param("MIN_VY", "MIN_VY_CMD", 0, 30, 1, "int", "move"),
            _menu_global_param("OBJ_TO", "OBJ_TIMEOUT_MS", 100, 1200, 10, "int"),
            _menu_global_param("OBJ_W", "OBJ_W_MIN", 0.00, 0.50, 0.01),
            _menu_dict_param("SEEN_N", "TUNE_ALIGN", "OBJ_SEEN_NEED", 1, 10, 1, "int"),
            _menu_dict_param("LOCK_N", "TUNE_ALIGN", "OBJ_ALIGNED_NEED", 1, 10, 1, "int"),
            _menu_global_param("SMOOTH", "SPEED_SMOOTH_ALPHA", 0.05, 0.80, 0.01, "float", "move"),
        ],
    },
    {
        "name": "ORBIT",
        "entries": [
            _menu_dict_param("EN_ROT", "TUNE_ORBIT", "ENABLE_ROTATE_90", 0, 1, 1, "bool"),
            _menu_dict_param("CCW", "TUNE_ORBIT", "ROTATE_CCW", 0, 1, 1, "bool"),
            _menu_dict_param("ROT_DEG", "TUNE_ORBIT", "ROTATE_ANGLE_DEG", 45, 120, 0.5),
            _menu_dict_param("ORB_Y", "TUNE_ORBIT", "ORBIT_TARGET_Y", 100, 220, 1, "int"),
            _menu_dict_param("Z_BASE", "TUNE_ORBIT", "ROTATE_Z_BASE", 0.8, 10.0, 0.1, "float", "move"),
            _menu_dict_param("Z_MIN", "TUNE_ORBIT", "ROTATE_Z_MIN", 0.2, 5.0, 0.1, "float", "move"),
            _menu_dict_param("SOFT_DEG", "TUNE_ORBIT", "ORBIT_IMU_STOP_DEG", 40, 120, 0.5),
            _menu_dict_param("HARD_DEG", "TUNE_ORBIT", "ORBIT_IMU_HARD_STOP_DEG", 45, 130, 0.5),
            _menu_dict_param("VXY_MAX", "TUNE_ORBIT", "ROTATE_ORBIT_VXY_MAX", 2, 25, 0.5),
            _menu_dict_param("KX_TOT", "TUNE_ORBIT", "ROTATE_ORBIT_KX_TOTAL", 0.00, 1.20, 0.01),
            _menu_dict_param("KY_ORB", "TUNE_ORBIT", "ROTATE_ORBIT_KY", 0.00, 1.20, 0.01),
            _menu_dict_param("KZ_ORB", "TUNE_ORBIT", "ROTATE_ORBIT_KZ", 0.00, 0.50, 0.01),
            _menu_dict_param("VT_GAIN", "TUNE_ORBIT", "ORBIT_VT_GAIN", 0.00, 0.50, 0.01),
            _menu_dict_param("ERR_SLOW", "TUNE_ORBIT", "ROTATE_ORBIT_ERR_SLOW", 5, 100, 1, "int"),
            _menu_dict_param("TRACK_DB", "TUNE_ORBIT", "ROTATE_TRACK_DB_X", 0, 40, 1, "int"),
            _menu_dict_param("ENTRY_X", "TUNE_ORBIT", "ORBIT_ENTRY_X_TOL", 0, 40, 1, "int"),
            _menu_dict_param("SRCH_Z", "TUNE_SEARCH", "ORBIT_SEARCH_Z", 0.0, 6.0, 0.1),
            _menu_dict_param("SRCH_VY", "TUNE_SEARCH", "ORBIT_SEARCH_VY", -10.0, 0.0, 0.1),
            _menu_dict_param("Z_ONLY", "TUNE_SEARCH", "ORBIT_SEARCH_Z_ONLY_MS", 0, 3000, 50, "int"),
            _menu_dict_param("LOST_ABT", "TUNE_SEARCH", "ORBIT_LOST_ABORT_MS", 100, 5000, 50, "int"),
        ],
    },
    {
        "name": "PUSH",
        "entries": [
            _menu_dict_param("PUSH_D", "TUNE_PUSH", "PUSH_DIST_CM", 20, 250, 1, "int"),
            _menu_dict_param("PUSH_V", "TUNE_PUSH", "PUSH_VC", 5, 40, 1, "int", "move"),
            _menu_dict_param("COAST", "TUNE_PUSH", "PUSH_LOST_COAST_MS", 0, 3000, 50, "int"),
            _menu_global_param("MAX_VC", "MAX_VC", 10, 80, 1, "int", "move"),
        ],
    },
    {
        "name": "CTRL",
        "entries": [
            _menu_global_param("DIR_KP", "place_kp", 0.00, 1.00, 0.01, "float", "move"),
            _menu_global_param("DIR_KD", "place_gyro_kd", 0.00, 0.50, 0.01, "float", "move"),
            _menu_global_param("DIR_MAX", "DIR_OUT_MAX", 1.0, 15.0, 0.5, "float", "move"),
            _menu_global_param("Q_YAW", "Q_yaw", 0.0001, 0.0500, 0.0005, "float", "yaw"),
            _menu_global_param("Q_BIAS", "Q_bias", 0.0001, 0.1000, 0.0005, "float", "yaw"),
            _menu_global_param("R_STAT", "R_static", 0.0001, 0.1000, 0.0005, "float", "yaw"),
            _menu_global_param("FF_1", "PWM_FF_GAIN_1", 100, 500, 5, "int", "motor"),
            _menu_global_param("FF_2", "PWM_FF_GAIN_2", 100, 500, 5, "int", "motor"),
            _menu_global_param("FF_3", "PWM_FF_GAIN_3", 100, 500, 5, "int", "motor"),
            _menu_global_param("KP1", "Kp1", 0.0, 60.0, 0.5, "float", "motor"),
            _menu_global_param("KI1", "Ki1", 0.0, 2.0, 0.01, "float", "motor"),
            _menu_global_param("KP2", "Kp2", 0.0, 60.0, 0.5, "float", "motor"),
            _menu_global_param("KI2", "Ki2", 0.0, 2.0, 0.01, "float", "motor"),
            _menu_global_param("KP3", "Kp3", 0.0, 60.0, 0.5, "float", "motor"),
            _menu_global_param("KI3", "Ki3", 0.0, 2.0, 0.01, "float", "motor"),
        ],
    },
]


def _menu_entry_id(entry):
    if entry["kind"] == "global":
        return "G:" + entry["name"]
    return "D:%s:%s" % (entry["container"], entry["key"])


def _menu_fit(text):
    if len(text) > MENU_TEXT_MAX:
        return text[:MENU_TEXT_MAX]
    return text + (" " * (MENU_TEXT_MAX - len(text)))


def _menu_notice(text, keep_ms=1200):
    global MENU_NOTICE, MENU_NOTICE_UNTIL, MENU_DIRTY
    MENU_NOTICE = text
    MENU_NOTICE_UNTIL = time.ticks_add(time.ticks_ms(), keep_ms)
    MENU_DIRTY = True


def _menu_request_wireless_sync():
    global MENU_WIRELESS_SYNC_PENDING
    MENU_WIRELESS_SYNC_PENDING = True


def _menu_get_value(entry):
    if entry["kind"] == "global":
        return globals()[entry["name"]]
    return globals()[entry["container"]][entry["key"]]


def _menu_set_value(entry, value):
    if entry["kind"] == "global":
        globals()[entry["name"]] = value
    else:
        globals()[entry["container"]][entry["key"]] = value


def _menu_format_value(entry, value):
    if entry["type"] == "bool":
        return "ON" if value else "OFF"
    if entry["type"] == "int":
        return "%d" % int(value)
    if abs(value) >= 100:
        return "%.1f" % value
    if abs(value) >= 10:
        return "%.2f" % value
    return "%.3f" % value


def _menu_wireless_value_text(entry, value):
    if entry["type"] == "bool":
        return "1" if value else "0"
    if entry["type"] == "int":
        return "%d" % int(value)
    # Preserve small-step parameters such as 0.0005 so the host does not lose
    # precision when rebuilding channel metadata.
    text = "%.6f" % float(value)
    text = text.rstrip("0").rstrip(".")
    if text == "-0":
        return "0"
    return text if text else "0"


def _menu_draw_line(row, text, color):
    if MENU_LCD:
        MENU_LCD.str16(0, row * MENU_LINE_H, _menu_fit(text), color)


def _menu_root_items():
    wireless_label = "WIRELESS ON" if MENU_WIRELESS_ENABLED else "WIRELESS OFF"
    return ["RUN TASK", "PAGES", "SAVE", "LOAD", "DEFAULT", wireless_label, "EXIT"]


def _menu_page_entries(page_index=None):
    if page_index is None:
        page_index = MENU_PAGE_INDEX
    return TUNE_PAGES[page_index]["entries"]


def _menu_bank_count(page_index=None):
    entry_count = len(_menu_page_entries(page_index))
    bank_count = (entry_count + MENU_BANK_SIZE - 1) // MENU_BANK_SIZE
    return bank_count if bank_count > 0 else 1


def _menu_bank_entries(page_index=None, bank_index=None):
    if page_index is None:
        page_index = MENU_PAGE_INDEX
    if bank_index is None:
        bank_index = MENU_BANK_INDEX
    entries = _menu_page_entries(page_index)
    start = bank_index * MENU_BANK_SIZE
    end = start + MENU_BANK_SIZE
    return entries[start:end]


def _menu_get_items():
    if MENU_STATE == "root":
        return _menu_root_items()
    if MENU_STATE == "page_list":
        items = ["<BACK>"]
        for page in TUNE_PAGES:
            items.append(page["name"])
        return items
    items = ["<BACK>"]
    for entry in _menu_bank_entries():
        items.append(entry)
    return items


def _menu_reset_move_state():
    global last_Vc, last_theta
    last_Vc = 0.0
    last_theta = 90.0
    stop_move()


def _menu_reset_motor_state():
    global integral_1, integral_2, integral_3
    global out_1, out_2, out_3
    integral_1 = 0.0
    integral_2 = 0.0
    integral_3 = 0.0
    out_1 = 0.0
    out_2 = 0.0
    out_3 = 0.0
    _menu_reset_move_state()


def _menu_reset_yaw_state():
    global exInt, eyInt, ezInt
    global kf_bias, P00, P01, P10, P11, yaw_err_filt
    exInt = 0.0
    eyInt = 0.0
    ezInt = 0.0
    kf_bias = 0.0
    P00, P01, P10, P11 = 1.0, 0.0, 0.0, 0.1
    yaw_err_filt = 0.0


def _menu_after_change(entry):
    hook = entry.get("on_change", None)
    if entry["kind"] == "global" and entry["name"] == "DIR_OUT_MAX":
        globals()["DIR_OUT_MIN"] = -float(globals()["DIR_OUT_MAX"])
    if hook == "move":
        _menu_reset_move_state()
    elif hook == "motor":
        _menu_reset_motor_state()
    elif hook == "yaw":
        _menu_reset_yaw_state()


def _menu_normalize_value(entry, value):
    if entry["type"] == "bool":
        value = 1 if float(value) >= 0.5 else 0
    elif entry["type"] == "int":
        value = int(round(float(value)))
    else:
        value = float(value)

    if value < entry["min"]:
        value = entry["min"]
    if value > entry["max"]:
        value = entry["max"]

    if entry["type"] == "bool":
        return 1 if value else 0
    if entry["type"] == "int":
        return int(value)
    return float(value)


def _menu_apply_value(entry, value, notice_prefix=None):
    old_value = _menu_get_value(entry)
    new_value = _menu_normalize_value(entry, value)
    if new_value == old_value:
        return False

    _menu_set_value(entry, new_value)
    _menu_after_change(entry)
    _menu_request_wireless_sync()

    label = entry["label"] + "=" + _menu_format_value(entry, new_value)
    if notice_prefix:
        label = notice_prefix + " " + label
    _menu_notice(label, 800)
    return True


def _menu_apply_delta(entry, direction):
    old_value = _menu_get_value(entry)
    if entry["type"] == "bool":
        target_value = 0 if old_value else 1
    else:
        target_value = old_value + direction * entry["step"]
    _menu_apply_value(entry, target_value)


def _menu_take_defaults_snapshot():
    for page in TUNE_PAGES:
        for entry in page["entries"]:
            TUNE_DEFAULTS[_menu_entry_id(entry)] = _menu_get_value(entry)


def _menu_save_profile():
    try:
        f = io.open(MENU_PROFILE_FILE, "w+")
        for page in TUNE_PAGES:
            for entry in page["entries"]:
                f.write("%s=%s\n" % (_menu_entry_id(entry), _menu_get_value(entry)))
        f.flush()
        f.close()
        _menu_notice("PROFILE SAVED")
        print("Tune profile saved.")
    except Exception as e:
        _menu_notice("SAVE FAIL")
        print("Tune profile save failed: %s" % e)


def _menu_load_profile():
    try:
        f = io.open(MENU_PROFILE_FILE, "r")
    except Exception:
        _menu_notice("NO PROFILE")
        print("Tune profile not found.")
        return

    loaded = {}
    try:
        for raw_line in f:
            line = raw_line.strip()
            if (not line) or ("=" not in line):
                continue
            key, raw_value = line.split("=", 1)
            loaded[key] = raw_value
    finally:
        f.close()

    for page in TUNE_PAGES:
        for entry in page["entries"]:
            entry_id = _menu_entry_id(entry)
            if entry_id not in loaded:
                continue
            _menu_apply_value(entry, loaded[entry_id], notice_prefix=None)

    _menu_notice("PROFILE LOADED")
    _menu_request_wireless_sync()
    print("Tune profile loaded.")


def _menu_restore_defaults():
    for page in TUNE_PAGES:
        for entry in page["entries"]:
            entry_id = _menu_entry_id(entry)
            if entry_id not in TUNE_DEFAULTS:
                continue
            _menu_apply_value(entry, TUNE_DEFAULTS[entry_id], notice_prefix=None)
    _menu_notice("DEFAULTS LOADED")
    _menu_request_wireless_sync()
    print("Tune defaults restored.")


def _menu_wireless_device():
    return globals().get("wireless", None)


def _menu_wireless_available():
    return _menu_wireless_device() is not None


def _menu_wireless_allowed():
    return (
        MENU_WIRELESS_ENABLED
        and MENU_VISIBLE
        and (not globals().get("TASK_ACTIVE", False))
        and _menu_wireless_available()
    )


def _menu_wireless_disable(notice_text=None):
    global MENU_WIRELESS_ENABLED
    MENU_WIRELESS_ENABLED = False
    if notice_text:
        _menu_notice(notice_text)


def _menu_send_oscilloscope_values(wireless_obj, entries):
    values = [0.0] * MENU_WIRELESS_CHANNELS
    for index, entry in enumerate(entries):
        values[index] = float(_menu_normalize_value(entry, _menu_get_value(entry)))
    try:
        wireless_obj.send_oscilloscope(
            values[0], values[1], values[2], values[3],
            values[4], values[5], values[6], values[7]
        )
    except Exception:
        pass


def _menu_sync_wireless(now_ms=None, force=False):
    global MENU_WIRELESS_LAST_SYNC_MS, MENU_WIRELESS_SYNC_PENDING

    if not _menu_wireless_allowed():
        return

    if now_ms is None:
        now_ms = time.ticks_ms()

    if (not force) and (not MENU_WIRELESS_SYNC_PENDING):
        return

    if (not force) and time.ticks_diff(now_ms, MENU_WIRELESS_LAST_SYNC_MS) < MENU_WIRELESS_SYNC_INTERVAL_MS:
        return

    wireless_obj = _menu_wireless_device()
    if wireless_obj is None:
        return

    try:
        if MENU_STATE == "param_list":
            page_name = TUNE_PAGES[MENU_PAGE_INDEX]["name"]
            bank_no = MENU_BANK_INDEX + 1
            bank_total = _menu_bank_count()
            entries = _menu_bank_entries()
            wireless_obj.send_str("CTX,%s,%d,%d\n" % (page_name, bank_no, bank_total))
            for channel in range(MENU_WIRELESS_CHANNELS):
                if channel < len(entries):
                    entry = entries[channel]
                    wireless_obj.send_str(
                        "CH,%d,%s,%s,%s,%s,%s,%s\n" % (
                            channel + 1,
                            entry["label"],
                            _menu_wireless_value_text(entry, _menu_get_value(entry)),
                            _menu_wireless_value_text(entry, entry["min"]),
                            _menu_wireless_value_text(entry, entry["max"]),
                            _menu_wireless_value_text(entry, entry["step"]),
                            entry["type"],
                        )
                    )
                else:
                    wireless_obj.send_str("CH,%d,NA,0,0,0,0,na\n" % (channel + 1))
            _menu_send_oscilloscope_values(wireless_obj, entries)
        else:
            wireless_obj.send_str("CTX,%s,0,0\n" % MENU_STATE.upper())
            _menu_send_oscilloscope_values(wireless_obj, [])
    except Exception as exc:
        _menu_wireless_disable("WIRELESS ERR")
        print("Wireless sync failed: %s" % exc)
        return

    MENU_WIRELESS_LAST_SYNC_MS = now_ms
    MENU_WIRELESS_SYNC_PENDING = False


def _menu_process_wireless(now_ms):
    if not _menu_wireless_allowed():
        return

    wireless_obj = _menu_wireless_device()
    if wireless_obj is None:
        return

    try:
        data_flags = wireless_obj.data_analysis()
    except Exception as exc:
        _menu_wireless_disable("WIRELESS ERR")
        print("Wireless poll failed: %s" % exc)
        return

    if MENU_STATE != "param_list":
        _menu_sync_wireless(now_ms)
        return

    entries = _menu_bank_entries()
    changed = False
    for channel in range(MENU_WIRELESS_CHANNELS):
        if channel >= len(data_flags):
            break
        if not data_flags[channel]:
            continue
        if channel >= len(entries):
            continue
        try:
            channel_value = wireless_obj.get_data(channel)
        except Exception as exc:
            _menu_wireless_disable("WIRELESS ERR")
            print("Wireless read failed: %s" % exc)
            return
        if _menu_apply_value(entries[channel], channel_value, "CH%d" % (channel + 1)):
            changed = True

    if changed:
        _menu_sync_wireless(now_ms, force=True)
    else:
        _menu_sync_wireless(now_ms)


def menu_init(lcd_obj):
    global MENU_LCD, MENU_KEYS, MENU_DIRTY
    global MENU_STATE, MENU_CURSOR, MENU_SCROLL, MENU_PAGE_INDEX, MENU_BANK_INDEX
    MENU_LCD = lcd_obj
    MENU_KEYS = {
        "up": Pin("C15", Pin.IN, pull=Pin.PULL_UP_47K),
        "down": Pin("C14", Pin.IN, pull=Pin.PULL_UP_47K),
        "left": Pin("C9", Pin.IN, pull=Pin.PULL_UP_47K),
        "right": Pin("C8", Pin.IN, pull=Pin.PULL_UP_47K),
    }
    for key_name, pin_obj in MENU_KEYS.items():
        MENU_LAST_STATE[key_name] = pin_obj.value()
        MENU_LAST_EVENT_MS[key_name] = 0

    MENU_STATE = "root"
    MENU_CURSOR = 0
    MENU_SCROLL = 0
    MENU_PAGE_INDEX = 0
    MENU_BANK_INDEX = 0

    _menu_take_defaults_snapshot()
    _menu_request_wireless_sync()
    MENU_DIRTY = True


def menu_is_visible():
    return MENU_VISIBLE


def _menu_move_cursor_plain(delta):
    global MENU_CURSOR, MENU_SCROLL, MENU_DIRTY
    items = _menu_get_items()
    count = len(items)
    if count <= 0:
        MENU_CURSOR = 0
        MENU_SCROLL = 0
        return

    MENU_CURSOR += delta
    if MENU_CURSOR < 0:
        MENU_CURSOR = count - 1
    elif MENU_CURSOR >= count:
        MENU_CURSOR = 0

    if MENU_CURSOR < MENU_SCROLL:
        MENU_SCROLL = MENU_CURSOR
    elif MENU_CURSOR >= MENU_SCROLL + MENU_VISIBLE_ROWS:
        MENU_SCROLL = MENU_CURSOR - MENU_VISIBLE_ROWS + 1
    MENU_DIRTY = True


def _menu_move_cursor_param(delta):
    global MENU_CURSOR, MENU_SCROLL, MENU_BANK_INDEX, MENU_DIRTY

    items = _menu_get_items()
    last_index = len(items) - 1
    bank_count = _menu_bank_count()

    if delta > 0:
        if MENU_CURSOR == 0:
            if last_index >= 1:
                MENU_CURSOR = 1
        elif MENU_CURSOR < last_index:
            MENU_CURSOR += 1
        elif MENU_BANK_INDEX + 1 < bank_count:
            MENU_BANK_INDEX += 1
            MENU_CURSOR = 1
            MENU_SCROLL = 0
            _menu_request_wireless_sync()
        else:
            MENU_CURSOR = 0
    else:
        if MENU_CURSOR == 0:
            return
        if MENU_CURSOR > 1:
            MENU_CURSOR -= 1
        elif MENU_BANK_INDEX > 0:
            MENU_BANK_INDEX -= 1
            MENU_SCROLL = 0
            prev_last = len(_menu_bank_entries())
            MENU_CURSOR = prev_last if prev_last > 0 else 0
            _menu_request_wireless_sync()
        else:
            MENU_CURSOR = 0

    MENU_DIRTY = True


def _menu_move_cursor(delta):
    if MENU_STATE == "param_list":
        _menu_move_cursor_param(delta)
    else:
        _menu_move_cursor_plain(delta)


def _menu_open():
    global MENU_VISIBLE, MENU_STATE, MENU_CURSOR, MENU_SCROLL, MENU_BANK_INDEX, MENU_DIRTY
    MENU_VISIBLE = True
    MENU_STATE = "root"
    MENU_CURSOR = 0
    MENU_SCROLL = 0
    MENU_BANK_INDEX = 0
    MENU_DIRTY = True
    _menu_reset_move_state()
    _menu_request_wireless_sync()


def _menu_close():
    global MENU_VISIBLE, MENU_STATE, MENU_CURSOR, MENU_SCROLL, MENU_BANK_INDEX, MENU_DIRTY
    MENU_VISIBLE = False
    MENU_STATE = "root"
    MENU_CURSOR = 0
    MENU_SCROLL = 0
    MENU_BANK_INDEX = 0
    MENU_DIRTY = True
    if MENU_LCD:
        MENU_LCD.clear(0x0000)


def _menu_activate_root():
    global MENU_STATE, MENU_CURSOR, MENU_SCROLL, MENU_DIRTY
    global MENU_RUN_REQUEST, MENU_EXIT_REQUEST, MENU_WIRELESS_ENABLED

    actions = ["run", "pages", "save", "load", "default", "wireless", "exit"]
    action = actions[MENU_CURSOR]
    if action == "run":
        MENU_RUN_REQUEST = True
        _menu_notice("TASK START")
    elif action == "pages":
        MENU_STATE = "page_list"
        MENU_CURSOR = 0
        MENU_SCROLL = 0
        _menu_request_wireless_sync()
    elif action == "save":
        _menu_save_profile()
    elif action == "load":
        _menu_load_profile()
    elif action == "default":
        _menu_restore_defaults()
    elif action == "wireless":
        if not _menu_wireless_available():
            _menu_notice("WIRELESS N/A")
        else:
            MENU_WIRELESS_ENABLED = not MENU_WIRELESS_ENABLED
            _menu_notice("WIRELESS ON" if MENU_WIRELESS_ENABLED else "WIRELESS OFF")
            _menu_request_wireless_sync()
            if MENU_WIRELESS_ENABLED:
                _menu_sync_wireless(force=True)
    else:
        MENU_EXIT_REQUEST = True
        _menu_notice("EXIT ALL")
    MENU_DIRTY = True


def menu_take_run_request():
    global MENU_RUN_REQUEST
    req = MENU_RUN_REQUEST
    MENU_RUN_REQUEST = False
    return req


def menu_take_exit_request():
    global MENU_EXIT_REQUEST
    req = MENU_EXIT_REQUEST
    MENU_EXIT_REQUEST = False
    return req


def menu_begin_task():
    _menu_close()


def menu_return_from_task(note=""):
    global MENU_NOTICE, MENU_NOTICE_UNTIL, MENU_DIRTY
    _menu_open()
    if note:
        MENU_NOTICE = note
        MENU_NOTICE_UNTIL = time.ticks_add(time.ticks_ms(), 1600)
    MENU_DIRTY = True
    _menu_request_wireless_sync()


def _menu_activate_page_list():
    global MENU_STATE, MENU_PAGE_INDEX, MENU_BANK_INDEX, MENU_CURSOR, MENU_SCROLL, MENU_DIRTY
    if MENU_CURSOR == 0:
        MENU_STATE = "root"
        MENU_CURSOR = 0
        MENU_SCROLL = 0
    else:
        MENU_PAGE_INDEX = MENU_CURSOR - 1
        MENU_BANK_INDEX = 0
        MENU_STATE = "param_list"
        MENU_CURSOR = 0
        MENU_SCROLL = 0
    MENU_DIRTY = True
    _menu_request_wireless_sync()


def _menu_activate_param(direction):
    global MENU_STATE, MENU_CURSOR, MENU_SCROLL, MENU_DIRTY, MENU_BANK_INDEX
    items = _menu_get_items()
    if MENU_CURSOR == 0:
        MENU_STATE = "page_list"
        MENU_CURSOR = 0
        MENU_SCROLL = 0
        MENU_BANK_INDEX = 0
        MENU_DIRTY = True
        _menu_request_wireless_sync()
        return
    _menu_apply_delta(items[MENU_CURSOR], direction)
    MENU_DIRTY = True


def _menu_scan_events(now_ms):
    events = []
    if MENU_KEYS is None:
        return events
    for key_name, pin_obj in MENU_KEYS.items():
        current_state = pin_obj.value()
        last_state = MENU_LAST_STATE[key_name]
        if current_state != last_state:
            if time.ticks_diff(now_ms, MENU_LAST_EVENT_MS[key_name]) >= MENU_DEBOUNCE_MS:
                MENU_LAST_EVENT_MS[key_name] = now_ms
                MENU_LAST_STATE[key_name] = current_state
                if current_state == 0:
                    events.append(key_name)
            else:
                MENU_LAST_STATE[key_name] = current_state
    return events


def menu_process(now_ms):
    global MENU_NOTICE, MENU_DIRTY, MENU_STATE, MENU_CURSOR, MENU_SCROLL, MENU_EXIT_REQUEST

    for event in _menu_scan_events(now_ms):
        if not MENU_VISIBLE:
            continue

        if event == "up":
            _menu_move_cursor(-1)
        elif event == "down":
            _menu_move_cursor(1)
        elif event == "left":
            if MENU_STATE == "root":
                MENU_EXIT_REQUEST = True
                _menu_notice("EXIT ALL")
            elif MENU_STATE == "page_list":
                MENU_STATE = "root"
                MENU_CURSOR = 0
                MENU_SCROLL = 0
                MENU_DIRTY = True
                _menu_request_wireless_sync()
            else:
                _menu_activate_param(-1)
        elif event == "right":
            if MENU_STATE == "root":
                _menu_activate_root()
            elif MENU_STATE == "page_list":
                _menu_activate_page_list()
            else:
                _menu_activate_param(1)

    if MENU_NOTICE and time.ticks_diff(now_ms, MENU_NOTICE_UNTIL) >= 0:
        MENU_NOTICE = ""
        MENU_DIRTY = True

    _menu_process_wireless(now_ms)

    if MENU_VISIBLE:
        menu_render(now_ms)


def menu_render(now_ms=None):
    global MENU_DIRTY, MENU_LAST_DRAW_MS, MENU_SCROLL
    if (not MENU_VISIBLE) or (MENU_LCD is None):
        return
    if now_ms is None:
        now_ms = time.ticks_ms()
    if (not MENU_DIRTY) and time.ticks_diff(now_ms, MENU_LAST_DRAW_MS) < 250:
        return

    items = _menu_get_items()
    max_scroll = max(0, len(items) - MENU_VISIBLE_ROWS)
    if MENU_SCROLL > max_scroll:
        MENU_SCROLL = max_scroll
    if MENU_CURSOR < MENU_SCROLL:
        MENU_SCROLL = MENU_CURSOR
    elif MENU_CURSOR >= MENU_SCROLL + MENU_VISIBLE_ROWS:
        MENU_SCROLL = MENU_CURSOR - MENU_VISIBLE_ROWS + 1

    MENU_LCD.clear(0x0000)

    if MENU_STATE == "root":
        title = "MENU ROOT"
    elif MENU_STATE == "page_list":
        title = "TUNE PAGES"
    else:
        title = "PAGE %s B%d/%d" % (
            TUNE_PAGES[MENU_PAGE_INDEX]["name"],
            MENU_BANK_INDEX + 1,
            _menu_bank_count(),
        )
    _menu_draw_line(0, title, 0xFFE0)

    start = MENU_SCROLL
    end = min(len(items), start + MENU_VISIBLE_ROWS)
    row = 1
    for idx in range(start, end):
        item = items[idx]
        prefix = ">" if idx == MENU_CURSOR else " "
        if MENU_STATE == "param_list" and idx > 0:
            text = "%s%s %s" % (
                prefix,
                item["label"],
                _menu_format_value(item, _menu_get_value(item)),
            )
        else:
            label = item if isinstance(item, str) else item["label"]
            text = prefix + label
        color = 0x07E0 if idx == MENU_CURSOR else 0xFFFF
        _menu_draw_line(row, text, color)
        row += 1

    if MENU_STATE == "root":
        hint = "U/D sel L-exit R-ok"
    elif MENU_STATE == "page_list":
        hint = "U/D sel L-back R-open"
    else:
        hint = "U/D sel L- R+"
    _menu_draw_line(10, hint, 0x07FF)
    if MENU_NOTICE:
        _menu_draw_line(11, MENU_NOTICE, 0xF800)

    MENU_LAST_DRAW_MS = now_ms
    MENU_DIRTY = False
