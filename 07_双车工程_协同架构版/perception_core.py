# -*- coding: utf-8 -*-
# Visual perception ownership stays on the master vehicle.


def object_valid_now(now_ms):
    if not target_usable:
        return False
    if target_weight <= 0.0:
        return False
    return time.ticks_diff(now_ms, last_rx_ms) <= 350


def perception_update_stub(now_ms):
    # Placeholder for UART / camera parsing migration.
    return
