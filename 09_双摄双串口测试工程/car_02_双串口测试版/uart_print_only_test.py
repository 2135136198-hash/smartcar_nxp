# -*- coding: utf-8 -*-
# Car-side UART print-only tester (no motion control).
# Protocol: 12-byte frame
# [HEAD0, HEAD1, id, xh, xl, yh, yl, weight, usable, seq, xor, TAIL]

from machine import UART
import time

HEAD0, HEAD1 = 0x2C, 0x12
TAIL = 0x5B
FRAME_LEN = 12
OBJ_X_MAX = 320
OBJ_Y_MAX = 240

# Set to True if you also want raw byte count logs.
RAW_PRINT_ENABLE = False

# Select which camera stream to print.
PRINT_TOP_ENABLE = True       # UART5
PRINT_BOTTOM_ENABLE = True    # UART8 (id=7, D22/D23)

# Print interval (ms)
PRINT_INTERVAL_MS = 1500


def xor_chk(buf, n):
    c = 0
    for i in range(n):
        c ^= buf[i]
    return c & 0xFF


def parse_frame(fr):
    if fr[0] != HEAD0 or fr[1] != HEAD1 or fr[11] != TAIL:
        return None
    if fr[10] != xor_chk(fr, 10):
        return None

    obj_id = fr[2]
    x = (fr[3] << 8) | fr[4]
    y = (fr[5] << 8) | fr[6]
    weight = fr[7] / 100.0
    usable = fr[8]
    seq = fr[9]

    if usable and (x > OBJ_X_MAX or y > OBJ_Y_MAX):
        return None

    return (obj_id, x, y, weight, usable, seq)


class FrameParser:
    def __init__(self):
        self.st = 0
        self.idx = 0
        self.fr = bytearray(FRAME_LEN)

    def feed(self, b):
        if self.st == 0:
            if b == HEAD0:
                self.fr[0] = b
                self.st = 1
                self.idx = 1
            return None

        if self.st == 1:
            if b == HEAD1:
                self.fr[1] = b
                self.st = 2
                self.idx = 2
            else:
                self.st = 0
                self.idx = 0
            return None

        self.fr[self.idx] = b
        self.idx += 1
        if self.idx >= FRAME_LEN:
            self.st = 0
            self.idx = 0
            return parse_frame(self.fr)
        return None


uart_top = UART(5)
uart_top.init(460800)

uart_bottom = UART(7)  # LPUART8 id=7, D22/D23
uart_bottom.init(460800)

parser_top = FrameParser()
parser_bottom = FrameParser()

print("[UART_TEST] start")
print("[UART_TEST] TOP@UART5, BOTTOM@UART8(id=7,D22/D23)")
print(
    "[UART_TEST] print every %d ms | top=%d bottom=%d"
    % (PRINT_INTERVAL_MS, 1 if PRINT_TOP_ENABLE else 0, 1 if PRINT_BOTTOM_ENABLE else 0)
)

last_top = None
last_bottom = None
last_print_top_ms = time.ticks_ms()
last_print_bottom_ms = time.ticks_ms()

while True:
    n_top = uart_top.any()
    if n_top:
        data = uart_top.read(n_top)
        if data:
            if RAW_PRINT_ENABLE:
                print("[TOP@UART5] bytes=%d" % n_top)
            for b in data:
                res = parser_top.feed(b)
                if res:
                    last_top = res

    n_bottom = uart_bottom.any()
    if n_bottom:
        data = uart_bottom.read(n_bottom)
        if data:
            if RAW_PRINT_ENABLE:
                print("[BOTTOM@UART8] bytes=%d" % n_bottom)
            for b in data:
                res = parser_bottom.feed(b)
                if res:
                    last_bottom = res

    now = time.ticks_ms()
    if PRINT_TOP_ENABLE and time.ticks_diff(now, last_print_top_ms) >= PRINT_INTERVAL_MS:
        last_print_top_ms = now
        if last_top:
            print("[TOP@UART5] id=%d x=%d y=%d w=%.2f u=%d seq=%d" % last_top)
        else:
            print("[TOP@UART5] no valid frame")

    if PRINT_BOTTOM_ENABLE and time.ticks_diff(now, last_print_bottom_ms) >= PRINT_INTERVAL_MS:
        last_print_bottom_ms = now
        if last_bottom:
            print("[BOTTOM@UART8] id=%d x=%d y=%d w=%.2f u=%d seq=%d" % last_bottom)
        else:
            print("[BOTTOM@UART8] no valid frame")

    time.sleep_ms(1)
