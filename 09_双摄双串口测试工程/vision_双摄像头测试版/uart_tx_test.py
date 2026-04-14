import sensor
import time
import ustruct
from machine import UART

# =========================
# UART TX self-test script
# =========================
# Purpose:
# 1) Verify camera UART output path and vehicle UART receive path.
# 2) Keep packet format exactly the same as old protocol (12 bytes).
#
# Camera role:
# - BOTTOM: keep old view orientation.
# - TOP: reverse view orientation vs old program.
CAM_ROLE = "BOTTOM"  # "BOTTOM" or "TOP"
CAM_ROLE = CAM_ROLE.upper()
IS_TOP_CAMERA = (CAM_ROLE == "TOP")

# Split print switches by camera role.
TOP_PRINT_ENABLE = True
BOTTOM_PRINT_ENABLE = True
PRINT_ENABLE = TOP_PRINT_ENABLE if IS_TOP_CAMERA else BOTTOM_PRINT_ENABLE

# Protocol
HEAD0, HEAD1 = 0x2C, 0x12
TAIL = 0x5B
PROTO_X_MAX = 240
PROTO_Y_MAX = 240

# UART on camera side
uart1 = UART(1, 460800, timeout_char=1)


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def xor_chk(data_bytes):
    c = 0
    for b in data_bytes:
        c ^= b
    return c & 0xFF


def send_object_data(obj_id, x_coord, y_coord, weight, usable, seq):
    obj_id = clamp(int(obj_id), 0, 255)
    x_int = clamp(int(x_coord), 0, PROTO_X_MAX)
    y_int = clamp(int(y_coord), 0, PROTO_Y_MAX)
    weight_int = clamp(int(weight * 100), 0, 255)
    usable_int = 1 if usable else 0

    core = ustruct.pack(
        ">BBBHHBBB",
        HEAD0, HEAD1,
        obj_id,
        x_int,
        y_int,
        weight_int,
        usable_int,
        seq,
    )
    chk = xor_chk(core)
    pkt = core + ustruct.pack(">BB", chk, TAIL)
    uart1.write(pkt)

    if PRINT_ENABLE and (seq % 10 == 0):
        print(
            "[UART_TEST] role=%s id=%d x=%d y=%d w=%.2f u=%d seq=%d"
            % (CAM_ROLE, obj_id, x_int, y_int, weight, usable_int, seq)
        )


# Camera init (same orientation policy as main scripts)
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_windowing((320, 240))
sensor.skip_frames(time=1200)
sensor.set_auto_gain(False)
if IS_TOP_CAMERA:
    sensor.set_vflip(False)
    sensor.set_hmirror(False)
else:
    sensor.set_vflip(True)
    sensor.set_hmirror(True)

try:
    sensor.set_auto_exposure(True)
except Exception:
    pass

if PRINT_ENABLE:
    print("[UART_TEST] start role=%s uart=1@460800" % CAM_ROLE)

seq = 0
clock = time.clock()

while True:
    clock.tick()
    sensor.snapshot()  # keep camera pipeline alive

    # Create a moving test target in protocol range.
    x = (seq * 3) % (PROTO_X_MAX + 1)
    y = 120 + ((seq % 40) - 20)
    y = clamp(y, 0, PROTO_Y_MAX)

    send_object_data(
        obj_id=1,
        x_coord=x,
        y_coord=y,
        weight=0.80,
        usable=True,
        seq=seq,
    )
    seq = (seq + 1) & 0xFF
    time.sleep_ms(30)
