# -*- coding: utf-8 -*-
# Shared imports and base runtime flags.

from machine import *
from seekfree import IMU660RX, MOTOR_CONTROLLER, WIRELESS_UART
from smartcar import ticker, encoder
from display import *
import gc
import io
import math
import os
import time

last_tag_dbg_ms = 0
last_tag_ctrl_ms = 0
last_uart_send_ms = 0

WIRELESS_TX_INTERVAL_MS = 200
LOG_INTERVAL_MS = 200
ORBIT_LOG_INTERVAL_MS = 120

ENABLE_WIRELESS_TX = False
ENABLE_TXT_LOG = True
PRINT_ENABLE = False

# Camera source selection mode:
# - "AUTO": original behavior, whichever is valid with TOP priority
# - "FORCE_TOP": only use top camera stream (UART5)
# - "FORCE_BOTTOM": only use bottom camera stream (UART8)
CAM_SELECT_MODE = "AUTO"

