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
