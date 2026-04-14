# -*- coding: utf-8 -*-
from machine import *
from seekfree import IMU660RX, MOTOR_CONTROLLER, WIRELESS_UART
from smartcar import ticker, encoder
from display import *
import gc
import io
import math
import os
import time

WIRELESS_TX_INTERVAL_MS = 200
LOG_INTERVAL_MS = 200
ORBIT_LOG_INTERVAL_MS = 120

ENABLE_WIRELESS_TX = False
ENABLE_TXT_LOG = True
PRINT_ENABLE = False
