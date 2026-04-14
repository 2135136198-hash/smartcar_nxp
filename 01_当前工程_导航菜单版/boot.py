from machine import *
import gc
import os
import time

# Power-on startup delay.
time.sleep_ms(50)

# D8 low level means run user_main.py from /flash.
boot_select = Pin("D8", Pin.IN, pull=Pin.PULL_UP_47K)

if boot_select.value() == 0:
    try:
        os.chdir("/flash")
        execfile("user_main_new.py")
    except Exception:
        print("File not found.")
