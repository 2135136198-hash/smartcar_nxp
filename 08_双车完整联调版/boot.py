from machine import *
import gc
import os
import time

time.sleep_ms(50)
boot_select = Pin("D8", Pin.IN, pull=Pin.PULL_UP_47K)

if boot_select.value() == 0:
    try:
        os.chdir("/flash")
        execfile("user_main_new.py")
    except Exception:
        print("File not found.")
