from machine import Pin
import os
import time

# Keep boot entry lightweight for reliable offline startup.
time.sleep_ms(50)

# D8 startup strategy (keep original project rule):
# - Low: auto-run /flash/user_main.py
# - High: stay in maintenance mode (do not auto-run)
boot_select = Pin("D8", Pin.IN, pull=Pin.PULL_UP_47K)

if boot_select.value() == 0:
    os.chdir("/flash")
    execfile("user_main.py")
