from machine import *
from display import *
import math
import os
import io
import gc
import time

paper_index = 0
last_paper_index = 0
value_index = 0
go_flag = 0
allow_value_show = 1
allow_image_show = 1
Font_size_H = 16
key_last_state = {}
lcd = None
keys = None


def lcd_hw_init():
    try:
        from display import LCD_Drv, LCD
        rst = Pin('B31', Pin.OUT, pull=Pin.PULL_UP_47K, value=1)
        dc = Pin('B5', Pin.OUT, pull=Pin.PULL_UP_47K, value=1)
        blk = Pin('C21', Pin.OUT, pull=Pin.PULL_UP_47K, value=1)
        drv = LCD_Drv(SPI_INDEX=2, BAUDRATE=60000000, DC_PIN=dc, RST_PIN=rst, LCD_TYPE=LCD_Drv.LCD200_TYPE)
        lcd = LCD(drv)
        lcd.color(0xFFFF, 0x0000)
        lcd.mode(2)
        lcd.clear(0x0000)
        return lcd
    except ImportError:  # 补全缺失的异常处理分支
        print("缺少display模块，跳过屏幕初始化")
        return None  # 确保函数总有返回值


def key_hw_init():
    end_switch = Pin('D9', Pin.IN, pull=Pin.PULL_UP_47K, value=True)
    key_up = Pin('C15', Pin.IN, pull=Pin.PULL_UP_47K, value=True)
    key_down = Pin('C14', Pin.IN, pull=Pin.PULL_UP_47K, value=True)
    key_left = Pin('C9', Pin.IN, pull=Pin.PULL_UP_47K, value=True)
    key_right = Pin('C8', Pin.IN, pull=Pin.PULL_UP_47K, value=True)
    keys = {
        "end_switch": end_switch,
        "up": key_up,
        "down": key_down,
        "left": key_left,
        "right": key_right
    }

    global key_last_state
    for key_name in keys:
        key_last_state[key_name] = 1
    return keys


def key_scan():
    global paper_index, value_index, go_flag, allow_value_show, allow_image_show, keys, key_last_state
    for key_name in keys:
        current_state = keys[key_name].value()
        last_state = key_last_state[key_name]
        if current_state == 0 and last_state == 1:
            if key_name == "up":
                print(f"上键触发 | paper_index: {paper_index} → {paper_index - 1}")
                paper_index -= 1
            elif key_name == "down":
                print(f"下键触发 | paper_index: {paper_index} → {paper_index + 1}")
                paper_index += 1
            elif key_name == "left":
                print(f"左键触发 | value_index: {value_index} → {value_index + 1}")
                value_index += 1
            elif key_name == "right":
                print(f"右键触发 | value_index: {value_index} → {value_index - 1}")
                value_index -= 1
            elif key_name == "end_switch":
                print("结束开关触发 | 紧急退出")
                go_flag = 1
                allow_value_show = 0
                allow_image_show = 0
        key_last_state[key_name] = current_state


def cursor_selected(max_index):
    global paper_index, last_paper_index, lcd, Font_size_H
    if paper_index >= max_index:
        paper_index = 0
    elif paper_index <= -1:
        paper_index = max_index - 1
    if paper_index != last_paper_index:
        lcd.str16(0, (last_paper_index + 1) * Font_size_H, "  ", 0xFFFF)
        lcd.str16(0, (paper_index + 1) * Font_size_H, "->", 0xF800)
        last_paper_index = paper_index


# 补全缺失的data_read函数（保持空实现，仅满足调用需求）
def data_read():
    pass


def pid_menu():
    global lcd, Font_size_H, paper_index, value_index, go_flag
    lcd.clear(0xFFFF)
    paper_index = 0
    value_index = 0
    sub_menu_max = 1
    # 修复：添加while循环，移除if语句多余缩进
    while True:
        key_scan()
        time.sleep_ms(200)
        if paper_index == 1 or go_flag == 1:
            break
        # 补绘菜单内容，确保子菜单可显示
        lcd.str16(20, 0 * Font_size_H, "     -=  PID  =-     ", 0xF800)
        lcd.str16(20, 1 * Font_size_H, "参数调参", 0x0000)
        lcd.str16(20, 2 * Font_size_H, "返回上一级", 0x0000)
        cursor_selected(sub_menu_max + 1)


def speed_menu():
    global lcd, Font_size_H, paper_index, value_index, go_flag
    lcd.clear(0xFFFF)
    paper_index = 0
    value_index = 0
    sub_menu_max = 1
    # 修复：添加while循环，移除if语句多余缩进
    while True:
        key_scan()
        time.sleep_ms(200)
        if paper_index == 1 or go_flag == 1:
            break
        # 补绘菜单内容
        lcd.str16(20, 0 * Font_size_H, "     -=  Speed  =-     ", 0xF800)
        lcd.str16(20, 1 * Font_size_H, "速度设置", 0x0000)
        lcd.str16(20, 2 * Font_size_H, "返回上一级", 0x0000)
        cursor_selected(sub_menu_max + 1)


def image_menu():
    global lcd, Font_size_H, paper_index, value_index, go_flag
    lcd.clear(0xFFFF)
    paper_index = 0
    value_index = 0
    sub_menu_max = 1
    # 修复：添加while循环，移除if语句多余缩进
    while True:
        key_scan()
        time.sleep_ms(200)
        if paper_index == 1 or go_flag == 1:
            break
        # 补绘菜单内容
        lcd.str16(20, 0 * Font_size_H, "     -=  Image  =-     ", 0xF800)
        lcd.str16(20, 1 * Font_size_H, "图像配置", 0x0000)
        lcd.str16(20, 2 * Font_size_H, "返回上一级", 0x0000)
        cursor_selected(sub_menu_max + 1)


def function_menu():
    global lcd, Font_size_H, paper_index, value_index, go_flag
    lcd.clear(0xFFFF)
    paper_index = 0
    value_index = 0
    sub_menu_max = 1
    # 修复：添加while循环，移除if语句多余缩进
    while True:
        key_scan()
        time.sleep_ms(200)
        if paper_index == 1 or go_flag == 1:
            break
        # 补绘菜单内容
        lcd.str16(20, 0 * Font_size_H, "     -=  Function  =-     ", 0xF800)
        lcd.str16(20, 1 * Font_size_H, "功能设置", 0x0000)
        lcd.str16(20, 2 * Font_size_H, "返回上一级", 0x0000)
        cursor_selected(sub_menu_max + 1)


def control_menu():
    global paper_index, value_index, lcd, Font_size_H, go_flag
    lcd.clear(0xFFFF)
    paper_index = 0
    value_index = 0
    end_paper_index = 2

    while True:
        key_scan()
        time.sleep_ms(200)
        if paper_index == 0:
            if value_index >= 1:
                value_index = 0
                pid_menu()
        elif paper_index == 1:
            if value_index >= 1:
                value_index = 0
                speed_menu()
        elif paper_index == end_paper_index:
            if value_index >= 1:
                value_index = 0
                break
        if go_flag == 1:
            break
        lcd.str16(0, 0 * Font_size_H, "     -=  Control  =-     ", 0xF800)
        lcd.str16(20, 1 * Font_size_H, "PID", 0x0000)
        lcd.str16(20, 2 * Font_size_H, "Speed", 0x0000)
        lcd.str16(20, 3 * Font_size_H, "Return", 0x0000)

        cursor_selected(end_paper_index + 1)


def adjust_menu():
    global paper_index, value_index, lcd, Font_size_H, go_flag, keys
    data_read()
    lcd.clear(0xFFFF)
    paper_index = 0
    value_index = 0
    end_paper_index = 3

    while True:
        key_scan()
        time.sleep_ms(200)

        if paper_index == 0:
            if value_index >= 1:
                value_index = 0
                control_menu()
        elif paper_index == 1:
            if value_index >= 1:
                value_index = 0
                image_menu()
        elif paper_index == 2:
            if value_index >= 1:
                value_index = 0
                function_menu()
        elif paper_index == end_paper_index:
            if value_index >= 1:
                value_index = 0
                go_flag = 1

        if go_flag == 1:
            go_flag = 0
            break

        lcd.str16(20, 0 * Font_size_H, "     -=  Menu  =-     ", 0xF800)
        lcd.str16(20, 1 * Font_size_H, "Control", 0x0000)
        lcd.str16(20, 2 * Font_size_H, "Image", 0x0000)
        lcd.str16(20, 3 * Font_size_H, "Function", 0x0000)
        lcd.str16(20, 4 * Font_size_H, "Exit", 0x0000)
        # 补加光标绘制（原代码缺失）
        cursor_selected(end_paper_index + 1)


# 补全程序入口，初始化硬件并启动菜单
if __name__ == "__main__":
    lcd = lcd_hw_init()
    keys = key_hw_init()
    if lcd is not None:
        adjust_menu()
        # 退出时清屏
        lcd.clear(0x0000)
    else:
        print("LCD初始化失败，程序退出")
