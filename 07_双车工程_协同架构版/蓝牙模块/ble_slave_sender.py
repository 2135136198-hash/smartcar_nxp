"""
BLE6A20 从机端示例

用途：
1. 运行在已经接好从机蓝牙模块的 RT1021 上。
2. 周期性向主机发送不同内容的字符串。
3. 方便演示两个 MCU 之间的蓝牙透传通信。

硬件接口：
- LPUART3 -> UART(2)
- C6: TX
- C7: RX
"""

from machine import Pin, UART
import gc
import time


UART_ID = 2
BAUDRATE = 115200
SEND_INTERVAL_MS = 1000


led = Pin("C4", Pin.OUT, value=True)
uart = UART(UART_ID)
uart.init(BAUDRATE, bits=8, parity=None, stop=1)


def send_line(text):
    uart.write(text)
    uart.write("\r\n")


def main():
    print("BLE slave sender start")
    print("UART({}) baud={}".format(UART_ID, BAUDRATE))

    messages = (
        "slave message 1: hello master",
        "slave message 2: temperature=26.5C",
        "slave message 3: speed=120",
        "slave message 4: battery=7.8V",
        "slave message 5: status=OK",
    )

    index = 0

    while True:
        text = messages[index]
        send_line(text)
        print("TX => {}".format(text))
        led.toggle()

        index += 1
        if index >= len(messages):
            index = 0

        gc.collect()
        time.sleep_ms(SEND_INTERVAL_MS)


main()
