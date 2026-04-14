"""
BLE6A20 主机端示例

用途：
1. 运行在已经接好主机蓝牙模块的 RT1021 上。
2. 从 UART(2) 读取从机发来的字符串。
3. 在 Thonny Shell 中打印接收到的内容。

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


led = Pin("C4", Pin.OUT, value=True)
uart = UART(UART_ID)
uart.init(BAUDRATE, bits=8, parity=None, stop=1)


def decode_bytes(data):
    try:
        return data.decode("utf-8")
    except Exception:
        try:
            return data.decode("gbk")
        except Exception:
            return str(data)


def main():
    print("BLE master receiver start")
    print("UART({}) baud={}".format(UART_ID, BAUDRATE))

    rx_cache = b""
    msg_count = 0

    while True:
        size = uart.any()
        if size:
            data = uart.read(size)
            if data:
                rx_cache += data

                while b"\n" in rx_cache:
                    line, rx_cache = rx_cache.split(b"\n", 1)
                    line = line.strip()
                    if line:
                        msg_count += 1
                        led.toggle()
                        print("[{:03d}] {}".format(msg_count, decode_bytes(line)))

        gc.collect()
        time.sleep_ms(20)


main()
