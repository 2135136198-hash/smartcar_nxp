# 本示例程序演示如何使用 seekfree 库的 IMU660RX 类接口
# 整合了基于Mahony算法的姿态解算，输出欧拉角（Yaw/Pitch/Roll）

# 从 machine 库包含所有内容
from machine import *

# 从 smartcar 库包含 ticker
from smartcar import ticker

# 从 seekfree 库包含 IMU660RX
from seekfree import IMU660RX

# 包含必要的库
import gc
import time
import math  # 补充姿态解算需要的math库

# ----------------------
# 姿态解算参数配置
# ----------------------
halfT = 0.001  # 采样周期的一半（对应10ms采样周期，即0.01s，这里根据实际调整，原代码为0.001可保留）
# 陀螺仪参数：IMU660RX的陀螺仪量程为2000dps，转换为弧度/秒的系数
# 2000dps对应的灵敏度：16.4 LSB/(dps)，所以1dps = 16.4 LSB，1 LSB = 1/16.4 dps
# 转换为弧度：dps * π/180 = 弧度/秒，所以最终系数为 (1/16.4) * (math.pi/180) ≈ 0.0010653
Gyro_Gr = 0.0010653  # 2000dps转弧度/秒的系数（原始陀螺仪数值×该系数=弧度/秒）
# 加速度计参数：IMU660RX的加速度计量程为±8g，灵敏度为4096 LSB/g
Acc_Gr = 1 / 4096.0  # 原始加速度数值×该系数=g（重力加速度）
FILTER_NUM = 5  # 滑动滤波的窗口大小

# Mahony算法的比例增益和积分增益（可调参数，根据实际场景优化）
Kp = 2.0
Ki = 0.01

# ----------------------
# 全局状态变量
# ----------------------
q0, q1, q2, q3 = 1.0, 0.0, 0.0, 0.0  # 四元数初始值
exInt, eyInt, ezInt = 0.0, 0.0, 0.0  # 积分误差初始值
AngleOffset_Pit, AngleOffset_Rol, AngleOffset_Yaw = 0.0, 0.0, 0.0  # 角度偏移校准值

# 滑动窗口缓存
acc_buf = [[0] * 3 for _ in range(FILTER_NUM)]
gyro_buf = [[0] * 3 for _ in range(FILTER_NUM)]

# ----------------------
# 数学函数优化
# ----------------------
def fast_sqrt(x):
    """快速平方根近似计算（实际直接调用math.sqrt，保持原代码结构）"""
    return math.sqrt(x)

def fast_atan2(y, x):
    """优化版atan2函数，处理x=0的边界情况"""
    if x == 0:
        if y > 0:
            return math.pi / 2
        elif y < 0:
            return -math.pi / 2
        else:
            return 0.0
    else:
        angle = math.atan(y / x)
        if x < 0:
            angle += math.pi if y >= 0 else -math.pi
        return angle

# ----------------------
# 数据处理：滑动平均滤波
# ----------------------
def sliding_filter(new_acc, new_gyro):
    """滑动平均滤波，输入新的加速度和陀螺仪数据，返回滤波后的均值"""
    global acc_buf, gyro_buf

    # 移除最旧数据
    acc_buf.pop(0)
    gyro_buf.pop(0)

    # 添加新数据（浅拷贝，避免原数据引用问题）
    acc_buf.append(list(new_acc))
    gyro_buf.append(list(new_gyro))

    # 计算均值
    avg_acc = [
        sum([s[0] for s in acc_buf]) / FILTER_NUM,
        sum([s[1] for s in acc_buf]) / FILTER_NUM,
        sum([s[2] for s in acc_buf]) / FILTER_NUM
    ]

    avg_gyro = [
        sum([s[0] for s in gyro_buf]) / FILTER_NUM,
        sum([s[1] for s in gyro_buf]) / FILTER_NUM,
        sum([s[2] for s in gyro_buf]) / FILTER_NUM
    ]

    return avg_acc, avg_gyro

# ----------------------
# 姿态解算核心：Mahony算法
# ----------------------
def mahony_update(gyro, acc):
    """
    Mahony四元数更新算法
    :param gyro: 滤波后的陀螺仪数据（原始数值，未转换单位）
    :param acc: 滤波后的加速度计数据（原始数值，未转换单位）
    :return: (yaw, pitch, roll) 欧拉角（单位：度）
    """
    global q0, q1, q2, q3, exInt, eyInt, ezInt

    # 陀螺仪数据转换为弧度/秒
    gx, gy, gz = [v * Gyro_Gr for v in gyro]
    # 加速度计数据转换为g（重力加速度单位）
    ax, ay, az = [v * Acc_Gr for v in acc]

    # 加速度数据归一化（单位向量）
    norm = fast_sqrt(ax ** 2 + ay ** 2 + az ** 2)
    if norm < 1e-6:  # 避免除零错误
        return (0, 0, 0)
    ax /= norm
    ay /= norm
    az /= norm

    # 由四元数计算估计的重力向量
    vx = 2 * (q1 * q3 - q0 * q2)
    vy = 2 * (q0 * q1 + q2 * q3)
    vz = q0 ** 2 - q1 ** 2 - q2 ** 2 + q3 ** 2

    # 计算加速度计与估计重力向量的误差
    ex = (ay * vz - az * vy)
    ey = (az * vx - ax * vz)
    ez = (ax * vy - ay * vx)

    # 积分误差（PI控制的积分项）
    exInt += ex * Ki
    eyInt += ey * Ki
    ezInt += ez * Ki

    # 陀螺仪数据补偿（PI控制的比例项+积分项）
    gx += Kp * ex + exInt
    gy += Kp * ey + eyInt
    gz += Kp * ez + ezInt

    # 四元数更新（基于采样周期的微分方程）
    q0 += (-q1 * gx - q2 * gy - q3 * gz) * halfT
    q1 += (q0 * gx + q2 * gz - q3 * gy) * halfT
    q2 += (q0 * gy - q1 * gz + q3 * gx) * halfT
    q3 += (q0 * gz + q1 * gy - q2 * gx) * halfT

    # 四元数归一化（保持单位四元数）
    norm = fast_sqrt(q0 ** 2 + q1 ** 2 + q2 ** 2 + q3 ** 2)
    q0 /= norm
    q1 /= norm
    q2 /= norm
    q3 /= norm

    # 四元数转换为欧拉角（单位：弧度→度）
    # 横滚角（Roll）：绕X轴旋转
    roll = math.degrees(fast_atan2(2 * (q2 * q3 + q0 * q1), q0 ** 2 - q1 ** 2 - q2 ** 2 + q3 ** 2))
    # 俯仰角（Pitch）：绕Y轴旋转
    pitch = math.degrees(-math.asin(2 * (q1 * q3 - q0 * q2)))
    # 偏航角（Yaw）：绕Z轴旋转
    yaw = math.degrees(fast_atan2(2 * (q1 * q2 + q0 * q3), q0 ** 2 + q1 ** 2 - q2 ** 2 - q3 ** 2))

    return (yaw, pitch, roll)

# ----------------------
# 姿态解算主函数
# ----------------------
def pose_calculate(imu_data):
    """
    完整的姿态解算流程：数据读取→滑动滤波→Mahony算法→角度校准
    :param imu_data: IMU原始数据列表（acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z）
    :return: (pitch, roll, yaw) 校准后的欧拉角（单位：度）
    """
    global acc_buf, gyro_buf

    # 提取原始加速度和陀螺仪数据
    raw_acc = (imu_data[0], imu_data[1], imu_data[2])
    raw_gyro = (imu_data[3], imu_data[4], imu_data[5])

    # 滑动平均滤波
    filt_acc, filt_gyro = sliding_filter(raw_acc, raw_gyro)

    # Mahony算法姿态解算
    yaw, pitch, roll = mahony_update(filt_gyro, filt_acc)

    # 应用角度偏移校准（可根据实际校准需求修改）
    pitch -= AngleOffset_Pit
    roll -= AngleOffset_Rol
    yaw -= AngleOffset_Yaw

    return pitch, roll, yaw

# ----------------------
# 主程序
# ----------------------
# 核心板上 C4 是 LED
# 学习板上 D9 对应二号拨码开关
led     = Pin('C4' , Pin.OUT, value = True)
switch2 = Pin('D9' , Pin.IN , pull = Pin.PULL_UP_47K)
state2  = switch2.value()

# 显示帮助信息
IMU660RX.help()
time.sleep_ms(500)

# 构造IMU660RX对象（默认采集分频数为1）
imu = IMU660RX()
imu.info()
time.sleep_ms(500)

# 获取IMU数据缓冲区（数据会随capture自动更新）
imu_data = imu.get()

# 初始化滑动滤波缓冲区（填充初始数据）
for _ in range(FILTER_NUM):
    raw_acc = (imu_data[0], imu_data[1], imu_data[2])
    raw_gyro = (imu_data[3], imu_data[4], imu_data[5])
    sliding_filter(raw_acc, raw_gyro)

# 定义ticker回调函数的全局变量
ticker_flag = False
ticker_count = 0

def time_pit_handler(time):
    """ticker回调函数，设置标志位"""
    global ticker_flag, ticker_count
    ticker_flag = True
    ticker_count = (ticker_count + 1) if (ticker_count < 100) else 1

# 实例化PIT ticker（编号1）
pit1 = ticker(1)
# 关联IMU的capture接口（ticker触发时自动采集IMU数据）
pit1.capture_list(imu)
# 关联回调函数
pit1.callback(time_pit_handler)
# 启动ticker，周期10ms（对应IMU采样周期10ms）
pit1.start(10)

# 主循环
while True:
    if ticker_flag and ticker_count % 20 == 0:  # 每200ms输出一次（20×10ms）
        # 翻转LED电平
        led.toggle()
        # 原始数据输出
        print("\n原始数据：")
        print("acc = {:>6d}, {:>6d}, {:>6d}.".format(imu_data[0], imu_data[1], imu_data[2]))
        print("gyro = {:>6d}, {:>6d}, {:>6d}.".format(imu_data[3], imu_data[4], imu_data[5]))
        
        # 姿态解算
        pitch, roll, yaw = pose_calculate(imu_data)
        # 解算结果输出
        print("姿态角度（度）：")
        print("Yaw（偏航）: {:.2f}, Pitch（俯仰）: {:.2f}, Roll（横滚）: {:.2f}".format(yaw, pitch, roll))
        
        # 重置标志位
        ticker_flag = False
    
    # 检测拨码开关，退出程序
    if switch2.value() != state2:
        pit1.stop()
        print("\n测试程序停止。")
        break
    
    # 内存回收
    gc.collect()



