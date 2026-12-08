import smbus
import time

# 关键改动：总线编号设为 2
I2C_BUS = 2
MPU6050_ADDR = 0x68

PWR_MGMT_1   = 0x6B
ACCEL_XOUT_H = 0x3B
GYRO_XOUT_H  = 0x43
CONFIG       = 0x1A
SMPLRT_DIV   = 0x19

def read_raw_data(bus, addr, reg):
    high = bus.read_byte_data(addr, reg)
    low = bus.read_byte_data(addr, reg + 1)
    value = (high << 8) | low
    if value > 32767:
        value -= 65536
    return value

def main():
    bus = smbus.SMBus(I2C_BUS)

    # 唤醒
    bus.write_byte_data(MPU6050_ADDR, PWR_MGMT_1, 0)
    time.sleep(0.1)

    # 设置采样率（沿用之前的 200Hz 配置）
    bus.write_byte_data(MPU6050_ADDR, CONFIG, 0x03)      # DLPF 约 42Hz
    bus.write_byte_data(MPU6050_ADDR, SMPLRT_DIV, 0x04)  # 1000/(1+4)=200Hz

    print("MPU6050 数据读取中 (I2C-2)...")
    try:
        while True:
            acc_x = read_raw_data(bus, MPU6050_ADDR, ACCEL_XOUT_H)
            acc_y = read_raw_data(bus, MPU6050_ADDR, ACCEL_XOUT_H + 2)
            acc_z = read_raw_data(bus, MPU6050_ADDR, ACCEL_XOUT_H + 4)

            gyro_x = read_raw_data(bus, MPU6050_ADDR, GYRO_XOUT_H)
            gyro_y = read_raw_data(bus, MPU6050_ADDR, GYRO_XOUT_H + 2)
            gyro_z = read_raw_data(bus, MPU6050_ADDR, GYRO_XOUT_H + 4)

            print(f"Accel: X={acc_x:6d} Y={acc_y:6d} Z={acc_z:6d} | "
                  f"Gyro: X={gyro_x:6d} Y={gyro_y:6d} Z={gyro_z:6d}")

            time.sleep(0.01)  # 约 100Hz 读取节奏，匹配采样率
    except KeyboardInterrupt:
        print("\n程序退出。")
    finally:
        bus.close()

if __name__ == "__main__":
    main()