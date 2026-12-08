import smbus
import time

# 根据你的硬件连接修改
I2C_BUS = 2
BMP280_ADDR = 0x76  # SDO 接 GND 时为 0x76，接 VCC 时为 0x77

# BMP280 寄存器地址
REG_CALIB = 0x88
REG_ID    = 0xD0
REG_RESET = 0xE0
REG_CTRL  = 0xF4
REG_CONFIG = 0xF5
REG_DATA  = 0xF7

def read_signed(bus, reg, length=2):
    """读取指定长度的有符号/无符号数据并组合"""
    val = 0
    data = bus.read_i2c_block_data(BMP280_ADDR, reg, length)
    for i in range(length):
        val |= data[i] << (8 * i)  # 小端序
    # 处理有符号数
    if length == 2 and val > 32767:
        val -= 65536
    return val

def read_calibration(bus):
    """读取芯片出厂校准系数（关键步骤）"""
    calib = {}
    # 读取 0x88 开始的 24 字节（温度+气压校准）
    data = bus.read_i2c_block_data(BMP280_ADDR, REG_CALIB, 24)
    
    calib['T1'] = data[0] | (data[1] << 8)
    calib['T2'] = data[2] | (data[3] << 8)
    if calib['T2'] > 32767: calib['T2'] -= 65536
    calib['T3'] = data[4] | (data[5] << 8)
    if calib['T3'] > 32767: calib['T3'] -= 65536
    
    calib['P1'] = data[6] | (data[7] << 8)
    calib['P2'] = data[8] | (data[9] << 8)
    if calib['P2'] > 32767: calib['P2'] -= 65536
    calib['P3'] = data[10] | (data[11] << 8)
    if calib['P3'] > 32767: calib['P3'] -= 65536
    calib['P4'] = data[12] | (data[13] << 8)
    if calib['P4'] > 32767: calib['P4'] -= 65536
    calib['P5'] = data[14] | (data[15] << 8)
    if calib['P5'] > 32767: calib['P5'] -= 65536
    calib['P6'] = data[16] | (data[17] << 8)
    if calib['P6'] > 32767: calib['P6'] -= 65536
    calib['P7'] = data[18] | (data[19] << 8)
    if calib['P7'] > 32767: calib['P7'] -= 65536
    calib['P8'] = data[20] | (data[21] << 8)
    if calib['P8'] > 32767: calib['P8'] -= 65536
    calib['P9'] = data[22] | (data[23] << 8)
    if calib['P9'] > 32767: calib['P9'] -= 65536
    
    return calib

def compensate_temperature(adc_T, calib):
    """温度补偿算法（返回摄氏度）"""
    var1 = (((adc_T >> 3) - (calib['T1'] << 1)) * calib['T2']) >> 11
    var2 = (((((adc_T >> 4) - calib['T1']) * ((adc_T >> 4) - calib['T1'])) >> 12) * calib['T3']) >> 14
    t_fine = var1 + var2
    T = (t_fine * 5 + 128) >> 8
    return T / 100.0, t_fine

def compensate_pressure(adc_P, t_fine, calib):
    """气压补偿算法（返回 Pa）"""
    var1 = t_fine - 128000
    var2 = var1 * var1 * calib['P6']
    var2 = var2 + ((var1 * calib['P5']) << 17)
    var2 = var2 + (calib['P4'] << 35)
    var1 = ((var1 * var1 * calib['P3']) >> 8) + ((var1 * calib['P2']) << 12)
    var1 = (((1 << 47) + var1) * calib['P1']) >> 33
    
    if var1 == 0:
        return 0
    
    p = 1048576 - adc_P
    p = (((p << 31) - var2) * 3125) // var1
    var1 = (calib['P9'] * (p >> 13) * (p >> 13)) >> 25
    var2 = (calib['P8'] * p) >> 19
    p = ((p + var1 + var2) >> 8) + (calib['P7'] << 4)
    return p / 256.0

def main():
    bus = smbus.SMBus(I2C_BUS)
    
    # 验证芯片 ID（0x58 代表 BMP280）
    chip_id = bus.read_byte_data(BMP280_ADDR, REG_ID)
    print(f"Chip ID: 0x{chip_id:02X} (BMP280 应为 0x58)")
    if chip_id != 0x58:
        print("警告：检测到的芯片 ID 与 BMP280 不符！")
    
    # 软复位
    bus.write_byte_data(BMP280_ADDR, REG_RESET, 0xB6)
    time.sleep(0.1)
    
    # 读取校准系数
    calib = read_calibration(bus)
    
    # 配置传感器：正常模式，温度/气压过采样 x1
    # ctrl_meas: osrs_t=x1(001), osrs_p=x1(001), mode=normal(11) -> 0b00100111 = 0x27
    bus.write_byte_data(BMP280_ADDR, REG_CTRL, 0x27)
    
    # config: 待机时间 0.5ms，IIR 滤波关闭 -> 0x00
    bus.write_byte_data(BMP280_ADDR, REG_CONFIG, 0x00)
    
    print("BMP280 数据读取中 (I2C-2)...")
    try:
        while True:
            # 读取原始数据（气压 20bit，温度 20bit）
            data = bus.read_i2c_block_data(BMP280_ADDR, REG_DATA, 6)
            
            adc_P = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4)
            adc_T = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4)
            
            # 补偿计算
            temp, t_fine = compensate_temperature(adc_T, calib)
            press = compensate_pressure(adc_P, t_fine, calib)
            
            # 转换为 hPa（百帕）更直观
            press_hpa = press / 100.0
            
            print(f"Temp = {temp:.2f} °C, Pressure = {press_hpa:.2f} hPa")
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n程序退出。")
    finally:
        bus.close()

if __name__ == "__main__":
    main()