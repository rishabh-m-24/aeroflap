# MPU6050 Code
import time
import math
from smbus2 import SMBus

ADDR = 0x68
PWR_MGMT_1 = 0x6B
ACCEL_XOUT_H = 0x3B   # 14 bytes from here: accel(6), temp(2), gyro(6)

ACCEL_SCALE = 16384.0  # LSB per g at default ±2g
GYRO_SCALE = 131.0     # LSB per deg/s at default ±250 deg/s

bus = SMBus(1)
bus.write_byte_data(ADDR, PWR_MGMT_1, 0)  # wake the sensor (it starts asleep)
time.sleep(0.1)

def to_signed(high, low):
    value = (high << 8) | low
    return value - 65536 if value > 32767 else value

def read_all():
    d = bus.read_i2c_block_data(ADDR, ACCEL_XOUT_H, 14)
    ax = to_signed(d[0], d[1]) / ACCEL_SCALE
    ay = to_signed(d[2], d[3]) / ACCEL_SCALE
    az = to_signed(d[4], d[5]) / ACCEL_SCALE
    temp = to_signed(d[6], d[7]) / 340.0 + 36.53
    gx = to_signed(d[8], d[9]) / GYRO_SCALE
    gy = to_signed(d[10], d[11]) / GYRO_SCALE
    gz = to_signed(d[12], d[13]) / GYRO_SCALE
    return ax, ay, az, gx, gy, gz, temp

# Gyro bias calibration: keep the sensor still for ~2 seconds
N = 200
bias = [0.0, 0.0, 0.0]
for _ in range(N):
    _, _, _, gx, gy, gz, _ = read_all()
    bias[0] += gx; bias[1] += gy; bias[2] += gz
    time.sleep(0.01)
bias = [b / N for b in bias]

# Complementary filter for pitch and roll
pitch = roll = 0.0
ALPHA = 0.98
last = time.time()

while True:
    ax, ay, az, gx, gy, gz, temp = read_all()
    gx -= bias[0]; gy -= bias[1]; gz -= bias[2]

    now = time.time()
    dt = now - last
    last = now

    # Angles from gravity (noisy but drift-free)
    accel_roll = math.degrees(math.atan2(ay, az))
    accel_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay**2 + az**2)))

    # Blend with gyro integration (smooth but drifts)
    roll = ALPHA * (roll + gx * dt) + (1 - ALPHA) * accel_roll
    pitch = ALPHA * (pitch + gy * dt) + (1 - ALPHA) * accel_pitch

    print(f"roll {roll:6.1f}°  pitch {pitch:6.1f}°  accel=({ax:.2f},{ay:.2f},{az:.2f})g  temp={temp:.1f}C")
    time.sleep(0.02)