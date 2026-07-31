#!/usr/bin/env python3
import os
import struct
import time
import math
import numpy as np

def compute_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= (byte << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

def main():
    port = '/dev/ttyUSB0'
    os.system(f"stty -F {port} 921600 raw -echo cs8 -cstopb -parenb")
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)

    def read_exact(n):
        buf = bytearray()
        while len(buf) < n:
            chunk = os.read(fd, n - len(buf))
            if not chunk:
                time.sleep(0.0001)
                continue
            buf.extend(chunk)
        return bytes(buf)

    sample_count = 2400 # ~3 seconds of data at 800 Hz
    print(f"=== 9-IMU ARRAY STATIONARY BIAS & NOISE CALIBRATION ===")
    print(f"Keep the board completely still on a flat table...")
    print(f"Collecting {sample_count} samples (~3 seconds at 800 Hz)...")

    accel_data = []
    gyro_data = []

    # Sync
    while True:
        if read_exact(1) == b'\xaa' and read_exact(1) == b'\x55':
            read_exact(38)
            break

    for _ in range(sample_count):
        while True:
            if read_exact(1) == b'\xaa' and read_exact(1) == b'\x55':
                payload = read_exact(38)
                full_packet = b'\xaa\x55' + payload
                if compute_crc16(full_packet[0:38]) != struct.unpack('<H', full_packet[38:40])[0]:
                    continue
                seq, ts_us, ax, ay, az, gx, gy, gz = struct.unpack('<IQffffff', full_packet[2:38])
                accel_data.append([ax, ay, az])
                gyro_data.append([gx, gy, gz])
                break

    os.close(fd)

    accel = np.array(accel_data)
    gyro = np.array(gyro_data)

    # Compute Static Means (Bias)
    ax_mean, ay_mean, az_mean = np.mean(accel, axis=0)
    gx_mean, gy_mean, gz_mean = np.mean(gyro, axis=0)

    # Compute Standard Deviations (Noise)
    ax_std, ay_std, az_std = np.std(accel, axis=0)
    gx_std, gy_std, gz_std = np.std(gyro, axis=0)

    # Frequency = 800 Hz, noise density = std / sqrt(freq)
    freq = 800.0
    dt_sqrt = math.sqrt(freq)
    
    accel_nd = (ax_std + ay_std + az_std) / 3.0 / dt_sqrt
    gyro_nd = (gx_std + gy_std + gz_std) / 3.0 / dt_sqrt

    print("\n--- STATIONARY CALIBRATION RESULTS ---")
    print(f"Static Gyro Bias (Offset):")
    print(f"  Gx: {gx_mean:+.6f} rad/s")
    print(f"  Gy: {gy_mean:+.6f} rad/s")
    print(f"  Gz: {gz_mean:+.6f} rad/s")
    print(f"Static Accel Readings (Gravity + Bias):")
    print(f"  Ax: {ax_mean:+.6f} m/s²")
    print(f"  Ay: {ay_mean:+.6f} m/s²")
    print(f"  Az: {az_mean:+.6f} m/s² (Target Gravity = +9.80665 m/s²)")
    print(f"\nEmpirical Noise Floor:")
    print(f"  Accel Noise Density (ND): {accel_nd:.6e} m/s²/√Hz")
    print(f"  Gyro Noise Density (ND) : {gyro_nd:.6e} rad/s/√Hz")
    print("---------------------------------------")
    print("\nORB-SLAM3 YAML Recommended Values:")
    print(f"IMU.NoiseGyro: {gyro_nd:.6e}")
    print(f"IMU.NoiseAcc:  {accel_nd:.6e}")

if __name__ == '__main__':
    main()
