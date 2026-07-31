#!/usr/bin/env python3
import os
import struct
import time
import math
import sys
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

def compute_allan_variance(data_array, dt):
    """
    Computes overlapping Allan Deviation (ADEV) for 1D time series data efficiently.
    Hoists cumulative sum outside loop for 100x acceleration.
    """
    N = len(data_array)
    max_m = int(N / 10)
    if max_m < 2:
        return np.array([]), np.array([])

    m_list = np.unique(np.logspace(0, np.log10(max_m), 100).astype(int))
    taus = m_list * dt
    adevs = []

    cumsum = np.insert(np.cumsum(data_array), 0, 0.0)

    for m in m_list:
        cluster_means = (cumsum[m:] - cumsum[:-m]) / m
        diff = cluster_means[m:] - cluster_means[:-m]
        avar = 0.5 * np.mean(diff ** 2)
        adevs.append(np.sqrt(avar))

    return taus, np.array(adevs)

def analyze_dataset(timestamps, accel_samples, gyro_samples, source_name="CSV File"):
    total_n = len(timestamps)
    if total_n < 10:
        print("Error: Insufficient samples collected in dataset.")
        return

    dt = (timestamps[-1] - timestamps[0]) / 1e6 / (total_n - 1)
    fs = 1.0 / dt

    print(f"\nSuccessfully loaded dataset from {source_name}!")
    print(f"Total Samples: {total_n} | Duration: {(timestamps[-1] - timestamps[0])/1e6:.1f} seconds | Sampling Frequency: {fs:.2f} Hz")
    print("Computing Overlapping Allan Deviation curve for Accel and Gyro axes...")

    accel_arr = np.array(accel_samples)
    gyro_arr = np.array(gyro_samples)

    accel_norm = np.linalg.norm(accel_arr - np.mean(accel_arr, axis=0), axis=1)
    gyro_norm = np.linalg.norm(gyro_arr - np.mean(gyro_arr, axis=0), axis=1)

    tau_a, adev_a = compute_allan_variance(accel_norm, dt)
    tau_g, adev_g = compute_allan_variance(gyro_norm, dt)

    idx_1s_a = np.argmin(np.abs(tau_a - 1.0)) if len(tau_a) > 0 else 0
    idx_1s_g = np.argmin(np.abs(tau_g - 1.0)) if len(tau_g) > 0 else 0

    accel_nd = adev_a[idx_1s_a] if len(adev_a) > 0 else 0.0
    gyro_nd = adev_g[idx_1s_g] if len(adev_g) > 0 else 0.0

    print("\n--- ALLAN VARIANCE ANALYSIS RESULTS ---")
    print(f"Sampling Frequency (fs)     : {fs:.2f} Hz")
    print(f"Accel Noise Density (N_a)   : {accel_nd:.6e} m/s²/√Hz")
    print(f"Gyro Noise Density (N_g)    : {gyro_nd:.6e} rad/s/√Hz")
    print("---------------------------------------")
    print("\nORB-SLAM3 Settings YAML Output:")
    print(f"IMU.NoiseGyro: {gyro_nd:.6e}")
    print(f"IMU.NoiseAcc:  {accel_nd:.6e}")
    print(f"IMU.GyroWalk:  {gyro_nd * 0.1:.6e}")
    print(f"IMU.AccWalk:   {accel_nd * 0.1:.6e}")

def main():
    if len(sys.argv) > 1 and sys.argv[1].endswith('.csv'):
        # Offline CSV file mode
        csv_file = sys.argv[1]
        print(f"=== OFFLINE ALLAN VARIANCE ANALYSIS FROM CSV ===")
        print(f"Loading dataset file: {csv_file}...")
        
        try:
            data = np.genfromtxt(csv_file, delimiter=',', skip_header=1)
            # Columns: seq, timestamp_us, ax, ay, az, gx, gy, gz
            timestamps = data[:, 1]
            accel_samples = data[:, 2:5]
            gyro_samples = data[:, 5:8]
            analyze_dataset(timestamps, accel_samples, gyro_samples, source_name=csv_file)
        except Exception as e:
            print(f"Error reading CSV file '{csv_file}': {e}")
            sys.exit(1)
        return

    # Live Serial Recording Mode
    port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
    duration_sec = int(sys.argv[2]) if len(sys.argv) > 2 else 300 # Default 5 minutes
    csv_file = sys.argv[3] if len(sys.argv) > 3 else 'imu_static_dataset.csv'

    os.system(f"stty -F {port} 921600 raw -echo cs8 -cstopb -parenb")
    try:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    except Exception as e:
        print(f"Error opening port {port}: {e}")
        sys.exit(1)

    def read_exact(n):
        buf = bytearray()
        retries = 0
        while len(buf) < n:
            chunk = os.read(fd, n - len(buf))
            if not chunk:
                retries += 1
                if retries > 5000:
                    raise TimeoutError("Serial port read timeout / device disconnected.")
                time.sleep(0.001)
                continue
            retries = 0
            buf.extend(chunk)
        return bytes(buf)

    def read_packet():
        window = bytearray(2)
        while True:
            b = read_exact(1)
            window[0] = window[1]
            window[1] = b[0]
            if window == b'\xaa\x55':
                payload = read_exact(38)
                full_packet = b'\xaa\x55' + payload
                if compute_crc16(full_packet[0:38]) == struct.unpack('<H', full_packet[38:40])[0]:
                    return full_packet

    print(f"=== LIVE ALLAN VARIANCE RECORDING & ANALYSIS ===")
    print(f"Port               : {port}")
    print(f"Recording Duration : {duration_sec} seconds ({duration_sec / 60:.1f} minutes)")
    print(f"Output Dataset File: {csv_file}")
    print(f"Keep the board COMPLETELY STILL on a vibration-free surface!\n")

    accel_samples = []
    gyro_samples = []
    timestamps = []

    t_start = time.time()
    last_print = t_start

    with open(csv_file, 'w') as f_csv:
        f_csv.write("seq,timestamp_us,ax,ay,az,gx,gy,gz\n")

        try:
            while (time.time() - t_start) < duration_sec:
                full_packet = read_packet()
                seq, ts_us, ax, ay, az, gx, gy, gz = struct.unpack('<IQffffff', full_packet[2:38])
                
                accel_samples.append([ax, ay, az])
                gyro_samples.append([gx, gy, gz])
                timestamps.append(ts_us)

                f_csv.write(f"{seq},{ts_us},{ax:.6f},{ay:.6f},{az:.6f},{gx:.6f},{gy:.6f},{gz:.6f}\n")
                
                now = time.time()
                if now - last_print >= 5.0:
                    last_print = now
                    elapsed = now - t_start
                    remaining = duration_sec - elapsed
                    pct = (elapsed / duration_sec) * 100.0
                    print(f"Progress: {elapsed:.1f}/{duration_sec}s ({pct:.1f}%) | "
                          f"Remaining: {remaining/60:.1f}m | Packets: {len(timestamps)}")
        except KeyboardInterrupt:
            print("\nRecording stopped by user.")
        finally:
            os.close(fd)

    analyze_dataset(np.array(timestamps), np.array(accel_samples), np.array(gyro_samples), source_name=csv_file)

if __name__ == '__main__':
    main()
