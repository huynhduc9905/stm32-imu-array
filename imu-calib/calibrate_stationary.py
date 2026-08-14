#!/usr/bin/env python3
"""Stationary bias and noise calibration for STM32 IMU Array (V2 Protocol).

Decodes 70-byte fail-closed V2 frames over UART, performs stationarity qualification
(verifying that the sensor board was not bumped or moved during capture), computes
per-axis static bias offsets and noise densities, and prints recommended ORB-SLAM3
configuration.

USAGE:
    python imu-calib/calibrate_stationary.py [PORT] [SAMPLE_COUNT]

Defaults:
    PORT          /dev/ttyUSB0
    SAMPLE_COUNT  2400  (~3.0 seconds at 800 Hz)
"""

import argparse
import math
import os
import select
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

# Make the repo root importable
_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from host.imu_protocol import (
    FRAME_LEN,
    SYNC_WORD,
    FrameType,
    crc16_ccitt,
    decode_frame,
)


def configure_uart(port: str) -> None:
    """Set raw 921600 8N1 for hardware UART. Skip for USB CDC ACM (ttyACM)."""
    if "ttyACM" in port:
        return
    try:
        subprocess.run(
            ["stty", "-F", port, "921600", "raw", "-echo", "cs8", "-cstopb", "-parenb"],
            check=True,
            capture_output=True,
        )
    except Exception:
        # Non-fatal if port doesn't support stty (e.g. mock or non-standard device)
        pass


def check_stationarity(
    accel: np.ndarray,
    gyro: np.ndarray,
    accel_std_threshold: float = 0.20,  # m/s^2 (individual sensor ~0.01-0.03 m/s^2, 9-array ~0.009 m/s^2)
    gyro_std_threshold: float = 0.05,   # rad/s (~2.8 deg/s)
    max_segment_spike_factor: float = 4.0,
) -> tuple[bool, dict[str, Any]]:
    """Verify that the IMU was stationary during data capture.

    Checks:
    1. Overall standard deviation per axis is within stationary limits.
    2. Segmented variance across time slices does not exhibit sudden spikes
       (e.g., transient table bumps, physical jolts, or vibrations).

    Returns (is_stationary, details_dict).
    """
    n_samples = len(accel)
    if n_samples < 10:
        return False, {
            "is_stationary": False,
            "reason": "Insufficient samples for stationarity check",
            "n_samples": n_samples,
        }

    accel_std = np.std(accel, axis=0)  # [std_x, std_y, std_z]
    gyro_std = np.std(gyro, axis=0)    # [std_x, std_y, std_z]

    accel_exceeded = bool(np.any(accel_std > accel_std_threshold))
    gyro_exceeded = bool(np.any(gyro_std > gyro_std_threshold))

    # Segmented bump / spike detection across 5-10 temporal windows
    num_segments = min(10, max(3, n_samples // 100))
    has_spike = False
    max_spike_ratio = 1.0

    if num_segments >= 3 and n_samples >= 30:
        seg_size = n_samples // num_segments
        seg_accel_vars = []
        seg_gyro_vars = []
        for s in range(num_segments):
            seg_a = accel[s * seg_size : (s + 1) * seg_size]
            seg_g = gyro[s * seg_size : (s + 1) * seg_size]
            seg_accel_vars.append(np.var(seg_a, axis=0))
            seg_gyro_vars.append(np.var(seg_g, axis=0))

        med_a_var = np.median(seg_accel_vars, axis=0) + 1e-12
        med_g_var = np.median(seg_gyro_vars, axis=0) + 1e-12

        max_a_ratio = float(np.max([v / med_a_var for v in seg_accel_vars]))
        max_g_ratio = float(np.max([v / med_g_var for v in seg_gyro_vars]))
        max_spike_ratio = max(max_a_ratio, max_g_ratio)

        if max_spike_ratio > max_segment_spike_factor:
            has_spike = True

    is_stationary = not (accel_exceeded or gyro_exceeded or has_spike)

    details = {
        "is_stationary": is_stationary,
        "accel_std": [float(x) for x in accel_std],
        "gyro_std": [float(x) for x in gyro_std],
        "accel_std_threshold": accel_std_threshold,
        "gyro_std_threshold": gyro_std_threshold,
        "accel_exceeded": accel_exceeded,
        "gyro_exceeded": gyro_exceeded,
        "transient_spike_detected": has_spike,
        "max_spike_ratio": max_spike_ratio,
        "n_samples": n_samples,
    }
    return is_stationary, details


def capture_stationary_samples(
    port: str,
    sample_count: int = 2400,
    timeout_sec: float = 15.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, int]:
    """Stream and decode valid V2 SAMPLE frames over serial.

    Returns (timestamps_us, accel_mps2, gyro_rps, dropped_count).
    """
    configure_uart(port)
    flags = os.O_RDONLY | os.O_NONBLOCK
    if hasattr(os, "O_NOCTTY"):
        flags |= os.O_NOCTTY
    fd = os.open(port, flags)

    raw_buf = bytearray()
    accel_data = []
    gyro_data = []
    ts_data = []
    dropped = 0
    deadline = time.monotonic() + timeout_sec
    last_progress = time.monotonic()

    try:
        while len(accel_data) < sample_count:
            now = time.monotonic()
            if now > deadline:
                break

            readable, _, _ = select.select([fd], [], [], 0.05)
            if readable:
                try:
                    chunk = os.read(fd, 4096)
                    if chunk:
                        raw_buf.extend(chunk)
                except BlockingIOError:
                    continue

            # Parse complete frames from buffer
            while len(raw_buf) >= FRAME_LEN and len(accel_data) < sample_count:
                sync_idx = raw_buf.find(SYNC_WORD)
                if sync_idx == -1:
                    raw_buf.clear()
                    break
                if sync_idx > 0:
                    dropped += sync_idx
                    del raw_buf[:sync_idx]

                if len(raw_buf) < FRAME_LEN:
                    break

                packet = bytes(raw_buf[:FRAME_LEN])
                expected_crc = crc16_ccitt(packet[:68])
                actual_crc = int.from_bytes(packet[68:70], "little")

                if expected_crc == actual_crc:
                    frame = decode_frame(packet)
                    if frame is not None and frame["frame_type"] == FrameType.SAMPLE:
                        accel_data.append(frame["accel_mps2"])
                        gyro_data.append(frame["gyro_rps"])
                        ts_data.append(frame["event_timestamp_us"])
                    del raw_buf[:FRAME_LEN]
                else:
                    dropped += 1
                    del raw_buf[:1]

            if now - last_progress >= 1.0:
                print(f"  Collected {len(accel_data)}/{sample_count} samples...")
                last_progress = now

    finally:
        os.close(fd)

    return (
        np.array(ts_data, dtype=np.float64),
        np.array(accel_data, dtype=np.float64),
        np.array(gyro_data, dtype=np.float64),
        dropped,
    )


def compute_stationary_calibration(
    timestamps_us: np.ndarray,
    accel: np.ndarray,
    gyro: np.ndarray,
    nominal_fs: float = 800.0,
) -> dict[str, Any]:
    """Compute static biases, empirical noise floors, and stationarity status."""
    n_samples = len(accel)
    if n_samples < 2:
        raise ValueError(f"Insufficient samples for calibration: {n_samples}")

    # Determine sample rate
    if len(timestamps_us) >= 2 and (timestamps_us[-1] - timestamps_us[0]) > 0:
        dt = (timestamps_us[-1] - timestamps_us[0]) / 1e6 / (n_samples - 1)
        fs = 1.0 / dt
    else:
        fs = nominal_fs
        dt = 1.0 / fs

    # Static means (Bias)
    ax_mean, ay_mean, az_mean = np.mean(accel, axis=0)
    gx_mean, gy_mean, gz_mean = np.mean(gyro, axis=0)

    # Standard deviations (Noise floor)
    ax_std, ay_std, az_std = np.std(accel, axis=0)
    gx_std, gy_std, gz_std = np.std(gyro, axis=0)

    # Noise density = std / sqrt(freq)
    sqrt_fs = math.sqrt(fs)
    nd_ax = ax_std / sqrt_fs
    nd_ay = ay_std / sqrt_fs
    nd_az = az_std / sqrt_fs
    nd_a_mean = (nd_ax + nd_ay + nd_az) / 3.0

    nd_gx = gx_std / sqrt_fs
    nd_gy = gy_std / sqrt_fs
    nd_gz = gz_std / sqrt_fs
    nd_g_mean = (nd_gx + nd_gy + nd_gz) / 3.0

    # Stationarity qualification
    is_stationary, stationarity_details = check_stationarity(accel, gyro)

    # Continuous random walk priors (approx bias instability scale)
    # Using IEEE Std 952 bias instability approximation from short stationary series
    # B ≈ std / sqrt(N_eff)
    gyro_walk = nd_g_mean * 0.1  # Initial SLAM prior
    acc_walk = nd_a_mean * 0.1

    return {
        "sample_count": n_samples,
        "sample_rate_hz": float(fs),
        "duration_sec": float((n_samples - 1) * dt),
        "stationarity": stationarity_details,
        "is_stationary": is_stationary,
        "static_bias": {
            "accel_mps2": [float(ax_mean), float(ay_mean), float(az_mean)],
            "gyro_rps": [float(gx_mean), float(gy_mean), float(gz_mean)],
        },
        "discrete_std": {
            "accel_mps2": [float(ax_std), float(ay_std), float(az_std)],
            "gyro_rps": [float(gx_std), float(gy_std), float(gz_std)],
        },
        "noise_density": {
            "accel_mps2_sqrt_hz": {
                "x": float(nd_ax),
                "y": float(nd_ay),
                "z": float(nd_az),
                "axes": [float(nd_ax), float(nd_ay), float(nd_az)],
                "mean": float(nd_a_mean),
            },
            "gyro_rad_s_sqrt_hz": {
                "x": float(nd_gx),
                "y": float(nd_gy),
                "z": float(nd_gz),
                "axes": [float(nd_gx), float(nd_gy), float(nd_gz)],
                "mean": float(nd_g_mean),
            },
        },
        "slam_config": {
            "frequency": float(fs),
            "noise_gyro": float(nd_g_mean),
            "noise_acc": float(nd_a_mean),
            "gyro_walk": float(gyro_walk),
            "acc_walk": float(acc_walk),
        },
    }


def print_report(res: dict[str, Any]) -> None:
    """Print stationary calibration and stationarity report."""
    sb = res["static_bias"]
    nd = res["noise_density"]
    stat = res["stationarity"]

    print("\n" + "=" * 60)
    print("=== 9-IMU ARRAY STATIONARY BIAS & NOISE CALIBRATION (V2) ===")
    print("=" * 60)
    print(f"Samples  : {res['sample_count']}")
    print(f"Rate     : {res['sample_rate_hz']:.2f} Hz")
    print(f"Duration : {res['duration_sec']:.2f} s")

    print("\n--- STATIONARITY CHECK ---")
    if res["is_stationary"]:
        print("  Status: PASSED (Board was completely stationary)")
        print(f"  Accel std (X/Y/Z) : {stat['accel_std'][0]:.6f} / {stat['accel_std'][1]:.6f} / {stat['accel_std'][2]:.6f} m/s² (Limit: {stat['accel_std_threshold']} m/s²)")
        print(f"  Gyro  std (X/Y/Z) : {stat['gyro_std'][0]:.6f} / {stat['gyro_std'][1]:.6f} / {stat['gyro_std'][2]:.6f} rad/s (Limit: {stat['gyro_std_threshold']} rad/s)")
    else:
        print("  Status: FAILED - UNSTATIONARY MOTION / BUMP DETECTED!")
        if stat.get("accel_exceeded"):
            print(f"  [!] Accel standard deviation exceeded threshold: {stat['accel_std']}")
        if stat.get("gyro_exceeded"):
            print(f"  [!] Gyro standard deviation exceeded threshold: {stat['gyro_std']}")
        if stat.get("transient_spike_detected"):
            print(f"  [!] Transient bump / spike detected (ratio: {stat.get('max_spike_ratio', 0.0):.1f}x)")
        print("  WARNING: Calibration values may be corrupted by physical movement.")

    print("\n--- STATIC BIAS & OFFSETS ---")
    print("Static Gyro Bias (Offset):")
    print(f"  Gx: {sb['gyro_rps'][0]:+.6f} rad/s")
    print(f"  Gy: {sb['gyro_rps'][1]:+.6f} rad/s")
    print(f"  Gz: {sb['gyro_rps'][2]:+.6f} rad/s")
    print("Static Accel Readings (Gravity + Bias):")
    print(f"  Ax: {sb['accel_mps2'][0]:+.6f} m/s²")
    print(f"  Ay: {sb['accel_mps2'][1]:+.6f} m/s²")
    print(f"  Az: {sb['accel_mps2'][2]:+.6f} m/s² (Target 1g = +9.80665 m/s²)")

    print("\n--- EMPIRICAL NOISE DENSITY ---")
    print(f"Accel X/Y/Z : {nd['accel_mps2_sqrt_hz']['x']:.6e} / {nd['accel_mps2_sqrt_hz']['y']:.6e} / {nd['accel_mps2_sqrt_hz']['z']:.6e} m/s²/√Hz")
    print(f"  --> mean  : {nd['accel_mps2_sqrt_hz']['mean']:.6e} m/s²/√Hz")
    print(f"Gyro  X/Y/Z : {nd['gyro_rad_s_sqrt_hz']['x']:.6e} / {nd['gyro_rad_s_sqrt_hz']['y']:.6e} / {nd['gyro_rad_s_sqrt_hz']['z']:.6e} rad/s/√Hz")
    print(f"  --> mean  : {nd['gyro_rad_s_sqrt_hz']['mean']:.6e} rad/s/√Hz")

    slam = res["slam_config"]
    print("\n--- ORB-SLAM3 YAML RECOMMENDED VALUES ---")
    print(f"IMU.Frequency: {slam['frequency']:.1f}")
    print(f"IMU.NoiseGyro: {slam['noise_gyro']:.6e}")
    print(f"IMU.NoiseAcc:  {slam['noise_acc']:.6e}")
    print(f"IMU.GyroWalk:  {slam['gyro_walk']:.6e}")
    print(f"IMU.AccWalk:   {slam['acc_walk']:.6e}")
    print("---------------------------------------")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Stationary bias and noise calibration for STM32 IMU Array (V2 Protocol)."
    )
    parser.add_argument("port", nargs="?", default="/dev/ttyUSB0", help="Serial port path (default: /dev/ttyUSB0)")
    parser.add_argument("samples", nargs="?", type=int, default=2400, help="Number of samples to capture (default: 2400, ~3s)")
    parser.add_argument("--timeout", type=float, default=15.0, help="Capture timeout in seconds (default: 15.0)")

    args = parser.parse_args()

    print("=== 9-IMU ARRAY STATIONARY BIAS & NOISE CALIBRATION (V2) ===")
    print(f"Port         : {args.port}")
    print(f"Sample count : {args.samples} (~{args.samples / 800.0:.1f} s at 800 Hz)")
    print("Keep the board COMPLETELY STILL on a flat, vibration-free surface...\n")

    ts, accel, gyro, dropped = capture_stationary_samples(
        args.port,
        sample_count=args.samples,
        timeout_sec=args.timeout,
    )

    if len(accel) == 0:
        print("ERROR: No valid V2 frames captured. Check the port connection and baud rate.")
        sys.exit(1)

    print(f"Captured {len(accel)} valid SAMPLE frames (dropped/sync bytes: {dropped}).")
    res = compute_stationary_calibration(ts, accel, gyro)
    print_report(res)


if __name__ == "__main__":
    main()
