#!/usr/bin/env python3
"""Record stationary IMU data over UART (V2 protocol) and run Allan-variance
noise-density calibration in one shot.

USAGE (from the repo root, inside `nix develop`):

    python imu-calib/record_and_calibrate.py [PORT] [DURATION_SEC] [CSV_OUT]

Defaults:
    PORT         /dev/ttyUSB0
    DURATION_SEC 60          (1 minute)
    CSV_OUT      imu_static_dataset.csv

Example (1 minute on the CP2102 UART):
    python imu-calib/record_and_calibrate.py /dev/ttyUSB0 60

Keep the board COMPLETELY STILL on a vibration-free surface for the whole run.
The script waits for valid CRC-checked V2 SAMPLE frames, writes them to CSV,
then prints per-axis noise density and an ORB-SLAM3 config block.
"""
import os
import select
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

# ── Make the repo's host/ package and this dir importable regardless of CWD ──
_REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_REPO_ROOT))

from host.imu_protocol import (  # noqa: E402
    FRAME_LEN,
    SYNC_WORD,
    FrameType,
    crc16_ccitt,
    decode_frame,
)


# ─────────────────────────── Allan variance math ───────────────────────────
def compute_allan_deviation(series: np.ndarray, dt: float):
    """Overlapping Allan deviation for a 1-D time series sampled at `dt`."""
    n = len(series)
    max_m = n // 10
    if max_m < 2:
        return np.array([]), np.array([])

    m_list = np.unique(np.logspace(0, np.log10(max_m), 100).astype(int))
    taus = m_list * dt
    adevs = []
    cumsum = np.insert(np.cumsum(series), 0, 0.0)
    for m in m_list:
        cluster_means = (cumsum[m:] - cumsum[:-m]) / m
        diff = cluster_means[m:] - cluster_means[:-m]
        avar = 0.5 * np.mean(diff**2)
        adevs.append(np.sqrt(avar))
    return taus, np.array(adevs)


def analyze(timestamps_us, accel, gyro, source):
    n = len(timestamps_us)
    if n < 100:
        print(f"ERROR: only {n} samples — need a longer, stiller capture.")
        return

    dt = (timestamps_us[-1] - timestamps_us[0]) / 1e6 / (n - 1)
    fs = 1.0 / dt
    dur = (timestamps_us[-1] - timestamps_us[0]) / 1e6

    print("\n" + "=" * 60)
    print(f"Dataset: {source}")
    print(f"Samples: {n} | Duration: {dur:.1f} s | Rate: {fs:.2f} Hz")
    print("=" * 60)

    # Noise density (N) = Allan deviation at tau = 1 s.
    nd_a, nd_g = [], []
    for axis in range(3):
        ta, aa = compute_allan_deviation(accel[:, axis], dt)
        tg, ag = compute_allan_deviation(gyro[:, axis], dt)
        nd_a.append(aa[np.argmin(np.abs(ta - 1.0))] if len(ta) else 0.0)
        nd_g.append(ag[np.argmin(np.abs(tg - 1.0))] if len(tg) else 0.0)
    nd_a, nd_g = np.array(nd_a), np.array(nd_g)
    a_mean, g_mean = nd_a.mean(), nd_g.mean()

    print("\n--- PER-AXIS NOISE DENSITY (Allan deviation @ tau=1s) ---")
    print(f"Accel X/Y/Z : {nd_a[0]:.6e} / {nd_a[1]:.6e} / {nd_a[2]:.6e} m/s²/√Hz")
    print(f"  --> mean  : {a_mean:.6e} m/s²/√Hz")
    print(f"Gyro  X/Y/Z : {nd_g[0]:.6e} / {nd_g[1]:.6e} / {nd_g[2]:.6e} rad/s/√Hz")
    print(f"  --> mean  : {g_mean:.6e} rad/s/√Hz")

    print("\n--- DATASHEET COMPARISON (ICM-42670-P, 9-IMU array) ---")
    print("  1x accel ND : 9.80665e-04 m/s²/√Hz (100 µg/√Hz)")
    print(f"  array/√9    : {9.80665e-04 / 3.0:.6e} m/s²/√Hz")
    print(f"  measured    : {a_mean:.6e} m/s²/√Hz")
    print("  1x gyro  ND : 1.221700e-04 rad/s/√Hz (0.007 dps/√Hz)")
    print(f"  array/√9    : {1.221700e-04 / 3.0:.6e} rad/s/√Hz")
    print(f"  measured    : {g_mean:.6e} rad/s/√Hz")

    print("\n--- ORB-SLAM3 CONFIG (.yaml) ---")
    print(f"IMU.Frequency: {fs:.1f}")
    print(f"IMU.NoiseGyro: {g_mean:.6e}")
    print(f"IMU.NoiseAcc:  {a_mean:.6e}")
    print(f"IMU.GyroWalk:  {g_mean * 0.1:.6e}")
    print(f"IMU.AccWalk:   {a_mean * 0.1:.6e}")


# ─────────────────────────────── Recording ─────────────────────────────────
def configure_uart(port: str):
    """Set raw 921600 8N1 for a real UART. Skip for USB CDC (ttyACM)."""
    if "ttyACM" in port:
        return
    subprocess.run(
        ["stty", "-F", port, "921600", "raw", "-echo", "cs8", "-cstopb", "-parenb"],
        check=True,
    )


def record(port: str, duration_sec: float) -> bytes:
    configure_uart(port)
    flags = os.O_RDONLY | os.O_NONBLOCK
    if hasattr(os, "O_NOCTTY"):
        flags |= os.O_NOCTTY
    fd = os.open(port, flags)
    chunks = []
    deadline = time.monotonic() + duration_sec
    last_print = time.monotonic()
    try:
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            readable, _, _ = select.select([fd], [], [], min(remaining, 1.0))
            if readable:
                try:
                    chunk = os.read(fd, 65536)
                except BlockingIOError:
                    continue
                if chunk:
                    chunks.append(chunk)
            now = time.monotonic()
            if now - last_print >= 5.0:
                elapsed = duration_sec - (deadline - now)
                total = sum(len(c) for c in chunks)
                print(
                    f"  recording {elapsed:5.1f}/{duration_sec:.0f}s  "
                    f"({total} bytes, ~{total // FRAME_LEN} frames)"
                )
                last_print = now
    finally:
        os.close(fd)
    return b"".join(chunks)


def parse_frames(raw: bytes):
    """Extract CRC-valid V2 SAMPLE frames from a raw byte stream."""
    ts, accel, gyro = [], [], []
    dropped = 0
    i = 0
    n = len(raw)
    while i + FRAME_LEN <= n:
        if raw[i : i + 2] == SYNC_WORD:
            fb = raw[i : i + FRAME_LEN]
            if crc16_ccitt(fb[:-2]) == int.from_bytes(fb[-2:], "little"):
                frame = decode_frame(fb)
                if frame and frame["frame_type"] == FrameType.SAMPLE:
                    ts.append(frame["event_timestamp_us"])
                    accel.append(frame["accel_mps2"])
                    gyro.append(frame["gyro_rps"])
                i += FRAME_LEN
                continue
            dropped += 1
        i += 1
    return (
        np.array(ts, dtype=np.float64),
        np.array(accel, dtype=np.float64),
        np.array(gyro, dtype=np.float64),
        dropped,
    )


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
    csv_out = sys.argv[3] if len(sys.argv) > 3 else "imu_static_dataset.csv"

    print("=== RECORD + ALLAN VARIANCE CALIBRATION (V2 protocol) ===")
    print(f"Port     : {port}")
    print(f"Duration : {duration:.0f} s ({duration / 60:.1f} min)")
    print(f"CSV out  : {csv_out}")
    print("Keep the board COMPLETELY STILL on a vibration-free surface!\n")

    raw = record(port, duration)
    print(f"\nCaptured {len(raw)} bytes.")

    ts, accel, gyro, dropped = parse_frames(raw)
    print(f"Valid SAMPLE frames: {len(ts)} (dropped/misaligned: {dropped})")

    if len(ts) == 0:
        print("ERROR: no valid frames. Is the board flashed with the UART build "
              "and streaming? Check the port and permissions (chmod 0666).")
        sys.exit(1)

    with open(csv_out, "w") as f:
        f.write("seq,timestamp_us,ax,ay,az,gx,gy,gz\n")
        for k in range(len(ts)):
            a, g = accel[k], gyro[k]
            f.write(
                f"{k},{int(ts[k])},{a[0]:.6f},{a[1]:.6f},{a[2]:.6f},"
                f"{g[0]:.6f},{g[1]:.6f},{g[2]:.6f}\n"
            )
    print(f"Wrote CSV: {csv_out}")

    analyze(ts, accel, gyro, csv_out)


if __name__ == "__main__":
    main()
