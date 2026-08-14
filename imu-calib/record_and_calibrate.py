#!/usr/bin/env python3
"""Record stationary IMU data over UART (V2 protocol) and compute rigorous
Allan-variance noise modeling and metrology calibration.

Implements IEEE Std 952 Allan Variance Analysis:
1. Slope-constrained (-1/2) linear regression in log-space for Angle/Velocity
   Random Walk (White Noise Density N):
       log10(sigma(tau)) = log10(N) - 0.5 * log10(tau)
       => log10(N) = mean(log10(sigma(tau)) + 0.5 * log10(tau))
       => N = 10^(log10(N))  over tau in [0.01, 0.5] s
2. Bias Instability (B) calculation from Allan deviation curve minimum:
       B = min(sigma(tau)) / sqrt(2 * ln(2) / pi) ≈ min(sigma(tau)) / 0.664282
3. Rate Random Walk (K) fitting if +1/2 slope is observed:
       K = sqrt(3) * 10^(mean(log10(sigma(tau)) - 0.5 * log10(tau)))
4. Anisotropic per-axis and isotropic mean characterization.
5. Stationarity verification to prevent corrupted calibrations from physical bumps.
6. Clean JSON artifact export to `stm32-noise.json` for SLAM/VIO integration.

USAGE:
    python imu-calib/record_and_calibrate.py [PORT] [DURATION_SEC] [CSV_OUT] [JSON_OUT]
    python imu-calib/record_and_calibrate.py --from-csv imu_static_dataset.csv
    python imu-calib/record_and_calibrate.py --synthetic 60

Defaults:
    PORT          /dev/ttyUSB0
    DURATION_SEC  60          (1 minute)
    CSV_OUT       imu_static_dataset.csv
    JSON_OUT      imu-calib/stm32-noise.json
"""

import argparse
import csv
import json
import math
import os
import select
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

# ── Make the repo's host/ package and this dir importable regardless of CWD ──
_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from host.imu_protocol import (  # noqa: E402
    FRAME_LEN,
    SYNC_WORD,
    FrameType,
    crc16_ccitt,
    decode_frame,
)

# Allan Variance constant for Flicker Floor / Bias Instability (IEEE Std 952)
# sqrt(2 * ln(2) / pi)
FLICKER_COEFFICIENT = math.sqrt(2.0 * math.log(2.0) / math.pi)  # ≈ 0.664282453


# ─────────────────────────── Allan variance math ───────────────────────────
def compute_allan_deviation(series: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
    """Compute overlapping Allan deviation for a 1-D time series sampled at `dt`.

    Uses the cumulative-sum optimization for O(N) per cluster size.
    Returns (taus, adevs).
    """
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


def fit_allan_white_noise(
    taus: np.ndarray,
    adevs: np.ndarray,
    tau_min: float = 0.01,
    tau_max: float = 0.5,
) -> float:
    """Fit Random Walk / White Noise Density (N) using slope -1/2 log-regression.

    In the white noise region (tau in [0.01, 0.5] s):
        sigma(tau) = N / sqrt(tau) = N * tau^(-1/2)
        log10(sigma(tau)) = log10(N) - 0.5 * log10(tau)
        log10(N) = mean(log10(sigma(tau)) + 0.5 * log10(tau))
        N = 10^(log10(N))

    This replaces brittle single-point tau=1.0s lookups with a robust regression.
    """
    if len(taus) == 0 or len(adevs) == 0:
        return 0.0

    mask = (taus >= tau_min) & (taus <= tau_max)
    if np.sum(mask) < 2:
        # Fallback for very small or non-standard sampling: use the first valid cluster points
        valid_count = min(len(taus), 10)
        mask = np.zeros(len(taus), dtype=bool)
        mask[:valid_count] = True

    log_taus = np.log10(taus[mask])
    log_adevs = np.log10(adevs[mask])
    log_n = np.mean(log_adevs + 0.5 * log_taus)
    return float(10.0**log_n)


def compute_bias_instability(
    taus: np.ndarray,
    adevs: np.ndarray,
    duration_sec: float,
) -> tuple[float, float, bool]:
    """Compute Bias Instability (B) from the minimum of the Allan deviation curve.

        B = min(sigma(tau)) / sqrt(2 * ln(2) / pi) ≈ min(sigma(tau)) / 0.664282

    If duration < 100s or the minimum occurs at the boundary, `is_resolved` is False,
    indicating that the value represents an empirical upper bound rather than an
    asymptotically resolved flicker floor.

    Returns (bias_instability, tau_at_min, is_resolved).
    """
    if len(adevs) == 0 or len(taus) == 0:
        return 0.0, 0.0, False

    min_idx = int(np.argmin(adevs))
    min_adev = float(adevs[min_idx])
    tau_at_min = float(taus[min_idx])
    bias_instability = min_adev / FLICKER_COEFFICIENT

    # A fully resolved bias instability plateau requires sufficient integration time (>= 100 s)
    # and an interior local minimum (not just the last cluster point).
    is_interior = (min_idx > 0) and (min_idx < len(adevs) - 1)
    is_resolved = bool(duration_sec >= 100.0 and is_interior and tau_at_min >= 1.0)

    return bias_instability, tau_at_min, is_resolved


def fit_rate_random_walk(
    taus: np.ndarray,
    adevs: np.ndarray,
    min_tau: float = 5.0,
) -> tuple[float | None, bool]:
    """Fit Rate Random Walk (K) if a +1/2 slope region is detected at large tau.

        sigma(tau) = K * sqrt(tau / 3) = (K / sqrt(3)) * tau^(1/2)
        log10(sigma(tau)) = log10(K / sqrt(3)) + 0.5 * log10(tau)
        log10(K / sqrt(3)) = log10(sigma(tau)) - 0.5 * log10(tau)
        K = sqrt(3) * 10^(mean(log10(sigma(tau)) - 0.5 * log10(tau)))

    Returns (K, detected).
    """
    if len(taus) < 10:
        return None, False

    min_idx = int(np.argmin(adevs))
    # Check if there are points past the minimum with positive slope
    if min_idx >= len(taus) - 4:
        return None, False

    tail_taus = taus[min_idx:]
    tail_adevs = adevs[min_idx:]

    mask = tail_taus >= min_tau
    if np.sum(mask) < 3:
        return None, False

    t_subset = tail_taus[mask]
    a_subset = tail_adevs[mask]

    # Verify positive empirical slope
    slope, _ = np.polyfit(np.log10(t_subset), np.log10(a_subset), 1)
    if slope < 0.2:  # Expected ~0.5
        return None, False

    log_k_over_sqrt3 = np.mean(np.log10(a_subset) - 0.5 * np.log10(t_subset))
    k = math.sqrt(3.0) * (10.0**log_k_over_sqrt3)
    return float(k), True


# ─────────────────────────── Stationarity check ───────────────────────────
def check_stationarity(
    accel: np.ndarray,
    gyro: np.ndarray,
    accel_std_threshold: float = 0.20,
    gyro_std_threshold: float = 0.05,
    max_segment_spike_factor: float = 4.0,
) -> tuple[bool, dict[str, Any]]:
    """Verify that the IMU was stationary during data capture."""
    n_samples = len(accel)
    if n_samples < 10:
        return False, {
            "is_stationary": False,
            "reason": "Insufficient samples for stationarity check",
            "n_samples": n_samples,
        }

    accel_std = np.std(accel, axis=0)
    gyro_std = np.std(gyro, axis=0)

    accel_exceeded = bool(np.any(accel_std > accel_std_threshold))
    gyro_exceeded = bool(np.any(gyro_std > gyro_std_threshold))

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


# ────────────────────── Full Noise Modeling & Parameter Estimation ─────────────
def compute_noise_parameters(
    timestamps_us: np.ndarray,
    accel: np.ndarray,
    gyro: np.ndarray,
) -> dict[str, Any]:
    """Compute Allan deviation, fitted noise densities, bias instability,
    discrete std, and static biases for 3-axis accelerometer and gyroscope."""
    n = len(timestamps_us)
    if n < 100:
        raise ValueError(f"Insufficient samples for Allan variance: {n} (need >= 100)")

    dt = (timestamps_us[-1] - timestamps_us[0]) / 1e6 / (n - 1)
    fs = 1.0 / dt
    duration = (timestamps_us[-1] - timestamps_us[0]) / 1e6

    # Stationarity qualification
    is_stat, stat_details = check_stationarity(accel, gyro)

    # Static means (biases) and discrete std
    ax_mean, ay_mean, az_mean = np.mean(accel, axis=0)
    gx_mean, gy_mean, gz_mean = np.mean(gyro, axis=0)

    ax_std, ay_std, az_std = np.std(accel, axis=0)
    gx_std, gy_std, gz_std = np.std(gyro, axis=0)

    # Allan variance analysis per axis
    nd_a, bi_a, tau_bi_a, res_bi_a, k_a = [], [], [], [], []
    nd_g, bi_g, tau_bi_g, res_bi_g, k_g = [], [], [], [], []
    allan_curves = {"accel": [], "gyro": []}

    for axis in range(3):
        # Accel
        ta, aa = compute_allan_deviation(accel[:, axis], dt)
        na = fit_allan_white_noise(ta, aa, tau_min=0.01, tau_max=0.5)
        ba, tau_ba, res_ba = compute_bias_instability(ta, aa, duration)
        ka, ka_detected = fit_rate_random_walk(ta, aa)

        nd_a.append(na)
        bi_a.append(ba)
        tau_bi_a.append(tau_ba)
        res_bi_a.append(res_ba)
        k_a.append(ka)
        allan_curves["accel"].append({"taus": ta.tolist(), "adevs": aa.tolist()})

        # Gyro
        tg, ag = compute_allan_deviation(gyro[:, axis], dt)
        ng = fit_allan_white_noise(tg, ag, tau_min=0.01, tau_max=0.5)
        bg, tau_bg, res_bg = compute_bias_instability(tg, ag, duration)
        kg, kg_detected = fit_rate_random_walk(tg, ag)

        nd_g.append(ng)
        bi_g.append(bg)
        tau_bi_g.append(tau_bg)
        res_bi_g.append(res_bg)
        k_g.append(kg)
        allan_curves["gyro"].append({"taus": tg.tolist(), "adevs": ag.tolist()})

    nd_a = np.array(nd_a)
    nd_g = np.array(nd_g)
    bi_a = np.array(bi_a)
    bi_g = np.array(bi_g)

    a_mean_nd = float(nd_a.mean())
    g_mean_nd = float(nd_g.mean())
    a_mean_bi = float(bi_a.mean())
    g_mean_bi = float(bi_g.mean())

    # Grounded SLAM continuous random walk priors
    # If Rate Random Walk K is resolved, use it; otherwise use continuous bias random walk
    # derived from bias instability: sigma_b ≈ B * sqrt(2*ln(2)/pi) = min(sigma(tau))
    # This avoids arbitrary ungrounded multipliers.
    if any(k is not None for k in k_g):
        valid_kg = [k for k in k_g if k is not None]
        gyro_walk = float(np.mean(valid_kg))
    else:
        # Continuous bias instability prior (standard VIO practice for stationary models)
        gyro_walk = float(g_mean_bi * FLICKER_COEFFICIENT)

    if any(k is not None for k in k_a):
        valid_ka = [k for k in k_a if k is not None]
        acc_walk = float(np.mean(valid_ka))
    else:
        acc_walk = float(a_mean_bi * FLICKER_COEFFICIENT)

    return {
        "sample_count": n,
        "sample_rate_hz": float(fs),
        "duration_sec": float(duration),
        "stationarity": stat_details,
        "is_stationary": is_stat,
        "accel_noise_density_mps2_sqrt_hz": {
            "x": float(nd_a[0]),
            "y": float(nd_a[1]),
            "z": float(nd_a[2]),
            "axes": [float(nd_a[0]), float(nd_a[1]), float(nd_a[2])],
            "mean": a_mean_nd,
        },
        "gyro_noise_density_rad_s_sqrt_hz": {
            "x": float(nd_g[0]),
            "y": float(nd_g[1]),
            "z": float(nd_g[2]),
            "axes": [float(nd_g[0]), float(nd_g[1]), float(nd_g[2])],
            "mean": g_mean_nd,
        },
        "accel_bias_instability_mps2": [float(bi_a[0]), float(bi_a[1]), float(bi_a[2])],
        "gyro_bias_instability_rad_s": [float(bi_g[0]), float(bi_g[1]), float(bi_g[2])],
        "accel_bias_instability_details": {
            "values": [float(bi_a[0]), float(bi_a[1]), float(bi_a[2])],
            "mean": a_mean_bi,
            "tau_at_min": tau_bi_a,
            "is_resolved": res_bi_a,
        },
        "gyro_bias_instability_details": {
            "values": [float(bi_g[0]), float(bi_g[1]), float(bi_g[2])],
            "mean": g_mean_bi,
            "tau_at_min": tau_bi_g,
            "is_resolved": res_bi_g,
        },
        "accel_discrete_std_mps2": [float(ax_std), float(ay_std), float(az_std)],
        "gyro_discrete_std_rad_s": [float(gx_std), float(gy_std), float(gz_std)],
        "static_bias": {
            "accel_mps2": [float(ax_mean), float(ay_mean), float(az_mean)],
            "gyro_rps": [float(gx_mean), float(gy_mean), float(gz_mean)],
        },
        "slam_config": {
            "frequency": float(fs),
            "noise_gyro": float(g_mean_nd),
            "noise_acc": float(a_mean_nd),
            "gyro_walk": float(gyro_walk),
            "acc_walk": float(acc_walk),
        },
        "allan_curves": allan_curves,
    }


def export_noise_json(params: dict[str, Any], json_path: Path) -> None:
    """Export noise parameters to stm32-noise.json conforming to Schema V2."""
    json_path.parent.mkdir(parents=True, exist_ok=True)
    out_obj = {
        "schema_version": 2,
        "imu_id": "stm32-imu-array",
        "sample_rate_hz": round(params["sample_rate_hz"], 4),
        "accel_noise_density_mps2_sqrt_hz": params["accel_noise_density_mps2_sqrt_hz"],
        "gyro_noise_density_rad_s_sqrt_hz": params["gyro_noise_density_rad_s_sqrt_hz"],
        "accel_bias_instability_mps2": params["accel_bias_instability_mps2"],
        "gyro_bias_instability_rad_s": params["gyro_bias_instability_rad_s"],
        "accel_discrete_std_mps2": params["accel_discrete_std_mps2"],
        "gyro_discrete_std_rad_s": params["gyro_discrete_std_rad_s"],
        "static_bias": params["static_bias"],
    }
    with open(json_path, "w") as f:
        json.dump(out_obj, f, indent=2)
        f.write("\n")
    print(f"Exported noise parameter JSON: {json_path}")


def analyze(
    timestamps_us: np.ndarray,
    accel: np.ndarray,
    gyro: np.ndarray,
    source: str,
    json_out: str | Path | None = None,
) -> dict[str, Any]:
    """Run full Allan variance analysis, print terminal breakdown, and optionally export JSON."""
    params = compute_noise_parameters(timestamps_us, accel, gyro)

    n = params["sample_count"]
    dur = params["duration_sec"]
    fs = params["sample_rate_hz"]
    nd_a = params["accel_noise_density_mps2_sqrt_hz"]
    nd_g = params["gyro_noise_density_rad_s_sqrt_hz"]
    bi_a = params["accel_bias_instability_details"]
    bi_g = params["gyro_bias_instability_details"]
    sb = params["static_bias"]
    stat = params["stationarity"]

    print("\n" + "=" * 60)
    print(f"Dataset  : {source}")
    print(f"Samples  : {n} | Duration: {dur:.1f} s | Rate: {fs:.2f} Hz")
    print("=" * 60)

    print("\n--- STATIONARITY CHECK ---")
    if params["is_stationary"]:
        print("  Status: PASSED (Board was completely stationary)")
        print(f"  Accel Std (X/Y/Z) : {stat['accel_std'][0]:.6f} / {stat['accel_std'][1]:.6f} / {stat['accel_std'][2]:.6f} m/s²")
        print(f"  Gyro  Std (X/Y/Z) : {stat['gyro_std'][0]:.6f} / {stat['gyro_std'][1]:.6f} / {stat['gyro_std'][2]:.6f} rad/s")
    else:
        print("  Status: FAILED - Motion or bump detected!")
        if stat.get("accel_exceeded"):
            print(f"  [!] Accel standard deviation exceeded threshold: {stat['accel_std']}")
        if stat.get("gyro_exceeded"):
            print(f"  [!] Gyro standard deviation exceeded threshold: {stat['gyro_std']}")
        if stat.get("transient_spike_detected"):
            print(f"  [!] Transient bump detected (ratio: {stat.get('max_spike_ratio', 0.0):.1f}x)")

    print("\n--- PER-AXIS NOISE DENSITY (Slope -1/2 Fitted N) ---")
    print(f"Accel X/Y/Z : {nd_a['x']:.6e} / {nd_a['y']:.6e} / {nd_a['z']:.6e} m/s²/√Hz")
    print(f"  --> mean  : {nd_a['mean']:.6e} m/s²/√Hz")
    print(f"Gyro  X/Y/Z : {nd_g['x']:.6e} / {nd_g['y']:.6e} / {nd_g['z']:.6e} rad/s/√Hz")
    print(f"  --> mean  : {nd_g['mean']:.6e} rad/s/√Hz")

    print("\n--- BIAS INSTABILITY (Allan Minimum B = min(sigma) / 0.66428) ---")
    print(f"Accel X/Y/Z : {bi_a['values'][0]:.6e} / {bi_a['values'][1]:.6e} / {bi_a['values'][2]:.6e} m/s²")
    print(f"  --> mean  : {bi_a['mean']:.6e} m/s² (tau_min ≈ {bi_a['tau_at_min'][0]:.2f}s, resolved: {bi_a['is_resolved'][0]})")
    print(f"Gyro  X/Y/Z : {bi_g['values'][0]:.6e} / {bi_g['values'][1]:.6e} / {bi_g['values'][2]:.6e} rad/s")
    print(f"  --> mean  : {bi_g['mean']:.6e} rad/s (tau_min ≈ {bi_g['tau_at_min'][0]:.2f}s, resolved: {bi_g['is_resolved'][0]})")

    print("\n--- DATASHEET COMPARISON (ICM-42670-P, 9-IMU array) ---")
    print("  1x accel ND : 9.80665e-04 m/s²/√Hz (100 µg/√Hz)")
    print(f"  array/√9    : {9.80665e-04 / 3.0:.6e} m/s²/√Hz")
    print(f"  measured    : {nd_a['mean']:.6e} m/s²/√Hz")
    print("  1x gyro  ND : 1.221700e-04 rad/s/√Hz (0.007 dps/√Hz)")
    print(f"  array/√9    : {1.221700e-04 / 3.0:.6e} rad/s/√Hz")
    print(f"  measured    : {nd_g['mean']:.6e} rad/s/√Hz")

    slam = params["slam_config"]
    print("\n--- ORB-SLAM3 CONFIG (.yaml) ---")
    print(f"IMU.Frequency: {slam['frequency']:.1f}")
    print(f"IMU.NoiseGyro: {slam['noise_gyro']:.6e}")
    print(f"IMU.NoiseAcc:  {slam['noise_acc']:.6e}")
    print(f"IMU.GyroWalk:  {slam['gyro_walk']:.6e}")
    print(f"IMU.AccWalk:   {slam['acc_walk']:.6e}")

    if json_out:
        export_noise_json(params, Path(json_out))

    return params


# ─────────────────────────────── Recording ─────────────────────────────────
def configure_uart(port: str) -> None:
    """Set raw 921600 8N1 for a real UART. Skip for USB CDC (ttyACM)."""
    if "ttyACM" in port:
        return
    try:
        subprocess.run(
            ["stty", "-F", port, "921600", "raw", "-echo", "cs8", "-cstopb", "-parenb"],
            check=True,
            capture_output=True,
        )
    except Exception:
        pass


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


def parse_frames(raw: bytes) -> tuple[np.ndarray, np.ndarray, np.ndarray, int]:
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
        else:
            dropped += 1
        i += 1
    return (
        np.array(ts, dtype=np.float64),
        np.array(accel, dtype=np.float64),
        np.array(gyro, dtype=np.float64),
        dropped,
    )


def load_from_csv(csv_path: str | Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Load timestamps, accel, and gyro from CSV."""
    ts, accel, gyro = [], [], []
    with open(csv_path, "r") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if header is None:
            raise ValueError(f"Empty CSV file: {csv_path}")

        # Map header columns
        col_map = {col.strip(): idx for idx, col in enumerate(header)}
        ts_col = col_map.get("timestamp_us", col_map.get("event_timestamp_us", 1))
        ax_col = col_map.get("ax", col_map.get("accel_x", 2))
        ay_col = col_map.get("ay", col_map.get("accel_y", 3))
        az_col = col_map.get("az", col_map.get("accel_z", 4))
        gx_col = col_map.get("gx", col_map.get("gyro_x", 5))
        gy_col = col_map.get("gy", col_map.get("gyro_y", 6))
        gz_col = col_map.get("gz", col_map.get("gyro_z", 7))

        for row in reader:
            if not row or len(row) <= max(ts_col, gz_col):
                continue
            try:
                ts.append(float(row[ts_col]))
                accel.append([float(row[ax_col]), float(row[ay_col]), float(row[az_col])])
                gyro.append([float(row[gx_col]), float(row[gy_col]), float(row[gz_col])])
            except ValueError:
                continue

    return (
        np.array(ts, dtype=np.float64),
        np.array(accel, dtype=np.float64),
        np.array(gyro, dtype=np.float64),
    )


def generate_synthetic_dataset(duration_sec: float = 60.0, fs: float = 800.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Generate synthetic 9-IMU stationary dataset matching datasheet noise characteristics."""
    n_samples = int(duration_sec * fs)
    dt = 1.0 / fs
    ts = np.arange(n_samples, dtype=np.float64) * (dt * 1e6)

    # Per-axis noise densities matching calibrated STM32 9-IMU array
    nd_a = [2.18e-4, 2.17e-4, 5.68e-4]
    nd_g = [2.25e-5, 2.41e-5, 2.68e-5]

    np.random.seed(42)
    accel = np.zeros((n_samples, 3), dtype=np.float64)
    gyro = np.zeros((n_samples, 3), dtype=np.float64)

    for i in range(3):
        std_a = nd_a[i] * math.sqrt(fs)
        std_g = nd_g[i] * math.sqrt(fs)
        accel[:, i] = np.random.normal(0.0, std_a, n_samples)
        gyro[:, i] = np.random.normal(0.0, std_g, n_samples)

    # Gravity on Z
    accel[:, 2] += 9.80665
    return ts, accel, gyro


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Record stationary IMU data and run Allan variance calibration."
    )
    parser.add_argument("port_pos", nargs="?", default=None, help="Serial port path (positional)")
    parser.add_argument("duration_pos", nargs="?", type=float, default=None, help="Duration in seconds (positional)")
    parser.add_argument("csv_out_pos", nargs="?", default=None, help="CSV output path (positional)")
    parser.add_argument("json_out_pos", nargs="?", default=None, help="JSON output path (positional)")

    parser.add_argument("--port", type=str, default="/dev/ttyUSB0", help="Serial port path (default: /dev/ttyUSB0)")
    parser.add_argument("--duration", type=float, default=60.0, help="Duration in seconds (default: 60.0)")
    parser.add_argument("--csv-out", type=str, default="imu_static_dataset.csv", help="CSV output path")
    parser.add_argument("--json-out", type=str, default=str(_REPO_ROOT / "imu-calib" / "stm32-noise.json"), help="JSON output path")
    parser.add_argument("--from-csv", type=str, help="Calibrate directly from an existing CSV dataset without recording")
    parser.add_argument("--synthetic", action="store_true", help="Run calibration against synthetic 9-IMU dataset")

    args = parser.parse_args()

    port = args.port_pos if args.port_pos is not None else args.port
    duration = args.duration_pos if args.duration_pos is not None else args.duration
    csv_out = args.csv_out_pos if args.csv_out_pos is not None else args.csv_out
    json_out = args.json_out_pos if args.json_out_pos is not None else args.json_out

    print("=== RECORD + ALLAN VARIANCE CALIBRATION (V2 protocol) ===")

    if args.synthetic:
        print(f"Generating {duration:.0f} s synthetic 9-IMU array dataset at 800 Hz...")
        ts, accel, gyro = generate_synthetic_dataset(duration_sec=duration)
        source = f"synthetic ({duration:.0f}s)"
        analyze(ts, accel, gyro, source, json_out=json_out)
        return

    if args.from_csv:
        print(f"Loading dataset from CSV: {args.from_csv}")
        ts, accel, gyro = load_from_csv(args.from_csv)
        analyze(ts, accel, gyro, args.from_csv, json_out=json_out)
        return

    print(f"Port     : {port}")
    print(f"Duration : {duration:.0f} s ({duration / 60:.1f} min)")
    print(f"CSV out  : {csv_out}")
    print(f"JSON out : {json_out}")
    print("Keep the board COMPLETELY STILL on a vibration-free surface!\n")

    raw = record(port, duration)
    print(f"\nCaptured {len(raw)} bytes.")

    ts, accel, gyro, dropped = parse_frames(raw)
    print(f"Valid SAMPLE frames: {len(ts)} (dropped/misaligned: {dropped})")

    if len(ts) == 0:
        print("ERROR: no valid frames. Is the board flashed with the UART build "
              "and streaming? Check the port and permissions (chmod 0666).")
        sys.exit(1)

    with open(csv_out, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["seq", "timestamp_us", "ax", "ay", "az", "gx", "gy", "gz"])
        for k in range(len(ts)):
            a, g = accel[k], gyro[k]
            writer.writerow([k, int(ts[k]), f"{a[0]:.6f}", f"{a[1]:.6f}", f"{a[2]:.6f}", f"{g[0]:.6f}", f"{g[1]:.6f}", f"{g[2]:.6f}"])
    print(f"Wrote CSV: {csv_out}")

    analyze(ts, accel, gyro, csv_out, json_out=json_out)


if __name__ == "__main__":
    main()
