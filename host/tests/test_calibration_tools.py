"""Unit tests for calibration and metrology tooling (imu-calib/).

Covers:
1. Modernized V2 protocol frame parsing & decoding for stationary calibration.
2. Stationarity checks (variance, std thresholds, bump / transient spike detection).
3. Overlapping Allan deviation computation.
4. Slope -1/2 constrained linear log-regression for Random Walk / Noise Density (N).
5. Bias Instability (B = min(sigma) / 0.664282) and Rate Random Walk estimation.
6. Schema V2 stm32-noise.json serialization and verification.
7. CSV loading and synthetic calibration pipeline.
"""

import json
import math
from pathlib import Path

import numpy as np
import pytest

from host.imu_protocol import (
    FRAME_LEN,
    SYNC_WORD,
    FrameType,
    encode_frame,
)
import importlib.util
import sys

_REPO_ROOT = Path(__file__).resolve().parent.parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


calibrate_stationary = _load_module(
    "calibrate_stationary",
    _REPO_ROOT / "imu-calib" / "calibrate_stationary.py",
)
record_and_calibrate = _load_module(
    "record_and_calibrate",
    _REPO_ROOT / "imu-calib" / "record_and_calibrate.py",
)


# ──────────────────────────────────────────────────────────────────────────────
# Fixtures
# ──────────────────────────────────────────────────────────────────────────────
@pytest.fixture
def clean_v2_sample_bytes():
    """Generates bytes for 10 valid V2 SAMPLE frames."""
    frames_bytes = bytearray()
    for i in range(10):
        frame = {
            "frame_type": FrameType.SAMPLE,
            "sequence": i,
            "event_timestamp_us": i * 1250,
            "stream_state": 3,
            "sync_state": 1,
            "calibration_state": 0,
            "fault_code": 0,
            "sweep_cycles": 25000,
            "event_to_queue_cycles": 26000,
            "deadline_overruns": 0,
            "spi_errors": 0,
            "queue_overflows": 0,
            "uart_errors": 0,
            "accel_mps2": [0.01 * i, -0.02 * i, 9.80665],
            "gyro_rps": [0.001 * i, -0.001 * i, 0.0005 * i],
        }
        frames_bytes.extend(encode_frame(frame))
    return bytes(frames_bytes)


# ──────────────────────────────────────────────────────────────────────────────
# Test 1: V2 frame parsing in calibrate_stationary and record_and_calibrate
# ──────────────────────────────────────────────────────────────────────────────
def test_parse_frames_v2_record_and_calibrate(clean_v2_sample_bytes):
    """parse_frames correctly decodes valid 70-byte V2 SAMPLE frames."""
    ts, accel, gyro, dropped = record_and_calibrate.parse_frames(clean_v2_sample_bytes)
    assert len(ts) == 10
    assert len(accel) == 10
    assert len(gyro) == 10
    assert dropped == 0
    assert np.isclose(accel[0, 2], 9.80665)
    assert np.isclose(gyro[9, 0], 0.009)


def test_parse_frames_v2_with_garbage_prefix(clean_v2_sample_bytes):
    """parse_frames recovers synchronization when prepended with garbage bytes."""
    corrupted = b"\xFF\xFE\x00\x12\x34" + clean_v2_sample_bytes
    ts, accel, gyro, dropped = record_and_calibrate.parse_frames(corrupted)
    assert len(ts) == 10
    assert dropped >= 1


# ──────────────────────────────────────────────────────────────────────────────
# Test 2: Stationarity qualification
# ──────────────────────────────────────────────────────────────────────────────
def test_stationarity_check_passes_on_stationary_data():
    """Low-variance stationary data passes stationarity check."""
    np.random.seed(42)
    n = 2400
    # True stationary std: accel ~0.009 m/s^2, gyro ~0.0007 rad/s
    accel = np.random.normal(0, 0.009, (n, 3))
    accel[:, 2] += 9.80665
    gyro = np.random.normal(0, 0.0007, (n, 3))

    is_stat, details = calibrate_stationary.check_stationarity(accel, gyro)
    assert is_stat is True
    assert details["accel_exceeded"] is False
    assert details["gyro_exceeded"] is False
    assert details["transient_spike_detected"] is False


def test_stationarity_check_fails_on_excessive_vibration():
    """Excessive vibration exceeding std threshold fails stationarity check."""
    np.random.seed(42)
    n = 2400
    accel = np.random.normal(0, 0.5, (n, 3))  # Threshold is 0.20
    gyro = np.random.normal(0, 0.0007, (n, 3))

    is_stat, details = calibrate_stationary.check_stationarity(accel, gyro)
    assert is_stat is False
    assert details["accel_exceeded"] is True


def test_stationarity_check_fails_on_transient_physical_bump():
    """A sudden transient bump / physical movement in one segment fails stationarity check."""
    np.random.seed(42)
    n = 2400
    accel = np.random.normal(0, 0.009, (n, 3))
    gyro = np.random.normal(0, 0.0007, (n, 3))

    # Add a physical bump in the middle segment
    accel[1000:1100, 0] += 1.5
    accel[1000:1100, 1] += 2.0

    is_stat, details = calibrate_stationary.check_stationarity(accel, gyro)
    assert is_stat is False
    assert details["transient_spike_detected"] is True or details["accel_exceeded"] is True


# ──────────────────────────────────────────────────────────────────────────────
# Test 3: Allan deviation & Slope -1/2 white noise fitting
# ──────────────────────────────────────────────────────────────────────────────
def test_allan_deviation_and_slope_fitting():
    """Verify Allan deviation computation and slope -1/2 white noise fitting accuracy."""
    fs = 800.0
    dt = 1.0 / fs
    duration = 60.0
    n = int(duration * fs)
    np.random.seed(42)

    target_n = 3.34e-4  # m/s^2 / sqrt(Hz)
    discrete_std = target_n * math.sqrt(fs)
    series = np.random.normal(0, discrete_std, n)

    taus, adevs = record_and_calibrate.compute_allan_deviation(series, dt)
    assert len(taus) > 0
    assert len(adevs) == len(taus)

    n_fit = record_and_calibrate.fit_allan_white_noise(taus, adevs, tau_min=0.01, tau_max=0.5)
    # Fitted noise density should be within 5% of target on 60s capture
    assert np.isclose(n_fit, target_n, rtol=0.05)


# ──────────────────────────────────────────────────────────────────────────────
# Test 4: Bias instability calculation
# ──────────────────────────────────────────────────────────────────────────────
def test_bias_instability_calculation():
    """Verify bias instability computation from min(sigma(tau)) / 0.66428."""
    taus = np.array([0.01, 0.1, 1.0, 10.0, 50.0, 100.0])
    # Minimum at tau = 10.0 with adev = 0.664282e-5
    adevs = np.array([1e-3, 1e-4, 2e-5, 0.664282453e-5, 1e-5, 2e-5])
    bi, tau_min, is_resolved = record_and_calibrate.compute_bias_instability(taus, adevs, duration_sec=120.0)

    assert np.isclose(bi, 1.0e-5, rtol=1e-3)
    assert np.isclose(tau_min, 10.0)
    assert is_resolved is True


def test_bias_instability_short_capture_flagged_unresolved():
    """Short captures (< 100s) have is_resolved=False (empirical upper bound)."""
    taus = np.array([0.01, 0.1, 1.0, 5.0])
    adevs = np.array([1e-3, 1e-4, 2e-5, 1e-5])
    bi, tau_min, is_resolved = record_and_calibrate.compute_bias_instability(taus, adevs, duration_sec=10.0)

    assert is_resolved is False


# ──────────────────────────────────────────────────────────────────────────────
# Test 5: Full parameter estimation & JSON artifact export
# ──────────────────────────────────────────────────────────────────────────────
def test_full_pipeline_and_json_export(tmp_path):
    """End-to-end test of compute_noise_parameters and export_noise_json."""
    ts, accel, gyro = record_and_calibrate.generate_synthetic_dataset(duration_sec=10.0, fs=800.0)
    params = record_and_calibrate.compute_noise_parameters(ts, accel, gyro)

    assert params["sample_count"] == 8000
    assert params["sample_rate_hz"] == 800.0
    assert params["is_stationary"] is True

    # Anisotropic noise densities
    nd_a = params["accel_noise_density_mps2_sqrt_hz"]
    nd_g = params["gyro_noise_density_rad_s_sqrt_hz"]
    assert len(nd_a["axes"]) == 3
    assert len(nd_g["axes"]) == 3
    assert nd_a["mean"] > 0
    assert nd_g["mean"] > 0

    # JSON export
    json_path = tmp_path / "stm32-noise.json"
    record_and_calibrate.export_noise_json(params, json_path)
    assert json_path.exists()

    with open(json_path) as f:
        data = json.load(f)

    assert data["schema_version"] == 2
    assert data["imu_id"] == "stm32-imu-array"
    assert data["sample_rate_hz"] == 800.0
    assert "accel_noise_density_mps2_sqrt_hz" in data
    assert "gyro_noise_density_rad_s_sqrt_hz" in data
    assert "accel_bias_instability_mps2" in data
    assert "gyro_bias_instability_rad_s" in data
    assert "accel_discrete_std_mps2" in data
    assert "gyro_discrete_std_rad_s" in data
    assert "static_bias" in data
    assert len(data["accel_bias_instability_mps2"]) == 3
    assert len(data["gyro_bias_instability_rad_s"]) == 3
    assert len(data["static_bias"]["accel_mps2"]) == 3
    assert len(data["static_bias"]["gyro_rps"]) == 3


# ──────────────────────────────────────────────────────────────────────────────
# Test 6: CSV loading
# ──────────────────────────────────────────────────────────────────────────────
def test_load_from_csv(tmp_path):
    """Test loading static dataset from CSV file."""
    csv_file = tmp_path / "test_static.csv"
    with open(csv_file, "w") as f:
        f.write("seq,timestamp_us,ax,ay,az,gx,gy,gz\n")
        for i in range(500):
            f.write(f"{i},{i*1250},0.01,-0.02,9.80,0.001,-0.001,0.0005\n")

    ts, accel, gyro = record_and_calibrate.load_from_csv(csv_file)
    assert len(ts) == 500
    assert len(accel) == 500
    assert len(gyro) == 500
    assert np.isclose(accel[0, 2], 9.80)
    assert np.isclose(gyro[0, 0], 0.001)


# ──────────────────────────────────────────────────────────────────────────────
# Test 7: calibrate_stationary compute_stationary_calibration
# ──────────────────────────────────────────────────────────────────────────────
def test_calibrate_stationary_compute():
    """Test stationary calibration calculations in calibrate_stationary."""
    np.random.seed(42)
    n = 2400
    ts = np.arange(n) * 1250
    accel = np.random.normal(0, 0.009, (n, 3))
    accel[:, 2] += 9.80665
    gyro = np.random.normal(0, 0.0007, (n, 3))

    res = calibrate_stationary.compute_stationary_calibration(ts, accel, gyro)
    assert res["sample_count"] == 2400
    assert res["is_stationary"] is True
    assert np.isclose(res["sample_rate_hz"], 800.0, atol=1.0)
    assert np.isclose(res["static_bias"]["accel_mps2"][2], 9.80665, atol=0.01)
    assert res["noise_density"]["accel_mps2_sqrt_hz"]["mean"] > 0
    assert res["noise_density"]["gyro_rad_s_sqrt_hz"]["mean"] > 0
