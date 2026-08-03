from host.qualify_phase1 import evaluate_qualification, evaluate_from_frames, write_qualification_json
from host.imu_protocol import FrameType, FaultCode
from host.qualify_phase1 import evaluate_capture_report


# ──────────────────────────────────────────────────────────────────────────────
# Helper to build observations with new schema
# ──────────────────────────────────────────────────────────────────────────────


def _healthy_obs(events: int = 480000) -> list[dict]:
    """Build 9 healthy observations with distinct, varying, in-range deltas."""
    return [
        {
            "sensor": i,
            "events": events,
            "min_delta_us": 100 + i * 100,
            "max_delta_us": 106 + i * 100,
        }
        for i in range(9)
    ]


# ──────────────────────────────────────────────────────────────────────────────
# Pure evaluation tests — corrected FSYNC contract
# ──────────────────────────────────────────────────────────────────────────────


def test_qualification_passes_healthy_observations():
    report = evaluate_qualification(expected_events=480000, observations=_healthy_obs())
    assert report["passed"] is True
    assert report["reason"] is None
    assert report["phase_spread_us"] >= 0


def test_qualification_rejects_a_missing_sensor():
    report = evaluate_qualification(expected_events=10, observations=[])
    assert report["passed"] is False
    assert report["reason"] == "missing_sensor_0"


def test_qualification_rejects_event_count_mismatch():
    obs = _healthy_obs()
    obs[3]["events"] = 479999
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "event_count_mismatch_3"


def test_qualification_rejects_fsync_not_observed():
    """A sensor with max_delta_us=0 never captured a FSYNC edge."""
    obs = _healthy_obs(events=100)
    obs[5]["min_delta_us"] = 0
    obs[5]["max_delta_us"] = 0
    report = evaluate_qualification(expected_events=100, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "fsync_not_observed_5"


def test_qualification_rejects_delta_out_of_range():
    """A delta at or beyond the oscillator-tolerance bound (1275us) is invalid."""
    obs = _healthy_obs(events=100)
    obs[7]["max_delta_us"] = 1275  # at the bound → invalid
    report = evaluate_qualification(expected_events=100, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "delta_out_of_range_7"


def test_hardware_observed_1252us_passes_host_qualification():
    """Parity with firmware: a sensor ~0.2% slow reported 1252us on hardware.

    The firmware accepts this (MAX_FSYNC_DELTA_US=1275) and it must not be
    rejected by the host, or a physically valid capture would fail qualification.
    """
    obs = _healthy_obs(events=100)
    obs[0]["min_delta_us"] = 1250
    obs[0]["max_delta_us"] = 1252
    report = evaluate_qualification(expected_events=100, observations=obs)
    assert report["passed"] is True, report.get("reason")


def test_qualification_rejects_delta_not_varying():
    """A frozen register (min==max) means the register is stale, not that timing is perfect."""
    obs = _healthy_obs(events=100)
    obs[2]["min_delta_us"] = 730
    obs[2]["max_delta_us"] = 730  # stuck — exactly what we saw on hardware
    report = evaluate_qualification(expected_events=100, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "delta_not_varying_2"


def test_qualification_passes_with_large_phase_spread():
    """ICM-42670-P has no shared clock; ~900µs phase spread is normal and must pass."""
    obs = [
        {
            "sensor": i,
            "events": 480000,
            "min_delta_us": 50 + i * 125,
            "max_delta_us": 56 + i * 125,  # spread = 8*125 = 1000µs
        }
        for i in range(9)
    ]
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is True
    assert report["phase_spread_us"] == 1000


def test_qualification_report_includes_observed_events():
    obs = _healthy_obs()
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is True
    assert report["expected_events"] == 480000
    assert report["observed_events"] == [480000] * 9


def test_qualification_rejects_partial_sensor_set():
    """Only 8 out of 9 sensors present."""
    obs = _healthy_obs(events=100)[:8]
    report = evaluate_qualification(expected_events=100, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "missing_sensor_8"


# ──────────────────────────────────────────────────────────────────────────────
# sensor_read_error_N tests
# ──────────────────────────────────────────────────────────────────────────────


def test_sensor_read_error_first_sensor():
    """A sensor with error=True should produce sensor_read_error_N."""
    obs = _healthy_obs()
    obs[0]["error"] = True
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "sensor_read_error_0"


def test_sensor_read_error_middle_sensor():
    """sensor_read_error_N with sensor index 4."""
    obs = _healthy_obs()
    obs[4]["error"] = True
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "sensor_read_error_4"


def test_sensor_read_error_last_sensor():
    """sensor_read_error_N with sensor index 8."""
    obs = _healthy_obs()
    obs[8]["error"] = True
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "sensor_read_error_8"


def test_sensor_read_error_has_priority_over_count_mismatch():
    """sensor_read_error is checked before event_count_mismatch."""
    obs = _healthy_obs()
    obs[2]["error"] = True
    obs[5]["events"] = 479000  # Also has count mismatch
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "sensor_read_error_2"


# ──────────────────────────────────────────────────────────────────────────────
# fault_frame tests (frame consumption)
# ──────────────────────────────────────────────────────────────────────────────


def _make_status_frame(sync_state: int, timestamp_us: int = 0) -> dict:
    """Create a minimal Status frame dict."""
    return {
        "frame_type": FrameType.STATUS,
        "sequence": 0,
        "event_timestamp_us": timestamp_us,
        "stream_state": 2,  # SyncQualification
        "sync_state": sync_state,
        "calibration_state": 0,
        "fault_code": 0,
        "sweep_cycles": 0,
        "event_to_queue_cycles": 0,
        "deadline_overruns": 0,
        "spi_errors": 0,
        "queue_overflows": 0,
        "uart_errors": 0,
        "accel_mps2": [0.0, 0.0, 0.0],
        "gyro_rps": [0.0, 0.0, 0.0],
    }


def _make_fault_frame(fault_code: int) -> dict:
    """Create a minimal Fault frame dict."""
    return {
        "frame_type": FrameType.FAULT,
        "sequence": 0,
        "event_timestamp_us": 0,
        "stream_state": 4,  # Fault
        "sync_state": 2,  # Failed
        "calibration_state": 0,
        "fault_code": fault_code,
        "sweep_cycles": 0,
        "event_to_queue_cycles": 0,
        "deadline_overruns": 0,
        "spi_errors": 0,
        "queue_overflows": 0,
        "uart_errors": 0,
        "accel_mps2": [0.0, 0.0, 0.0],
        "gyro_rps": [0.0, 0.0, 0.0],
    }


def test_fault_frame_produces_fault_frame_reason():
    """A Fault frame during qualification produces reason='fault_frame'."""
    frames = [_make_fault_frame(int(FaultCode.SYNC))]
    report = evaluate_from_frames(frames, expected_events=480000)
    assert report["passed"] is False
    assert report["reason"] == "fault_frame"
    assert report["fault_code"] == int(FaultCode.SYNC)


def test_fault_frame_with_spi_error():
    """Fault frame with SPI fault code."""
    frames = [_make_fault_frame(int(FaultCode.SPI))]
    report = evaluate_from_frames(frames, expected_events=480000)
    assert report["passed"] is False
    assert report["reason"] == "fault_frame"
    assert report["fault_code"] == int(FaultCode.SPI)


def test_status_frame_qualified_produces_pass():
    """A Status frame with sync_state=Qualified indicates pass."""
    frames = [_make_status_frame(sync_state=1, timestamp_us=600_000_000)]
    report = evaluate_from_frames(frames, expected_events=480000)
    assert report["passed"] is True
    assert report["reason"] is None


def test_status_frame_failed_produces_failure():
    """A Status frame with sync_state=Failed indicates qualification_failed."""
    frames = [_make_status_frame(sync_state=2)]
    report = evaluate_from_frames(frames, expected_events=480000)
    assert report["passed"] is False
    assert report["reason"] == "qualification_failed"


def test_no_terminal_frame_produces_incomplete():
    """If no terminal frame received, result is incomplete."""
    # Only sample frames, no Status or Fault
    frames = [{"frame_type": FrameType.SAMPLE, "sync_state": 0}]
    report = evaluate_from_frames(frames, expected_events=480000)
    assert report["passed"] is False
    assert report["reason"] == "incomplete"


def test_fault_frame_takes_priority_over_subsequent_status():
    """If a Fault frame comes before a Status frame, fault_frame wins."""
    frames = [
        _make_fault_frame(int(FaultCode.SYNC)),
        _make_status_frame(sync_state=1),  # This should not be reached
    ]
    report = evaluate_from_frames(frames, expected_events=480000)
    assert report["passed"] is False
    assert report["reason"] == "fault_frame"


# ──────────────────────────────────────────────────────────────────────────────
# JSON output test
# ──────────────────────────────────────────────────────────────────────────────


def test_write_qualification_json(tmp_path):
    """write_qualification_json produces valid JSON file."""
    obs = _healthy_obs()
    report = evaluate_qualification(expected_events=480000, observations=obs)
    output = tmp_path / "qualification.json"
    write_qualification_json(report, output)
    assert output.exists()

    import json
    loaded = json.loads(output.read_text())
    assert loaded["passed"] is True
    assert loaded["reason"] is None


def test_capture_report_rejects_failed_empty_capture():
    """A recorder's no_frames failure must never turn into qualification PASS."""
    verdict = evaluate_capture_report(
        {
            "passed": False,
            "first_failure": "no_frames",
            "total_frames": 0,
            "sync_state_qualified": True,
            "sequence_gaps": 0,
            "crc_errors": 0,
            "resynchronizations": 0,
            "deadline_overruns": 0,
            "spi_errors": 0,
            "queue_overflows": 0,
            "uart_errors": 0,
            "fault_frames": 0,
        }
    )
    assert verdict["passed"] is False
    assert verdict["reason"] == "no_frames"


def test_qualification_table_marks_non_zero_criteria_correctly(capsys):
    """capture_passed and total_frames are not zero-is-good criteria.

    The table previously applied "OK if value == 0" to every row, so a passing
    capture rendered `capture_passed True -> FAIL` and
    `total_frames 144007 -> FAIL` even though the overall verdict was PASS.
    """
    from host.qualify_phase1 import print_qualification_table

    verdict = {
        "passed": True,
        "reason": None,
        "criteria": {
            "capture_passed": True,
            "total_frames": 144007,
            "sync_state_qualified": True,
            "sequence_gaps": 0,
            "crc_errors": 0,
        },
        "duration_us": 180_007_500,
        "valid_samples": 144007,
        "total_frames": 144007,
    }
    print_qualification_table(verdict)
    out = capsys.readouterr().out

    assert "PHASE 1 QUALIFICATION: PASS" in out
    for line in out.splitlines():
        if "capture_passed" in line or "total_frames" in line:
            assert "FAIL" not in line, f"row wrongly marked FAIL: {line!r}"


def test_qualification_table_still_flags_real_failures(capsys):
    from host.qualify_phase1 import print_qualification_table

    verdict = {
        "passed": False,
        "reason": "no_frames",
        "criteria": {
            "capture_passed": False,
            "total_frames": 0,
            "sync_state_qualified": True,
            "crc_errors": 3,
        },
        "duration_us": 0,
        "valid_samples": 0,
        "total_frames": 0,
    }
    print_qualification_table(verdict)
    out = capsys.readouterr().out

    assert "PHASE 1 QUALIFICATION: FAIL" in out
    for key in ("capture_passed", "total_frames", "crc_errors"):
        row = next(line for line in out.splitlines() if key in line)
        assert "FAIL" in row, f"row should be FAIL: {row!r}"
