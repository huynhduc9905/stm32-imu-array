from host.qualify_phase1 import evaluate_qualification, evaluate_from_frames, write_qualification_json
from host.imu_protocol import FrameType, FaultCode
from host.qualify_phase1 import evaluate_capture_report


# ──────────────────────────────────────────────────────────────────────────────
# Pure evaluation tests
# ──────────────────────────────────────────────────────────────────────────────


def test_qualification_requires_all_nine_sensors_and_ten_us_skew():
    report = evaluate_qualification(
        expected_events=480000,
        observations=[{"sensor": i, "events": 480000, "tag_us": 1_000_000 + i} for i in range(9)],
    )
    assert report["passed"] is True
    assert report["skew_us"] == 8


def test_qualification_rejects_a_missing_sensor():
    report = evaluate_qualification(expected_events=10, observations=[])
    assert report["passed"] is False
    assert report["reason"] == "missing_sensor_0"


def test_qualification_rejects_event_count_mismatch():
    obs = [{"sensor": i, "events": 480000, "tag_us": 1_000_000 + i} for i in range(9)]
    obs[3]["events"] = 479999
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "event_count_mismatch_3"


def test_qualification_rejects_skew_exceeded():
    obs = [{"sensor": i, "events": 100, "tag_us": 1_000_000 + i} for i in range(9)]
    obs[8]["tag_us"] = 1_000_011  # skew = 11 > 10
    report = evaluate_qualification(expected_events=100, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "skew_exceeded"


def test_qualification_passes_at_exact_skew_limit():
    obs = [{"sensor": i, "events": 100, "tag_us": 1_000_000} for i in range(9)]
    obs[8]["tag_us"] = 1_000_010  # skew = exactly 10
    report = evaluate_qualification(expected_events=100, observations=obs)
    assert report["passed"] is True
    assert report["skew_us"] == 10


def test_qualification_report_includes_observed_events():
    report = evaluate_qualification(
        expected_events=480000,
        observations=[{"sensor": i, "events": 480000, "tag_us": 2_000_000 + i} for i in range(9)],
    )
    assert report["passed"] is True
    assert report["expected_events"] == 480000
    assert report["observed_events"] == [480000] * 9
    assert report["min_tag_us"] == 2_000_000
    assert report["max_tag_us"] == 2_000_008
    assert report["skew_us"] == 8


def test_qualification_rejects_partial_sensor_set():
    """Only 8 out of 9 sensors present."""
    obs = [{"sensor": i, "events": 100, "tag_us": 1_000_000} for i in range(8)]
    report = evaluate_qualification(expected_events=100, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "missing_sensor_8"


# ──────────────────────────────────────────────────────────────────────────────
# sensor_read_error_N tests
# ──────────────────────────────────────────────────────────────────────────────


def test_sensor_read_error_first_sensor():
    """A sensor with error=True should produce sensor_read_error_N."""
    obs = [{"sensor": i, "events": 480000, "tag_us": 1_000_000 + i, "error": False} for i in range(9)]
    obs[0]["error"] = True
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "sensor_read_error_0"


def test_sensor_read_error_middle_sensor():
    """sensor_read_error_N with sensor index 4."""
    obs = [{"sensor": i, "events": 480000, "tag_us": 1_000_000 + i, "error": False} for i in range(9)]
    obs[4]["error"] = True
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "sensor_read_error_4"


def test_sensor_read_error_last_sensor():
    """sensor_read_error_N with sensor index 8."""
    obs = [{"sensor": i, "events": 480000, "tag_us": 1_000_000 + i, "error": False} for i in range(9)]
    obs[8]["error"] = True
    report = evaluate_qualification(expected_events=480000, observations=obs)
    assert report["passed"] is False
    assert report["reason"] == "sensor_read_error_8"


def test_sensor_read_error_has_priority_over_count_mismatch():
    """sensor_read_error is checked before event_count_mismatch."""
    obs = [{"sensor": i, "events": 480000, "tag_us": 1_000_000, "error": False} for i in range(9)]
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
    report = evaluate_qualification(
        expected_events=480000,
        observations=[{"sensor": i, "events": 480000, "tag_us": 1_000_000 + i} for i in range(9)],
    )
    output = tmp_path / "qualification.json"
    write_qualification_json(report, output)
    assert output.exists()

    import json
    loaded = json.loads(output.read_text())
    assert loaded["passed"] is True
    assert loaded["skew_us"] == 8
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
