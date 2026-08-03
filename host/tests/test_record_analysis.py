"""Tests for host.record_imu analysis functions.

Covers: sequence gaps, timestamp discontinuities, fault frames, CRC errors,
resynchronizations, counter increases, sync state, and strict pass/fail logic.
"""

import json
from pathlib import Path

import pytest

from host.imu_protocol import FrameType, FaultCode, encode_frame, FRAME_LEN, SYNC_WORD
from host.record_imu import analyze_frames, analyze_raw_stream, frames_to_csv, CSV_COLUMNS


# ──────────────────────────────────────────────────────────────────────────────
# Fixtures
# ──────────────────────────────────────────────────────────────────────────────


@pytest.fixture
def qualified_sample():
    """A single qualified sample frame."""
    return {
        "frame_type": FrameType.SAMPLE,
        "sequence": 0,
        "event_timestamp_us": 0,
        "stream_state": 3,
        "sync_state": 1,  # Qualified
        "calibration_state": 0,
        "fault_code": 0,
        "sweep_cycles": 84_000,
        "event_to_queue_cycles": 126_000,
        "deadline_overruns": 0,
        "spi_errors": 0,
        "queue_overflows": 0,
        "uart_errors": 0,
        "accel_mps2": [1.0, 2.0, 3.0],
        "gyro_rps": [4.0, 5.0, 6.0],
    }


@pytest.fixture
def sample_frames():
    """Three consecutive qualified frames with proper sequence and timestamps."""
    frames = []
    for i in range(3):
        frames.append({
            "frame_type": FrameType.SAMPLE,
            "sequence": i,
            "event_timestamp_us": i * 1250,
            "stream_state": 3,
            "sync_state": 1,  # Qualified
            "calibration_state": 0,
            "fault_code": 0,
            "sweep_cycles": 84_000,
            "event_to_queue_cycles": 126_000,
            "deadline_overruns": 0,
            "spi_errors": 0,
            "queue_overflows": 0,
            "uart_errors": 0,
            "accel_mps2": [1.0, 2.0, 3.0],
            "gyro_rps": [4.0, 5.0, 6.0],
        })
    return frames


@pytest.fixture
def fault_frame():
    """A fault frame."""
    return {
        "frame_type": FrameType.FAULT,
        "sequence": 0,
        "event_timestamp_us": 0,
        "stream_state": 4,
        "sync_state": 0,
        "calibration_state": 0,
        "fault_code": FaultCode.SPI,
        "sweep_cycles": 0,
        "event_to_queue_cycles": 0,
        "deadline_overruns": 0,
        "spi_errors": 1,
        "queue_overflows": 0,
        "uart_errors": 0,
        "accel_mps2": [0.0, 0.0, 0.0],
        "gyro_rps": [0.0, 0.0, 0.0],
    }


# ──────────────────────────────────────────────────────────────────────────────
# Core analysis tests (from brief Step 1)
# ──────────────────────────────────────────────────────────────────────────────


def test_sequence_gap_is_reported_not_silently_skipped(sample_frames):
    """Brief Step 1: sequence gap detection."""
    frames = [sample_frames[0], sample_frames[2]]
    report = analyze_frames(frames)
    assert report["sequence_gaps"] == 1
    assert report["valid_samples"] == 2


def test_fault_frame_blocks_a_clean_report(fault_frame):
    """Brief Step 1: fault frame → passed=False."""
    report = analyze_frames([fault_frame])
    assert report["fault_frames"] == 1
    assert report["passed"] is False


# ──────────────────────────────────────────────────────────────────────────────
# Strict pass conditions
# ──────────────────────────────────────────────────────────────────────────────


def test_clean_run_passes(sample_frames):
    """Consecutive qualified frames with no anomalies → pass."""
    report = analyze_frames(sample_frames)
    assert report["passed"] is True
    assert report["first_failure"] is None
    assert report["valid_samples"] == 3
    assert report["sequence_gaps"] == 0
    assert report["timestamp_discontinuities"] == 0
    assert report["fault_frames"] == 0


def test_empty_frames_fail():
    """No frames is a failure."""
    report = analyze_frames([])
    assert report["passed"] is False
    assert report["first_failure"] == "no_frames"


# ──────────────────────────────────────────────────────────────────────────────
# Timestamp discontinuity
# ──────────────────────────────────────────────────────────────────────────────


def test_timestamp_discontinuity_detected(sample_frames):
    """Large timestamp jump → discontinuity counted and fails strict run."""
    frames = [sample_frames[0], sample_frames[1].copy()]
    frames[1]["event_timestamp_us"] = 100_000  # Way beyond 2*1250
    report = analyze_frames(frames)
    assert report["timestamp_discontinuities"] == 1
    assert report["passed"] is False
    assert report["first_failure"] == "timestamp_discontinuity"


def test_normal_timestamp_progression_not_flagged(sample_frames):
    """Normal 1250us spacing is not a discontinuity."""
    report = analyze_frames(sample_frames)
    assert report["timestamp_discontinuities"] == 0


# ──────────────────────────────────────────────────────────────────────────────
# Sync state
# ──────────────────────────────────────────────────────────────────────────────


def test_non_qualified_sync_state_fails(qualified_sample):
    """sync_state != Qualified (1) → strict failure."""
    frame = qualified_sample.copy()
    frame["sync_state"] = 0  # Unproven
    report = analyze_frames([frame])
    assert report["passed"] is False
    assert report["first_failure"] == "non_qualified_sync"
    assert report["sync_state_qualified"] is False


def test_qualified_sync_state_passes(qualified_sample):
    """sync_state == Qualified (1) → no sync failure."""
    report = analyze_frames([qualified_sample])
    assert report["sync_state_qualified"] is True


# ──────────────────────────────────────────────────────────────────────────────
# Counter increases
# ──────────────────────────────────────────────────────────────────────────────


def test_deadline_overrun_counter_fails(qualified_sample):
    """deadline_overruns > 0 → strict failure."""
    frame = qualified_sample.copy()
    frame["deadline_overruns"] = 1
    report = analyze_frames([frame])
    assert report["passed"] is False
    assert report["deadline_overruns"] == 1


def test_spi_error_counter_fails(qualified_sample):
    """spi_errors > 0 → strict failure."""
    frame = qualified_sample.copy()
    frame["spi_errors"] = 3
    report = analyze_frames([frame])
    assert report["passed"] is False
    assert report["spi_errors"] == 3


def test_queue_overflow_counter_fails(qualified_sample):
    """queue_overflows > 0 → strict failure."""
    frame = qualified_sample.copy()
    frame["queue_overflows"] = 1
    report = analyze_frames([frame])
    assert report["passed"] is False
    assert report["queue_overflows"] == 1


def test_uart_error_counter_fails(qualified_sample):
    """uart_errors > 0 → strict failure."""
    frame = qualified_sample.copy()
    frame["uart_errors"] = 2
    report = analyze_frames([frame])
    assert report["passed"] is False
    assert report["uart_errors"] == 2


# ──────────────────────────────────────────────────────────────────────────────
# Raw stream analysis (CRC, resync)
# ──────────────────────────────────────────────────────────────────────────────


def test_raw_stream_clean_parse(sample_frames):
    """Clean binary stream → 0 CRC errors, 0 resyncs."""
    raw = b"".join(encode_frame(f) for f in sample_frames)
    frames, report = analyze_raw_stream(raw)
    assert len(frames) == 3
    assert report["crc_errors"] == 0
    assert report["resynchronizations"] == 0
    assert report["passed"] is True


def test_raw_stream_crc_error_detected(sample_frames):
    """Corrupted packet → CRC error counted and strict failure."""
    packets = [encode_frame(f) for f in sample_frames]
    # Corrupt the second packet's data (not sync bytes)
    corrupted = bytearray(packets[1])
    corrupted[20] ^= 0xFF
    raw = packets[0] + bytes(corrupted) + packets[2]
    frames, report = analyze_raw_stream(raw)
    assert report["crc_errors"] >= 1
    assert report["passed"] is False


def test_raw_stream_resync_on_garbage(sample_frames):
    """Garbage bytes between packets → resync counted and strict failure."""
    packets = [encode_frame(f) for f in sample_frames]
    # Insert garbage between first and second packet
    raw = packets[0] + b"\x00\x01\x02\x03" + packets[1] + packets[2]
    frames, report = analyze_raw_stream(raw)
    assert report["resynchronizations"] >= 1
    assert report["passed"] is False


# ──────────────────────────────────────────────────────────────────────────────
# CSV output
# ──────────────────────────────────────────────────────────────────────────────


def test_csv_output(sample_frames, tmp_path):
    """frames_to_csv writes correct CSV with expected columns."""
    csv_path = tmp_path / "frames.csv"
    frames_to_csv(sample_frames, csv_path)
    assert csv_path.exists()

    import csv as csv_mod
    with open(csv_path) as f:
        reader = csv_mod.reader(f)
        header = next(reader)
        assert header == CSV_COLUMNS
        rows = list(reader)
        assert len(rows) == 3


# ──────────────────────────────────────────────────────────────────────────────
# Status frame counting
# ──────────────────────────────────────────────────────────────────────────────


def test_status_frame_counted(qualified_sample):
    """Status frames are counted separately."""
    frame = qualified_sample.copy()
    frame["frame_type"] = FrameType.STATUS
    report = analyze_frames([frame])
    assert report["status_frames"] == 1
    assert report["valid_samples"] == 0


# ──────────────────────────────────────────────────────────────────────────────
# Duration tracking
# ──────────────────────────────────────────────────────────────────────────────


def test_duration_computed(sample_frames):
    """Duration is last_ts - first_ts."""
    report = analyze_frames(sample_frames)
    # frames: ts 0, 1250, 2500 → duration = 2500
    assert report["duration_us"] == 2500


# ──────────────────────────────────────────────────────────────────────────────
# Multiple failures: first_failure captures the first one
# ──────────────────────────────────────────────────────────────────────────────


def test_first_failure_is_preserved(sample_frames):
    """Multiple anomalies: first_failure shows the first encountered."""
    frames = [sample_frames[0].copy()]
    frames[0]["sync_state"] = 0  # non_qualified_sync is first
    frames[0]["deadline_overruns"] = 1
    report = analyze_frames(frames)
    assert report["passed"] is False
    # The exact first depends on check order — but it must be one of these
    assert report["first_failure"] in ("non_qualified_sync", "deadline_overruns")


def test_read_serial_bounded_reads_available_bytes_and_closes(monkeypatch):
    """The capture primitive must collect raw bytes without a shell or pyserial."""
    import host.record_imu as recorder

    calls = []
    clock = iter([10.0, 10.0, 10.1])
    monkeypatch.setattr(recorder.os, "open", lambda *_args: 17)
    monkeypatch.setattr(recorder.os, "close", lambda fd: calls.append(("close", fd)))
    monkeypatch.setattr(recorder.os, "read", lambda _fd, _size: b"raw-uart")
    monkeypatch.setattr(recorder.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(recorder.select, "select", lambda *_args: ([17], [], []))

    assert recorder._read_serial_bounded("/dev/ttyUSB0", 0.05) == b"raw-uart"
    assert calls == [("close", 17)]


def _encoded(seq: int, ts: int) -> bytes:
    """One valid 70-byte V2 sample frame."""
    return encode_frame({
        "frame_type": FrameType.SAMPLE,
        "sequence": seq,
        "event_timestamp_us": ts,
        "stream_state": 3,
        "sync_state": 1,
        "calibration_state": 0,
        "fault_code": 0,
        "sweep_cycles": 26213,
        "event_to_queue_cycles": 26613,
        "deadline_overruns": 0,
        "spi_errors": 0,
        "queue_overflows": 0,
        "uart_errors": 0,
        "accel_mps2": [0.0, -9.77, 0.0],
        "gyro_rps": [0.0, 0.0, 0.0],
    })


def test_initial_partial_frame_is_not_a_resynchronization():
    """Attaching to a live stream lands mid-frame; that is not a transport error.

    Observed on hardware: a 180 s capture of 144006 frames was 144006*70+35
    bytes because recording started 35 bytes into a frame. Counting that single
    byte-alignment as a resynchronization made an otherwise perfect capture
    fail.
    """
    stream = b"\x11" * 35 + b"".join(_encoded(i, i * 1250) for i in range(4))
    frames, report = analyze_raw_stream(stream)
    assert len(frames) == 4
    assert report["resynchronizations"] == 0, (
        "leading partial frame must not count as a resync"
    )
    assert report["crc_errors"] == 0


def test_midstream_corruption_still_counts_as_resynchronization():
    """Garbage after a valid frame is a genuine transport fault and must count."""
    stream = (
        _encoded(0, 0)
        + b"\x00" * 20  # corruption in the middle of the stream
        + _encoded(1, 1250)
        + _encoded(2, 2500)
    )
    _frames, report = analyze_raw_stream(stream)
    assert report["resynchronizations"] >= 1
    assert report["passed"] is False


def test_clean_aligned_stream_has_no_resynchronizations():
    stream = b"".join(_encoded(i, i * 1250) for i in range(6))
    frames, report = analyze_raw_stream(stream)
    assert len(frames) == 6
    assert report["resynchronizations"] == 0
    assert report["crc_errors"] == 0


# ──────────────────────────────────────────────────────────────────────────────
# CDC port auto-detection (Task 6)
# ──────────────────────────────────────────────────────────────────────────────


def test_find_cdc_port_matches_vid_pid(tmp_path):
    """find_cdc_port returns /dev/ttyACMx when VID:PID matches 0483:5740."""
    from host.record_imu import find_cdc_port

    # Create fake sysfs structure:
    # tmp_path/ttyACM0/device -> usbdev (which has idVendor and idProduct)
    tty = tmp_path / "ttyACM0"
    tty.mkdir()
    usbdev = tmp_path / "usbdev"
    usbdev.mkdir()
    (usbdev / "idVendor").write_text("0483\n")
    (usbdev / "idProduct").write_text("5740\n")
    # device symlink points to usbdev (simulates the resolved device path)
    (tty / "device").symlink_to(usbdev, target_is_directory=True)

    assert find_cdc_port(sysfs_root=str(tmp_path)) == "/dev/ttyACM0"


def test_find_cdc_port_no_match_returns_none(tmp_path):
    """find_cdc_port returns None when no ttyACM device matches."""
    from host.record_imu import find_cdc_port

    # Create a ttyACM with wrong VID
    tty = tmp_path / "ttyACM0"
    tty.mkdir()
    usbdev = tmp_path / "usbdev"
    usbdev.mkdir()
    (usbdev / "idVendor").write_text("1234\n")
    (usbdev / "idProduct").write_text("5678\n")
    (tty / "device").symlink_to(usbdev, target_is_directory=True)

    assert find_cdc_port(sysfs_root=str(tmp_path)) is None


def test_find_cdc_port_empty_sysfs_returns_none(tmp_path):
    """find_cdc_port returns None when no ttyACM entries exist."""
    from host.record_imu import find_cdc_port

    assert find_cdc_port(sysfs_root=str(tmp_path)) is None


def test_find_cdc_port_walks_up_to_find_vid_pid(tmp_path):
    """find_cdc_port walks up parent dirs to find idVendor/idProduct."""
    from host.record_imu import find_cdc_port

    # Simulate real sysfs: device resolves to interface dir, VID/PID on parent
    # tmp_path/devices/usb1/1-2/1-2:1.0  <- interface (device resolves here)
    # tmp_path/devices/usb1/1-2/           <- USB device (has idVendor/idProduct)
    usb_device = tmp_path / "devices" / "usb1" / "1-2"
    usb_interface = usb_device / "1-2:1.0"
    usb_interface.mkdir(parents=True)
    (usb_device / "idVendor").write_text("0483\n")
    (usb_device / "idProduct").write_text("5740\n")

    tty = tmp_path / "ttyACM0"
    tty.mkdir()
    (tty / "device").symlink_to(usb_interface, target_is_directory=True)

    assert find_cdc_port(sysfs_root=str(tmp_path)) == "/dev/ttyACM0"
