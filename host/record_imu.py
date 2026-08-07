"""Loss-accounting serial capture and frame analysis for Phase 1 production validation.

CLI: python -m host.record_imu PORT OUTPUT_DIR --duration-seconds N

Writes: capture.bin, frames.csv, metadata.json, report.json
"""

import argparse
import csv
import glob
import json
import os
import select
import subprocess
import sys
import time
from pathlib import Path

from host.imu_protocol import (
    FRAME_LEN,
    SYNC_WORD,
    VERSION,
    FrameType,
    FaultCode,
    crc16_ccitt,
    decode_frame,
)


# ──────────────────────────────────────────────────────────────────────────────
# Analysis (pure, testable)
# ──────────────────────────────────────────────────────────────────────────────

# Expected inter-frame interval at 800 Hz in microseconds
EXPECTED_INTERVAL_US = 1250
# Maximum acceptable timestamp discontinuity (2x expected)
MAX_TIMESTAMP_JUMP_US = EXPECTED_INTERVAL_US * 2


def analyze_frames(frames: list[dict]) -> dict:
    """Analyze a sequence of decoded frames and produce a loss-accounting report.

    Returns a dict with explicit counts for:
      - crc_errors (always 0 here — CRC failures are not decoded)
      - resynchronizations
      - sequence_gaps
      - timestamp_discontinuities
      - fault_frames
      - status_frames
      - valid_samples
      - deadline_overruns (max observed)
      - spi_errors (max observed)
      - queue_overflows (max observed)
      - uart_errors (max observed)
      - passed: bool — True only if strict run conditions are met
      - first_failure: str | None — reason for first failure
    """
    result = {
        "crc_errors": 0,
        "resynchronizations": 0,
        "sequence_gaps": 0,
        "timestamp_discontinuities": 0,
        "fault_frames": 0,
        "status_frames": 0,
        "valid_samples": 0,
        "deadline_overruns": 0,
        "spi_errors": 0,
        "queue_overflows": 0,
        "uart_errors": 0,
        "passed": True,
        "first_failure": None,
        "sync_state_qualified": True,
        "total_frames": len(frames),
        "duration_us": 0,
    }

    if not frames:
        result["passed"] = False
        result["first_failure"] = "no_frames"
        return result

    def fail(reason: str):
        if result["first_failure"] is None:
            result["first_failure"] = reason
        result["passed"] = False

    prev_seq = None
    prev_ts = None

    for frame in frames:
        frame_type = frame["frame_type"]

        # Count by type
        if frame_type == FrameType.FAULT:
            result["fault_frames"] += 1
            fail("fault_frame")
        elif frame_type == FrameType.STATUS:
            result["status_frames"] += 1
        elif frame_type == FrameType.SAMPLE:
            result["valid_samples"] += 1

        # Track counter maxima
        result["deadline_overruns"] = max(result["deadline_overruns"], frame.get("deadline_overruns", 0))
        result["spi_errors"] = max(result["spi_errors"], frame.get("spi_errors", 0))
        result["queue_overflows"] = max(result["queue_overflows"], frame.get("queue_overflows", 0))
        result["uart_errors"] = max(result["uart_errors"], frame.get("uart_errors", 0))

        # Counter increases are strict failures
        if frame.get("deadline_overruns", 0) > 0:
            fail("deadline_overruns")
        if frame.get("spi_errors", 0) > 0:
            fail("spi_errors")
        if frame.get("queue_overflows", 0) > 0:
            fail("queue_overflows")
        if frame.get("uart_errors", 0) > 0:
            fail("uart_errors")

        # Sync state check — all frames must show Qualified (1)
        sync_state = frame.get("sync_state", 0)
        if sync_state != 1:
            result["sync_state_qualified"] = False
            fail("non_qualified_sync")

        # Sequence continuity check
        seq = frame.get("sequence", 0)
        if prev_seq is not None:
            expected_next = prev_seq + 1
            if seq != expected_next:
                result["sequence_gaps"] += 1
                fail("sequence_gap")
        prev_seq = seq

        # Timestamp continuity check
        ts = frame.get("event_timestamp_us", 0)
        if prev_ts is not None:
            delta = ts - prev_ts
            if delta < 0 or delta > MAX_TIMESTAMP_JUMP_US:
                result["timestamp_discontinuities"] += 1
                fail("timestamp_discontinuity")
        prev_ts = ts

    # Duration
    first_ts = frames[0].get("event_timestamp_us", 0)
    last_ts = frames[-1].get("event_timestamp_us", 0)
    result["duration_us"] = last_ts - first_ts

    return result


def analyze_raw_stream(data: bytes) -> tuple[list[dict], dict]:
    """Parse raw bytes with sync-search and produce frames + analysis with resync counting.

    Returns (frames, report) where report includes resynchronization count.
    """
    frames = []
    resynchronizations = 0
    crc_errors = 0
    offset = 0
    # Recording usually starts part-way through a frame because the target is
    # already streaming. Aligning to the first sync word is normal acquisition,
    # not a transport fault, so it is not counted. Every later realignment is a
    # genuine resynchronization.
    aligned = False

    while offset + FRAME_LEN <= len(data):
        # Check for sync word at current position
        if data[offset:offset + 2] != SYNC_WORD:
            # Resynchronize: scan forward for sync word
            if aligned:
                resynchronizations += 1
            offset += 1
            while offset + FRAME_LEN <= len(data):
                if data[offset:offset + 2] == SYNC_WORD:
                    break
                offset += 1
            continue

        packet = data[offset:offset + FRAME_LEN]

        # Version check
        if packet[2] != VERSION:
            offset += 1
            if aligned:
                resynchronizations += 1
            continue

        # CRC check
        expected_crc = crc16_ccitt(packet[0:68])
        actual_crc = int.from_bytes(packet[68:70], "little")
        if expected_crc != actual_crc:
            crc_errors += 1
            offset += 1
            if aligned:
                resynchronizations += 1
            continue

        frame = decode_frame(packet)
        if frame is not None:
            frames.append(frame)
        # From the first fully validated frame onward the stream is aligned.
        aligned = True
        offset += FRAME_LEN

    # Get base analysis then overlay raw-stream metrics
    report = analyze_frames(frames)
    report["crc_errors"] = crc_errors
    report["resynchronizations"] = resynchronizations

    # CRC errors and resynchronizations are strict failures
    if crc_errors > 0:
        if report["first_failure"] is None:
            report["first_failure"] = "crc_error"
        report["passed"] = False
    if resynchronizations > 0:
        if report["first_failure"] is None:
            report["first_failure"] = "resynchronization"
        report["passed"] = False

    return frames, report


# ──────────────────────────────────────────────────────────────────────────────
# CSV output
# ──────────────────────────────────────────────────────────────────────────────

CSV_COLUMNS = [
    "sequence",
    "event_timestamp_us",
    "frame_type",
    "stream_state",
    "sync_state",
    "calibration_state",
    "fault_code",
    "sweep_cycles",
    "event_to_queue_cycles",
    "deadline_overruns",
    "spi_errors",
    "queue_overflows",
    "uart_errors",
    "accel_x",
    "accel_y",
    "accel_z",
    "gyro_x",
    "gyro_y",
    "gyro_z",
]


def frames_to_csv(frames: list[dict], output_path: Path) -> None:
    """Write frames to CSV file."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_COLUMNS)
        for frame in frames:
            accel = frame.get("accel_mps2", [0, 0, 0])
            gyro = frame.get("gyro_rps", [0, 0, 0])
            writer.writerow([
                frame.get("sequence", 0),
                frame.get("event_timestamp_us", 0),
                int(frame.get("frame_type", 0)),
                frame.get("stream_state", 0),
                frame.get("sync_state", 0),
                frame.get("calibration_state", 0),
                frame.get("fault_code", 0),
                frame.get("sweep_cycles", 0),
                frame.get("event_to_queue_cycles", 0),
                frame.get("deadline_overruns", 0),
                frame.get("spi_errors", 0),
                frame.get("queue_overflows", 0),
                frame.get("uart_errors", 0),
                accel[0],
                accel[1],
                accel[2],
                gyro[0],
                gyro[1],
                gyro[2],
            ])


# ──────────────────────────────────────────────────────────────────────────────
# CDC port auto-detection
# ──────────────────────────────────────────────────────────────────────────────


def find_cdc_port(sysfs_root: str = "/sys/class/tty") -> str | None:
    """Return /dev/ttyACMx whose USB parent has VID:PID 0483:5740, else None."""
    for tty_path in sorted(glob.glob(os.path.join(sysfs_root, "ttyACM*"))):
        name = os.path.basename(tty_path)
        dev = os.path.join(tty_path, "device")
        if not os.path.exists(dev):
            continue
        # Resolve the device symlink and walk up to find the USB device node
        cur = os.path.realpath(dev)
        for _ in range(6):
            vid_path = os.path.join(cur, "idVendor")
            pid_path = os.path.join(cur, "idProduct")
            if os.path.isfile(vid_path) and os.path.isfile(pid_path):
                with open(vid_path) as f:
                    vid = f.read().strip()
                with open(pid_path) as f:
                    pid = f.read().strip()
                if vid == "0483" and pid == "5740":
                    return f"/dev/{name}"
                break
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
    return None


# ──────────────────────────────────────────────────────────────────────────────
# CLI (serial capture — actual capture deferred to Task 8)
# ──────────────────────────────────────────────────────────────────────────────


def configure_serial(port: str) -> None:
    """Configure the serial port using stty (UART only — skipped for CDC ACM ports).

    Baud rate is irrelevant for USB CDC ACM. Calling stty on a CDC port also
    opens it O_RDONLY which can interfere with DTR state; skip it.
    """
    if "ttyACM" in port:
        return  # CDC ACM — no baud rate configuration needed
    subprocess.run(
        ["stty", "-F", port, "921600", "raw", "-echo", "cs8", "-cstopb", "-parenb"],
        check=True,
    )


def record_capture(port: str, output_dir: Path, duration_seconds: float) -> None:
    """Run a bounded serial capture, writing all output artifacts.

    Note: Actual serial I/O is implemented in Task 8. This function provides
    the framework and file-writing logic.
    """
    output_dir.mkdir(parents=True, exist_ok=True)
    capture_path = output_dir / "capture.bin"
    frames_csv_path = output_dir / "frames.csv"
    metadata_path = output_dir / "metadata.json"
    report_path = output_dir / "report.json"

    # Configure serial
    configure_serial(port)

    # Capture raw bytes (Task 8 provides real implementation)
    start_time = time.time()
    raw_data = _read_serial_bounded(port, duration_seconds)
    end_time = time.time()

    # Write raw capture
    capture_path.write_bytes(raw_data)

    # Parse and analyze
    frames, report = analyze_raw_stream(raw_data)

    # Write frames CSV
    frames_to_csv(frames, frames_csv_path)

    # Write metadata
    metadata = {
        "port": port,
        "duration_seconds": duration_seconds,
        "actual_duration_seconds": end_time - start_time,
        "protocol_version": VERSION,
        "frame_length": FRAME_LEN,
        "host_start_time": start_time,
        "host_end_time": end_time,
        "command": sys.argv,
    }
    with open(metadata_path, "w") as f:
        json.dump(metadata, f, indent=2)
        f.write("\n")

    # Write report
    with open(report_path, "w") as f:
        json.dump(report, f, indent=2)
        f.write("\n")

    # Print summary
    _print_summary(report)


def _read_serial_bounded(port: str, duration_seconds: float) -> bytes:
    """Collect raw bytes for no longer than ``duration_seconds``.

    The descriptor is opened read-write (needed to assert DTR on CDC-ACM ports),
    nonblocking, and polled with ``select`` so a silent target cannot extend the
    requested capture window.  DTR is asserted immediately after open so that
    USB CDC firmware starts streaming (the firmware usb_telemetry_task checks
    class.dtr() and discards frames until the host signals it is ready to read).
    Bytes are returned unchanged; callers persist them before any protocol
    parsing.
    """
    if duration_seconds <= 0:
        raise ValueError("duration_seconds must be positive")

    import fcntl
    import struct
    import termios

    TIOCMBIS = 0x5416  # set modem bits
    TIOCM_DTR = 0x002

    flags = os.O_RDWR | os.O_NONBLOCK
    if hasattr(os, "O_NOCTTY"):
        flags |= os.O_NOCTTY
    fd = os.open(port, flags)
    try:
        # Put the port in raw mode so the termios line discipline does not
        # buffer or mangle bytes.
        try:
            new_attrs = termios.tcgetattr(fd)
            termios.cfmakeraw(new_attrs)  # type: ignore[attr-defined]
            termios.tcsetattr(fd, termios.TCSANOW, new_attrs)
        except (termios.error, AttributeError, OSError):
            pass  # not a real tty (e.g. plain file in tests) — skip

        # Assert DTR so the firmware CDC state machine transitions from
        # DISCARDING to STREAMING.
        try:
            fcntl.ioctl(fd, TIOCMBIS, struct.pack("I", TIOCM_DTR))
        except OSError:
            pass  # not a CDC port (plain file in tests) — skip

        chunks: list[bytes] = []
        deadline = time.monotonic() + duration_seconds
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            readable, _, _ = select.select([fd], [], [], remaining)
            if not readable:
                break
            try:
                chunk = os.read(fd, 4096)
            except BlockingIOError:
                continue  # EAGAIN on non-blocking fd — no data yet, retry
            if chunk:
                chunks.append(chunk)
    finally:
        os.close(fd)
    return b"".join(chunks)


def _print_summary(report: dict) -> None:
    """Print a concise terminal summary of the report."""
    status = "PASS" if report["passed"] else "FAIL"
    print(f"\n{'=' * 60}")
    print(f"  CAPTURE REPORT: {status}")
    print(f"{'=' * 60}")
    print(f"  Total frames:              {report['total_frames']}")
    print(f"  Valid samples:             {report['valid_samples']}")
    print(f"  Status frames:             {report['status_frames']}")
    print(f"  Fault frames:              {report['fault_frames']}")
    print(f"  CRC errors:                {report['crc_errors']}")
    print(f"  Resynchronizations:        {report['resynchronizations']}")
    print(f"  Sequence gaps:             {report['sequence_gaps']}")
    print(f"  Timestamp discontinuities: {report['timestamp_discontinuities']}")
    print(f"  Deadline overruns (max):   {report['deadline_overruns']}")
    print(f"  SPI errors (max):          {report['spi_errors']}")
    print(f"  Queue overflows (max):     {report['queue_overflows']}")
    print(f"  UART errors (max):         {report['uart_errors']}")
    print(f"  Duration:                  {report['duration_us'] / 1e6:.3f} s")
    if report["first_failure"]:
        print(f"  First failure:             {report['first_failure']}")
    print(f"{'=' * 60}\n")


def main() -> None:
    """CLI entry point."""
    parser = argparse.ArgumentParser(
        prog="record_imu",
        description="Loss-accounting serial capture for STM32 IMU array Phase 1 validation.",
    )
    parser.add_argument(
        "--port",
        default=None,
        help="Serial port path (e.g., /dev/ttyACM0). Auto-detected by VID:PID if omitted.",
    )
    parser.add_argument("output_dir", help="Output directory for capture artifacts")
    parser.add_argument(
        "--duration-seconds",
        type=float,
        required=True,
        help="Capture duration in seconds",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        default=True,
        help="Enable strict mode (fail on any anomaly). Default: True.",
    )

    args = parser.parse_args()

    port = args.port
    if port is None:
        port = find_cdc_port()
        if port is None:
            print(
                "Error: No STM32 CDC device (VID:PID 0483:5740) found.\n"
                "Connect the board or specify the port explicitly:\n"
                "  python -m host.record_imu /dev/ttyACM0 OUTPUT_DIR --duration-seconds N",
                file=sys.stderr,
            )
            sys.exit(1)
        print(f"Auto-detected CDC port: {port}", file=sys.stderr)

    record_capture(port, Path(args.output_dir), args.duration_seconds)


if __name__ == "__main__":
    main()
