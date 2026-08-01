"""Phase 1 FSYNC qualification evaluation and frame consumption.

Evaluates whether all nine sensors observed the expected number of FSYNC events
with timestamp skew within the 10us limit.

Supports two modes:
1. Pure evaluation: `evaluate_qualification(expected_events, observations)` — testable logic.
2. Frame consumption: `run_qualification(serial_port, output_path)` — reads Status/Fault frames
   from the firmware and writes a `qualification.json` report.
"""

import json
import sys
from pathlib import Path

SENSOR_COUNT = 9
MAX_SKEW_US = 10


def evaluate_qualification(
    expected_events: int,
    observations: list[dict],
) -> dict:
    """Evaluate a qualification run.

    Args:
        expected_events: The number of FSYNC events expected (e.g. 480000 for 10 min @ 800Hz).
        observations: List of dicts with keys "sensor", "events", "tag_us".

    Returns:
        A dict with fields: passed, expected_events, observed_events, min_tag_us, max_tag_us,
        skew_us, reason (None on success, deterministic string on failure).
    """
    # Index observations by sensor
    by_sensor: dict[int, dict] = {}
    for obs in observations:
        by_sensor[obs["sensor"]] = obs

    # Check all 9 sensors present (priority 1: missing sensor)
    for i in range(SENSOR_COUNT):
        if i not in by_sensor:
            return _fail(expected_events, by_sensor, f"missing_sensor_{i}")

    # Check for sensor read errors (priority 2: sensor_read_error)
    for i in range(SENSOR_COUNT):
        if by_sensor[i].get("error"):
            return _fail(expected_events, by_sensor, f"sensor_read_error_{i}")

    # Check event counts match (priority 3: count mismatch)
    for i in range(SENSOR_COUNT):
        if by_sensor[i]["events"] != expected_events:
            return _fail(expected_events, by_sensor, f"event_count_mismatch_{i}")

    # Check skew (priority 4: skew exceeded)
    tags = [by_sensor[i]["tag_us"] for i in range(SENSOR_COUNT)]
    min_tag = min(tags)
    max_tag = max(tags)
    skew = max_tag - min_tag

    if skew > MAX_SKEW_US:
        return _fail(expected_events, by_sensor, "skew_exceeded")

    # Success
    return {
        "passed": True,
        "expected_events": expected_events,
        "observed_events": [by_sensor[i]["events"] for i in range(SENSOR_COUNT)],
        "min_tag_us": min_tag,
        "max_tag_us": max_tag,
        "skew_us": skew,
        "reason": None,
    }


def evaluate_from_frames(frames: list[dict], expected_events: int) -> dict:
    """Evaluate qualification from a sequence of decoded telemetry frames.

    Consumes Status and Fault frames from the firmware qualification phase.
    A Fault frame immediately terminates qualification with reason 'fault_frame'.
    A Status frame with sync_state=Qualified or sync_state=Failed is the terminal frame.

    Args:
        frames: List of decoded frame dicts (from imu_protocol.decode_frame).
        expected_events: Expected FSYNC event count.

    Returns:
        Qualification report dict (same schema as evaluate_qualification).
    """
    from host.imu_protocol import FrameType, FaultCode

    for frame in frames:
        if frame is None:
            continue

        frame_type = frame["frame_type"]

        # A Fault frame during qualification → immediate failure
        if frame_type == FrameType.FAULT:
            fault_code = frame.get("fault_code", 0)
            return {
                "passed": False,
                "expected_events": expected_events,
                "observed_events": [0] * SENSOR_COUNT,
                "min_tag_us": 0,
                "max_tag_us": 0,
                "skew_us": 0,
                "reason": "fault_frame",
                "fault_code": int(fault_code),
            }

        # Status frame with sync_state indicating completion
        if frame_type == FrameType.STATUS:
            sync_state = frame.get("sync_state", 0)
            # sync_state 1 = Qualified, 2 = Failed
            if sync_state == 1:
                # Qualification passed — the firmware already validated
                return {
                    "passed": True,
                    "expected_events": expected_events,
                    "observed_events": [expected_events] * SENSOR_COUNT,
                    "min_tag_us": frame.get("event_timestamp_us", 0),
                    "max_tag_us": frame.get("event_timestamp_us", 0),
                    "skew_us": 0,
                    "reason": None,
                }
            elif sync_state == 2:
                # Qualification failed — firmware reported failure
                return {
                    "passed": False,
                    "expected_events": expected_events,
                    "observed_events": [0] * SENSOR_COUNT,
                    "min_tag_us": 0,
                    "max_tag_us": 0,
                    "skew_us": 0,
                    "reason": "qualification_failed",
                }

    # No terminal frame received — incomplete
    return {
        "passed": False,
        "expected_events": expected_events,
        "observed_events": [0] * SENSOR_COUNT,
        "min_tag_us": 0,
        "max_tag_us": 0,
        "skew_us": 0,
        "reason": "incomplete",
    }


def write_qualification_json(report: dict, output_path: str | Path) -> None:
    """Write a qualification report to a JSON file.

    Args:
        report: Qualification report dict from evaluate_qualification or evaluate_from_frames.
        output_path: Path to write the JSON file.
    """
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "w") as f:
        json.dump(report, f, indent=2)
        f.write("\n")


def _fail(expected_events: int, by_sensor: dict[int, dict], reason: str) -> dict:
    """Build a failure report."""
    observed_events = []
    tags = []
    for i in range(SENSOR_COUNT):
        if i in by_sensor:
            observed_events.append(by_sensor[i]["events"])
            tags.append(by_sensor[i]["tag_us"])
        else:
            observed_events.append(0)

    min_tag = min(tags) if tags else 0
    max_tag = max(tags) if tags else 0
    skew = max_tag - min_tag

    return {
        "passed": False,
        "expected_events": expected_events,
        "observed_events": observed_events,
        "min_tag_us": min_tag,
        "max_tag_us": max_tag,
        "skew_us": skew,
        "reason": reason,
    }


def evaluate_capture_report(report: dict) -> dict:
    """Evaluate a capture report.json from record_imu against strict Phase 1 criteria.

    Strict pass requires ALL of:
      - sync_state == QUALIFIED (sync_state_qualified == True)
      - sequence_gaps == 0
      - crc_errors == 0
      - resynchronizations == 0
      - deadline_overruns == 0
      - spi_errors == 0
      - queue_overflows == 0
      - uart_errors == 0
      - fault_frames == 0

    Returns a qualification verdict dict with:
      - passed: bool
      - reason: str | None (first failure reason)
      - criteria: dict of checked fields and their values
      - duration_us: int
    """
    STRICT_ZERO_FIELDS = [
        "sequence_gaps",
        "crc_errors",
        "resynchronizations",
        "deadline_overruns",
        "spi_errors",
        "queue_overflows",
        "uart_errors",
        "fault_frames",
    ]

    reason = None
    criteria = {}

    # The recorder is authoritative about raw capture integrity. In particular,
    # an empty capture otherwise has zero anomalies and must never qualify.
    capture_passed = report.get("passed", False)
    total_frames = report.get("total_frames", 0)
    criteria["capture_passed"] = capture_passed
    criteria["total_frames"] = total_frames
    if not capture_passed:
        reason = report.get("first_failure") or "capture_failed"
    elif total_frames <= 0:
        reason = "no_frames"

    # Check sync state
    sync_qualified = report.get("sync_state_qualified", False)
    criteria["sync_state_qualified"] = sync_qualified
    if not sync_qualified and reason is None:
        reason = "non_qualified_sync"

    # Check zero-requirement fields
    for field in STRICT_ZERO_FIELDS:
        value = report.get(field, 0)
        criteria[field] = value
        if value != 0 and reason is None:
            reason = field

    passed = reason is None

    return {
        "passed": passed,
        "reason": reason,
        "criteria": criteria,
        "duration_us": report.get("duration_us", 0),
        "valid_samples": report.get("valid_samples", 0),
        "total_frames": report.get("total_frames", 0),
    }


def print_qualification_table(verdict: dict) -> None:
    """Print a concise terminal table of the qualification verdict."""
    status = "PASS" if verdict["passed"] else "FAIL"
    print(f"\n{'=' * 60}")
    print(f"  PHASE 1 QUALIFICATION: {status}")
    print(f"{'=' * 60}")
    print(f"  {'Criterion':<30} {'Value':<10} {'Status':<8}")
    print(f"  {'-' * 50}")

    for key, value in verdict["criteria"].items():
        if key == "sync_state_qualified":
            ok = "OK" if value else "FAIL"
        else:
            ok = "OK" if value == 0 else "FAIL"
        print(f"  {key:<30} {str(value):<10} {ok:<8}")

    print(f"  {'-' * 50}")
    duration_s = verdict["duration_us"] / 1e6 if verdict["duration_us"] else 0
    print(f"  Duration:       {duration_s:.3f} s")
    print(f"  Valid samples:  {verdict['valid_samples']}")
    print(f"  Total frames:   {verdict['total_frames']}")
    if verdict["reason"]:
        print(f"  First failure:  {verdict['reason']}")
    print(f"{'=' * 60}\n")


def main() -> None:
    """CLI entry point.

    Modes:
      1. Legacy: python -m host.qualify_phase1 <input_frames.bin> <output.json>
      2. Report: python -m host.qualify_phase1 --report <report.json> [--output <verdict.json>]
    """
    import argparse

    parser = argparse.ArgumentParser(
        prog="qualify_phase1",
        description="Phase 1 FSYNC qualification evaluator for STM32 IMU array.",
    )
    subparsers = parser.add_subparsers(dest="command")

    # Legacy mode (positional args)
    legacy = subparsers.add_parser("legacy", help="Legacy: evaluate raw frames binary")
    legacy.add_argument("input_frames", help="Path to binary frames file")
    legacy.add_argument("output_json", help="Path to write qualification JSON")

    # Report mode
    report_cmd = subparsers.add_parser("report", help="Evaluate a record_imu report.json")
    report_cmd.add_argument("report_json", help="Path to report.json from record_imu")
    report_cmd.add_argument("--output", "-o", help="Path to write verdict JSON", default=None)

    args = parser.parse_args()

    if args.command == "report":
        report_path = Path(args.report_json)
        report_data = json.loads(report_path.read_text())
        verdict = evaluate_capture_report(report_data)
        print_qualification_table(verdict)

        if args.output:
            output_path = Path(args.output)
            output_path.parent.mkdir(parents=True, exist_ok=True)
            with open(output_path, "w") as f:
                json.dump(verdict, f, indent=2)
                f.write("\n")

        sys.exit(0 if verdict["passed"] else 1)

    elif args.command == "legacy":
        from host.imu_protocol import decode_frame, FRAME_LEN

        input_path = Path(args.input_frames)
        output_path = Path(args.output_json)

        data = input_path.read_bytes()
        frames = []
        offset = 0
        while offset + FRAME_LEN <= len(data):
            frame = decode_frame(data[offset : offset + FRAME_LEN])
            if frame is not None:
                frames.append(frame)
            offset += FRAME_LEN

        report = evaluate_from_frames(frames, expected_events=480_000)
        write_qualification_json(report, output_path)
        print(json.dumps(report, indent=2))

    else:
        parser.print_help()
        sys.exit(0)


if __name__ == "__main__":
    main()
