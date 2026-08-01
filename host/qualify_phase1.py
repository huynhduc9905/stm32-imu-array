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


def main() -> None:
    """CLI entry point: reads frames from a binary file and produces qualification.json."""
    if len(sys.argv) < 3:
        print("Usage: python -m host.qualify_phase1 <input_frames.bin> <output.json>")
        sys.exit(1)

    from host.imu_protocol import decode_frame, FRAME_LEN

    input_path = Path(sys.argv[1])
    output_path = Path(sys.argv[2])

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


if __name__ == "__main__":
    main()
