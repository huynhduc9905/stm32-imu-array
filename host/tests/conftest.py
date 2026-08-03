import pytest
from host.imu_protocol import FrameType, FaultCode


@pytest.fixture
def sample_frame():
    """Exact fields from the Rust sample() helper."""
    return {
        "frame_type": FrameType.SAMPLE,
        "sequence": 7,
        "event_timestamp_us": 1_250,
        "stream_state": 3,       # Streaming
        "sync_state": 1,         # Qualified
        "calibration_state": 0,  # UncalibratedTimingRelease
        "fault_code": 0,         # None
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
    """Three copies with sequences 0, 1, 2 and timestamps 0, 1250, 2500."""
    frames = []
    for i in range(3):
        frames.append({
            "frame_type": FrameType.SAMPLE,
            "sequence": i,
            "event_timestamp_us": i * 1_250,
            "stream_state": 3,
            "sync_state": 1,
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
    """Frame with frame_type Fault and fault_code Spi."""
    return {
        "frame_type": FrameType.FAULT,
        "sequence": 0,
        "event_timestamp_us": 0,
        "stream_state": 4,       # Fault
        "sync_state": 0,         # Unproven
        "calibration_state": 0,  # UncalibratedTimingRelease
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
