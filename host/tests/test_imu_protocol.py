import pathlib

from host.imu_protocol import FRAME_LEN, FrameType, FaultCode, decode_frame, encode_frame


def test_python_frame_size_and_round_trip(sample_frame):
    packet = encode_frame(sample_frame)
    assert len(packet) == FRAME_LEN == 70
    assert decode_frame(packet) == sample_frame


def test_python_rejects_crc_corruption(sample_frame):
    packet = bytearray(encode_frame(sample_frame))
    packet[44] ^= 1
    assert decode_frame(bytes(packet)) is None


def test_python_fault_frame_round_trip(fault_frame):
    packet = encode_frame(fault_frame)
    assert len(packet) == FRAME_LEN
    assert decode_frame(packet) == fault_frame


def test_python_sample_frames_sequence(sample_frames):
    for i, frame in enumerate(sample_frames):
        packet = encode_frame(frame)
        decoded = decode_frame(packet)
        assert decoded["sequence"] == i
        assert decoded["event_timestamp_us"] == i * 1_250


def test_rust_python_parity(sample_frame):
    """Verify Python decodes a Rust-generated fixture identically."""
    fixture_path = pathlib.Path(__file__).parent / "fixtures" / "v2_sample.bin"
    rust_bytes = fixture_path.read_bytes()
    assert len(rust_bytes) == FRAME_LEN

    # Python must decode the Rust fixture successfully
    decoded = decode_frame(rust_bytes)
    assert decoded is not None
    assert decoded == sample_frame

    # Python encode must produce the exact same bytes
    python_bytes = encode_frame(sample_frame)
    assert python_bytes == rust_bytes


def test_faultcode_usb_value():
    assert FaultCode.USB == 9
