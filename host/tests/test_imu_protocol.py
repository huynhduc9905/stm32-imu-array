import pathlib
import struct

from host.imu_protocol import (
    FRAME_LEN,
    _CRC16_TABLE,
    CalibrationState,
    FaultCode,
    FrameType,
    StreamState,
    SyncState,
    crc16_ccitt,
    decode_frame,
    encode_frame,
)


def _repack_crc(packet_bytes: bytearray) -> bytes:
    crc = crc16_ccitt(bytes(packet_bytes[0:68]))
    struct.pack_into("<H", packet_bytes, 68, crc)
    return bytes(packet_bytes)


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


def test_decode_frame_corrupted_enum_returns_none(sample_frame):
    """Corrupted enum values with valid CRC must safely decode to None."""
    base_packet = encode_frame(sample_frame)

    # Corrupt frame_type (byte 3)
    p = bytearray(base_packet)
    p[3] = 0xFE
    assert decode_frame(_repack_crc(p)) is None

    # Corrupt stream_state (byte 16 in layout: 2s sync, B ver, B ft, I seq, Q ts -> 2+1+1+4+8 = 16)
    p = bytearray(base_packet)
    p[16] = 0xFE
    assert decode_frame(_repack_crc(p)) is None

    # Corrupt sync_state (byte 17)
    p = bytearray(base_packet)
    p[17] = 0xFE
    assert decode_frame(_repack_crc(p)) is None

    # Corrupt calibration_state (byte 18)
    p = bytearray(base_packet)
    p[18] = 0xFE
    assert decode_frame(_repack_crc(p)) is None

    # Corrupt fault_code (byte 19)
    p = bytearray(base_packet)
    p[19] = 0xFE
    assert decode_frame(_repack_crc(p)) is None


def test_crc16_table_matches_known_values():
    """Verify table-driven CRC-16 against known test vectors and bitwise algorithm."""
    # Standard CCITT-FALSE test vectors
    assert crc16_ccitt(b"") == 0xFFFF
    assert crc16_ccitt(b"123456789") == 0x29B1
    assert crc16_ccitt(b"A") == 0xB915

    # Verify table has 256 entries
    assert len(_CRC16_TABLE) == 256

    # Verify every table entry matches bit-by-bit generation
    for byte in range(256):
        curr = byte << 8
        for _ in range(8):
            if curr & 0x8000:
                curr = ((curr << 1) ^ 0x1021) & 0xFFFF
            else:
                curr = (curr << 1) & 0xFFFF
        assert _CRC16_TABLE[byte] == curr
