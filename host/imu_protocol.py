"""Version 2 fail-closed telemetry protocol for the STM32 IMU array.

Wire layout (70 bytes, little-endian):
  0..2   sync = 0xAA 0x55
  2      version = 2
  3      frame_type
  4..8   sequence: u32
  8..16  event_timestamp_us: u64
  16     stream_state
  17     sync_state
  18     calibration_state
  19     fault_code
  20..24 sweep_cycles: u32
  24..28 event_to_queue_cycles: u32
  28..32 deadline_overruns: u32
  32..36 spi_errors: u32
  36..40 queue_overflows: u32
  40..44 uart_errors: u32
  44..56 accel_mps2: [f32; 3]
  56..68 gyro_rps: [f32; 3]
  68..70 crc16-ccitt over bytes 0..68
"""

import struct
from enum import IntEnum


class FrameType(IntEnum):
    SAMPLE = 0
    STATUS = 1
    FAULT = 2


class FaultCode(IntEnum):
    NONE = 0
    INIT = 1
    REGISTER_READBACK = 2
    SYNC = 3
    SPI = 4
    DEADLINE = 5
    QUEUE_OVERFLOW = 6
    UART = 7
    WATCHDOG = 8
    USB = 9


FRAME_LEN = 70
SYNC_WORD = b"\xAA\x55"
VERSION = 2

# Upper bound for a valid TMST_FSYNC reading, in microseconds. Must match
# `sync::MAX_FSYNC_DELTA_US` in the firmware. The reading is the interval to the
# sensor's next ODR sample, bounded by that sensor's own ODR period. Per TDK
# DS-000451 the internal oscillator has +/-1% initial tolerance plus +/-1% over
# temperature (gyro active), so a sensor running 2% slow has a 1250 * 1.02 =
# 1275 us period. Bounding at the nominal 1250 us wrongly rejected a real
# 1252 us hardware reading.
MAX_FSYNC_DELTA_US = 1275

# Pack: 2s sync, B version, B frame_type, I seq, Q timestamp,
#       B stream_state, B sync_state, B calibration_state, B fault_code,
#       I sweep_cycles, I event_to_queue_cycles,
#       I deadline_overruns, I spi_errors, I queue_overflows, I uart_errors,
#       f*3 accel, f*3 gyro, H crc
# Struct format: little-endian
_HEADER_FMT = "<2sBBIQBBBBIIIIIIffffffH"
FRAME_STRUCT = struct.Struct(_HEADER_FMT)
assert FRAME_STRUCT.size == FRAME_LEN, f"Expected {FRAME_LEN}, got {FRAME_STRUCT.size}"


def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: init=0xFFFF, poly=0x1021, no final XOR."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_frame(frame: dict) -> bytes:
    """Serialize a frame dict to a 70-byte packet."""
    accel = frame["accel_mps2"]
    gyro = frame["gyro_rps"]

    # Pack everything except CRC (placeholder 0)
    buf = bytearray(FRAME_LEN)
    FRAME_STRUCT.pack_into(
        buf,
        0,
        SYNC_WORD,
        VERSION,
        int(frame["frame_type"]),
        frame["sequence"],
        frame["event_timestamp_us"],
        frame["stream_state"],
        frame["sync_state"],
        frame["calibration_state"],
        frame["fault_code"],
        frame["sweep_cycles"],
        frame["event_to_queue_cycles"],
        frame["deadline_overruns"],
        frame["spi_errors"],
        frame["queue_overflows"],
        frame["uart_errors"],
        accel[0], accel[1], accel[2],
        gyro[0], gyro[1], gyro[2],
        0,  # placeholder CRC
    )
    # Compute and write CRC over bytes 0..68
    crc = crc16_ccitt(bytes(buf[0:68]))
    struct.pack_into("<H", buf, 68, crc)
    return bytes(buf)


def decode_frame(packet: bytes) -> dict | None:
    """Decode a 70-byte packet. Returns None on any validation failure."""
    if len(packet) != FRAME_LEN:
        return None
    if packet[0:2] != SYNC_WORD:
        return None
    if packet[2] != VERSION:
        return None

    # Validate CRC
    expected_crc = crc16_ccitt(packet[0:68])
    actual_crc = struct.unpack_from("<H", packet, 68)[0]
    if expected_crc != actual_crc:
        return None

    values = FRAME_STRUCT.unpack(packet)
    # values: sync, version, frame_type, seq, timestamp,
    #         stream_state, sync_state, calibration_state, fault_code,
    #         sweep_cycles, event_to_queue_cycles,
    #         deadline_overruns, spi_errors, queue_overflows, uart_errors,
    #         ax, ay, az, gx, gy, gz, crc
    return {
        "frame_type": FrameType(values[2]),
        "sequence": values[3],
        "event_timestamp_us": values[4],
        "stream_state": values[5],
        "sync_state": values[6],
        "calibration_state": values[7],
        "fault_code": values[8],
        "sweep_cycles": values[9],
        "event_to_queue_cycles": values[10],
        "deadline_overruns": values[11],
        "spi_errors": values[12],
        "queue_overflows": values[13],
        "uart_errors": values[14],
        "accel_mps2": [values[15], values[16], values[17]],
        "gyro_rps": [values[18], values[19], values[20]],
    }
