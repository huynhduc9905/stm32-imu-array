import serial
import struct
from collections import deque

# ===================== Serial configuration =====================
PORT = "COM7"
BAUD = 921600

# ===================== Frame definition =========================
# Frame layout (little-endian):
#   uint16  sof        = 0x5AA5
#   uint16  frame_id
#   uint32  read9_us
#   int16   raw[9][6]  (ax, ay, az, gx, gy, gz) for each IMU
#   uint16  crc        (reserved, currently 0)
SOF = 0x5AA5
IMU_COUNT = 9
AXES_PER_IMU = 6

FMT = "<HHI" + ("h" * (IMU_COUNT * AXES_PER_IMU)) + "H"
FRAME_SIZE = struct.calcsize(FMT)

# ===================== Serial init ==============================
ser = serial.Serial(PORT, BAUD, timeout=0)
ser.reset_input_buffer()

# ===================== RX buffer ================================
rx_buf = bytearray()

# Latest decoded frame
latest_frame = None

# Optional history buffer (for logging or offline processing)
history = deque(maxlen=2000)

# ===================== Helpers =================================
def find_sof(buf: bytearray) -> int:
    # SOF = 0x5AA5 (uint16), transmitted as A5 5A due to little-endian
    return buf.find(b"\xA5\x5A")

# ===================== Main loop ================================
while True:
    # Read as much data as available
    rx_buf.extend(ser.read(8192))

    while True:
        pos = find_sof(rx_buf)
        if pos < 0:
            # Keep last byte in case SOF is split across reads
            if len(rx_buf) > 1:
                del rx_buf[:-1]
            break

        # Discard bytes before SOF
        if pos > 0:
            del rx_buf[:pos]

        # Wait until a full frame is available
        if len(rx_buf) < FRAME_SIZE:
            break

        frame_bytes = bytes(rx_buf[:FRAME_SIZE])
        del rx_buf[:FRAME_SIZE]

        try:
            unpacked = struct.unpack(FMT, frame_bytes)
        except struct.error:
            continue

        sof, frame_id, read9_us = unpacked[0], unpacked[1], unpacked[2]
        if sof != SOF:
            continue

        raw = unpacked[3:-1]  # 54 int16 values

        # Reshape into [9][6]: imu[i] = [ax, ay, az, gx, gy, gz]
        imu_data = [
            list(raw[i * AXES_PER_IMU:(i + 1) * AXES_PER_IMU])
            for i in range(IMU_COUNT)
        ]

        latest_frame = {
            "frame_id": frame_id,
            "read9_us": read9_us,
            "imu": imu_data
        }

        history.append(latest_frame)

# sample latest_frame output:
# {
#   "frame_id": 12345,
#   "read9_us": 2207,
#   "imu": [
#     [ax, ay, az, gx, gy, gz],  # IMU0
#     [ax, ay, az, gx, gy, gz],  # IMU1
#     ...
#     [ax, ay, az, gx, gy, gz]   # IMU8
#   ]
# }