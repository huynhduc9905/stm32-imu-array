#!/usr/bin/env python3
import os
import struct
import time
import sys

def compute_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= (byte << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
    os.system(f"stty -F {port} 921600 raw -echo cs8 -cstopb -parenb")

    print(f"Reading from {port} at 921,600 baud...")
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)

    packet_count = 0
    crc_errors = 0
    start_time = time.time()

    def read_exact(n):
        buf = bytearray()
        while len(buf) < n:
            chunk = os.read(fd, n - len(buf))
            if not chunk:
                time.sleep(0.001)
                continue
            buf.extend(chunk)
        return bytes(buf)

    try:
        while True:
            # Look for 2-byte header 0xAA 0x55
            b1 = read_exact(1)
            if b1 != b'\xaa':
                continue
            b2 = read_exact(1)
            if b2 != b'\x55':
                continue

            # Read remaining 38 bytes of 40-byte packet
            payload = read_exact(38)
            full_packet = b'\xaa\x55' + payload

            expected_crc = struct.unpack('<H', full_packet[38:40])[0]
            calc_crc = compute_crc16(full_packet[0:38])

            if expected_crc != calc_crc:
                crc_errors += 1
                if crc_errors % 10 == 0:
                    print(f"[CRC ERROR] Calc: 0x{calc_crc:04X}, Expected: 0x{expected_crc:04X}")
                continue

            seq, ts_us, ax, ay, az, gx, gy, gz = struct.unpack('<IQffffff', full_packet[2:38])
            packet_count += 1

            if packet_count % 50 == 0:
                elapsed = time.time() - start_time
                rate = packet_count / elapsed if elapsed > 0 else 0
                print(f"[{seq:06d}] TS: {ts_us:12d} us | "
                      f"Accel: ({ax:+7.3f}, {ay:+7.3f}, {az:+7.3f}) m/s² | "
                      f"Gyro: ({gx:+7.3f}, {gy:+7.3f}, {gz:+7.3f}) rad/s | "
                      f"Stream: {rate:5.1f} Hz")
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        os.close(fd)

if __name__ == '__main__':
    main()
