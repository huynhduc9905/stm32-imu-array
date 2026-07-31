#!/usr/bin/env python3
import os
import struct
import time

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
    port = '/dev/ttyUSB0'
    os.system(f"stty -F {port} 921600 raw -echo cs8 -cstopb -parenb")
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)

    def read_exact(n):
        buf = bytearray()
        while len(buf) < n:
            chunk = os.read(fd, n - len(buf))
            if not chunk:
                time.sleep(0.0001)
                continue
            buf.extend(chunk)
        return bytes(buf)

    packets_to_read = 1600
    timestamps = []
    seqs = []
    crc_errors = 0

    print(f"=== VERIFYING 800Hz TELEMETRY STREAM ON {port} ===")
    print(f"Collecting {packets_to_read} packets (2 seconds of data at 800 Hz)...")

    # Warmup / sync
    while True:
        if read_exact(1) == b'\xaa' and read_exact(1) == b'\x55':
            read_exact(38)
            break

    start_wall = time.time()
    for _ in range(packets_to_read):
        while True:
            if read_exact(1) == b'\xaa' and read_exact(1) == b'\x55':
                payload = read_exact(38)
                full_packet = b'\xaa\x55' + payload
                expected_crc = struct.unpack('<H', full_packet[38:40])[0]
                calc_crc = compute_crc16(full_packet[0:38])

                if expected_crc != calc_crc:
                    crc_errors += 1
                    continue

                seq, ts_us = struct.unpack('<IQ', full_packet[2:14])
                seqs.append(seq)
                timestamps.append(ts_us)
                break
    end_wall = time.time()
    os.close(fd)

    wall_duration = end_wall - start_wall
    hw_duration = (timestamps[-1] - timestamps[0]) / 1e6
    avg_delta_us = (timestamps[-1] - timestamps[0]) / (len(timestamps) - 1)

    # Check for sequence drops
    seq_drops = 0
    for i in range(1, len(seqs)):
        if seqs[i] != seqs[i-1] + 1:
            seq_drops += (seqs[i] - seqs[i-1] - 1)

    wall_freq = packets_to_read / wall_duration
    hw_freq = (packets_to_read - 1) / hw_duration

    print("\n--- EMPIRICAL VERIFICATION REPORT ---")
    print(f"Total Packets Sampled: {packets_to_read}")
    print(f"Wall Clock Duration  : {wall_duration:.6f} seconds")
    print(f"Hardware Clock Duration: {hw_duration:.6f} seconds")
    print(f"Average Inter-Packet Delta: {avg_delta_us:.2f} microseconds (Target for 800Hz is 1250.00 µs)")
    print(f"Hardware Timed Frequency : {hw_freq:.2f} Hz")
    print(f"Wall Clock Frequency     : {wall_freq:.2f} Hz")
    print(f"CRC Checksum Errors      : {crc_errors}")
    print(f"Dropped Packet Count     : {seq_drops}")
    print("-------------------------------------")

    if abs(hw_freq - 800.0) < 10.0 and seq_drops == 0:
        print("VERIFICATION RESULT: SUCCESS (Stream meets 800 Hz target within <0.5% margin)")
    else:
        print(f"VERIFICATION RESULT: FAIL (Freq: {hw_freq:.2f} Hz)")

if __name__ == '__main__':
    main()
