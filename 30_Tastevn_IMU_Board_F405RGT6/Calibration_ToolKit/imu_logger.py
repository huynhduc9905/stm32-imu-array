import serial, csv, time, os

PORT = "COM9"
BAUD = 921600
DURATION = 120
IMU_COUNT = 9

ser = serial.Serial(PORT, BAUD, timeout=1)

fname = "imu_moving.csv"

header = ["t"]
for i in range(IMU_COUNT):
    header += [f"imu{i}_ax", f"imu{i}_ay", f"imu{i}_az", f"imu{i}_gx", f"imu{i}_gy", f"imu{i}_gz"]

def parse_record(cols):
    """
    Trả về (imu_id:int, vals:(6 ints)) hoặc None
    Hỗ trợ:
      - [id, ax, ay, az, gx, gy, gz]
      - [IMU9, id, ax, ay, az, gx, gy, gz]
    """
    if len(cols) == 7:
        # id, ax..gz
        imu_id = int(cols[0])
        vals = tuple(map(int, cols[1:7]))
        return imu_id, vals

    if len(cols) == 8 and cols[0].upper().startswith("IMU"):
        # IMU9, id, ax..gz
        imu_id = int(cols[1])
        vals = tuple(map(int, cols[2:8]))
        return imu_id, vals

    return None

with open(fname, "w", newline="") as f:
    writer = csv.writer(f)
    writer.writerow(header)

    print(f">>> Logging WIDE {IMU_COUNT} IMUs for {DURATION}s ...")
    t0 = time.time()

    while time.time() - t0 < DURATION:
        line = ser.readline().decode(errors="ignore").strip()
        if not line:
            continue

        parts = [p.strip() for p in line.split(";") if p.strip()]
        frame = {}  # imu_id -> (ax,ay,az,gx,gy,gz)

        for p in parts:
            cols = [c.strip() for c in p.split(",")]
            try:
                parsed = parse_record(cols)
                if not parsed:
                    continue
                imu_id, vals = parsed
                if 0 <= imu_id < IMU_COUNT:
                    frame[imu_id] = vals
            except Exception:
                continue

        # CHỈ ghi khi đủ 0..8
        if len(frame) != IMU_COUNT:
            continue

        now = time.time() - t0
        row = [f"{now:.6f}"]
        for i in range(IMU_COUNT):
            ax, ay, az, gx, gy, gz = frame[i]   # dựa vào imu_id để điền đúng cột
            row += [ax, ay, az, gx, gy, gz]

        writer.writerow(row)
        f.flush()

ser.close()
print("✅ Done. CSV:", os.path.abspath(fname))
