import serial, time, re, statistics

# ================== CONFIG ==================
PORT = "COM3"          # Đổi cho đúng
BAUD = 115200
DURATION = 30.0        # giây
EMA_ALPHA = 0.1        # hệ số làm mượt EMA cho drift (0.05..0.2)
# Nếu muốn ra offset theo "raw counts" để gán GYRO_OFFSET[..][2], set LSB/dps tại full-scale bạn dùng.
# Với nhiều IMU FS=500 dps thường ~65.5 LSB/dps (hãy sửa theo datasheet con bạn).
SENS_LSB_PER_DPS = None   # ví dụ 65.5, hoặc để None nếu không muốn tính
# ============================================

# regex bắt số sau 'Y' (cho chuỗi kiểu: "R10.12345, P-0.00012, Y123.45678")
re_yaw = re.compile(r'Y\s*([+-]?\d+(?:\.\d+)?)')

def unwrap_deg(prev_deg, curr_deg):
    """Unwrap góc độ để tránh nhảy 360° khi qua biên."""
    d = curr_deg - prev_deg
    while d > 180.0:  d -= 360.0
    while d < -180.0: d += 360.0
    return prev_deg + d  # trả về curr_deg đã unwrapped (liên tục)

def main():
    ser = serial.Serial(PORT, BAUD, timeout=1)
    print(f"Đang đọc yaw trên {PORT} trong {DURATION:.0f}s ...")

    t0 = time.time()
    last_t = None
    last_yaw = None   # yaw đã unwrap
    ema_drift = None  # deg/s
    drift_list = []   # lưu dyaw/dt từng mẫu (để tính median)
    yaw0 = None
    yawN = None

    # làm sạch buffer một chút
    time.sleep(0.05)
    ser.reset_input_buffer()

    while True:
        if time.time() - t0 >= DURATION:
            break

        line = ser.readline().decode(errors="ignore").strip()
        if not line:
            continue

        m = re_yaw.search(line)
        if not m:
            # không có 'Y...' -> bỏ
            continue

        try:
            yaw_curr = float(m.group(1))  # deg
        except:
            continue

        now = time.time()
        if last_yaw is None:
            # lần đầu
            last_yaw = yaw_curr
            yaw0 = yaw_curr
            last_t = now
            continue

        # unwrap
        yaw_unwrapped = unwrap_deg(last_yaw, yaw_curr)

        dt = now - last_t
        if dt <= 0:
            # tránh chia 0
            last_t = now
            last_yaw = yaw_unwrapped
            continue

        dyaw = yaw_unwrapped - last_yaw
        drift = dyaw / dt  # deg/s: + nghĩa là yaw tăng dần theo thời gian (trôi dương)

        # EMA cho drift
        if ema_drift is None:
            ema_drift = drift
        else:
            ema_drift = EMA_ALPHA * drift + (1.0 - EMA_ALPHA) * ema_drift

        drift_list.append(drift)
        yawN = yaw_unwrapped

        last_t = now
        last_yaw = yaw_unwrapped

    ser.close()

    if yaw0 is None or yawN is None or len(drift_list) == 0:
        print("Không đủ dữ liệu yaw hợp lệ.")
        return

    total_drift_deg = yawN - yaw0           # trôi tổng trong 30s (deg)
    median_drift = statistics.median(drift_list)  # deg/s (khá robust)
    ema_final = ema_drift                   # deg/s

    # Offset đề xuất để TRỪ vào gyro-Z (đơn vị deg/s)
    # Vì yaw tăng do bias dương ở gz, nên offset cần trừ ≈ tốc độ trôi.
    offset_dps = ema_final

    # Nếu muốn in ra offset theo LSB (raw counts) cho GYRO_OFFSET[..][2]
    if SENS_LSB_PER_DPS is not None:
        offset_lsb = offset_dps * SENS_LSB_PER_DPS
    else:
        offset_lsb = None

    print("\n=== KẾT QUẢ (tập trung yaw) ===")
    print(f"Số mẫu hợp lệ: {len(drift_list)+1}")
    print(f"Tổng trôi (deg) trong {DURATION:.0f}s: {total_drift_deg:.6f}")
    print(f"Tốc độ trôi (median) deg/s:          {median_drift:.6f}")
    print(f"Tốc độ trôi (EMA) deg/s:             {ema_final:.6f}")
    print("\n--- Offset đề xuất để TRỪ ---")
    print(f"Yaw drift ~ {offset_dps:.6f} deg/s  (trừ giá trị này ở gyro-Z)")
    if offset_lsb is not None:
        print(f"≈ {offset_lsb:.2f} LSB (nếu FS=500 dps và SENS={SENS_LSB_PER_DPS})")
        print("=> Gợi ý gán: GYRO_OFFSET[imu_index][2] = {:.2f}".format(offset_lsb))
    else:
        print("Nếu cần offset theo LSB, đặt SENS_LSB_PER_DPS theo datasheet rồi chạy lại.")

if __name__ == "__main__":
    main()
