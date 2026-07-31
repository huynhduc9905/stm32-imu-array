import pandas as pd
import numpy as np
from datetime import datetime

# File log chứa dữ liệu tất cả IMU
filename = "imu_all.csv"

# Đọc dữ liệu
df = pd.read_csv(filename)

# Gom theo imu_id và tính mean cho gx,gy,gz
gyro_offsets = df.groupby("imu_id")[["gx", "gy", "gz"]].mean().to_numpy()

print("Gyro offsets (rad/s) cho từng IMU:\n", gyro_offsets)

# Xuất ra file header
out_file = "gyro_calib.h"
now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")

with open(out_file, "w", encoding="utf-8") as f:
    f.write("#pragma once\n\n")
    f.write("// =============================================\n")
    f.write("// Gyroscope Calibration Offsets for 9 IMUs\n")
    f.write(f"// Generated on: {now}\n")
    f.write("// Units: raw int16 or rad/s depending on logger\n")
    f.write("// Apply as: gyro_cal[i] = gyro_raw[i] - GYRO_OFFSET[imu_id][i]\n")
    f.write("// =============================================\n\n")

    f.write("static const float GYRO_OFFSET[9][3] = {\n")
    for i, row in enumerate(gyro_offsets):
        f.write(f"    {{{row[0]:.6f}f, {row[1]:.6f}f, {row[2]:.6f}f}}, // IMU {i}\n")
    f.write("};\n")

print(f"\n✅ Gyro offsets saved to {out_file}")
