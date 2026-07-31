#pragma once

// =============================================
// Gyroscope Calibration Offsets for 9 IMUs
// Generated on: 2025-08-27 10:54:18
// Units: raw int16 or rad/s depending on logger
// Apply as: gyro_cal[i] = gyro_raw[i] - GYRO_OFFSET[imu_id][i]
// =============================================

static const float GYRO_OFFSET[9][3] = {
    {-31.654184f, 27.930319f, 0.391072f}, // IMU 0
    {-263.831446f, 72.024311f, -16.068422f}, // IMU 1
    {-44.666296f, -1.763395f, -3.643139f}, // IMU 2
    {-0.794043f, 21.671318f, -24.389039f}, // IMU 3
    {-31.316446f, -43.921259f, -14.878277f}, // IMU 4
    {-69.746485f, -32.489538f, 9.395470f}, // IMU 5
    {-14.594963f, 3.669634f, -93.751400f}, // IMU 6
    {-49.695550f, 37.371691f, 12.528328f}, // IMU 7
    {-139.377055f, 35.504614f, 28.460381f}, // IMU 8
};
