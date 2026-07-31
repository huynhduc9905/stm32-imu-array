/**
 * @file    MadgwickAHRS.c
 * @brief   Madgwick IMU/AHRS implementation + STM32 wrappers for ICM42670 (±8g, ±500 dps).
 *          English-only comments and Doxygen.
 * @author  SOH Madgwick
 * @date    2011–2012 (adapted 2025 for STM32 project)
 */

#include <math.h>
#include <stdint.h>
#include "MadgwickAHRS.h"
#include "lpf.h"
#include "main.h"
#include "ICM42670.h"
#include <stdio.h>
#include <string.h>

// ===================================================================================================
// Configuration
// ===================================================================================================

#define SAMPLE_FREQ 400.0f /**< Sample frequency in Hz */
#define INV_SAMPLE_FREQ (1.0f / SAMPLE_FREQ)
#define BETA_DEFAULT 2.0f /**< 2 * proportional gain */

#define ACCEL_SENS_8G (4096.0f)  /**< LSB/g for ±8g */
#define GYRO_SENS_500DPS (65.5f) /**< LSB/(deg/s) for ±500 dps */

#define DEG2RAD (0.01745329252f) /**< p/180 */
#define RAD2DEG (57.2957795f)    /**< 180/p */

#define AngleZ_Offset 0.168001

// ===================================================================================================
// Global state
// ===================================================================================================

/**< Low-pass filters for 9 IMUs, 6 channels each: [ax, ay, az, gx, gy, gz] */
LowPassFilter filter[9][6];

extern UART_HandleTypeDef huart1;
extern char uart_buf[1024];
extern float GYRO_OFFSET[9][3];

void filter_init_all(float alpha) {
	for (int i = 0; i < 9; ++i) {
		for (int ch = 0; ch < 6; ++ch) {
			lpf_init(&filter[i][ch], alpha);
		}
	}
}

/**< Raw accelerometer (ICM42670) for 9 IMUs */
int16_t raw_acc[9][3];

/**< Raw gyroscope (ICM42670) for 9 IMUs */
int16_t raw_gyro[9][3];

/**< Filtered data: [imu][ax, ay, az, gx, gy, gz] (still in raw-unit scale after LPF) */
float imu_data[9][6];

volatile float beta = BETA_DEFAULT; /**< 2 * proportional gain (Kp) */
volatile float q0 = 1.0f;           /**< Quaternion component q0 */
volatile float q1 = 0.0f;           /**< Quaternion component q1 */
volatile float q2 = 0.0f;           /**< Quaternion component q2 */
volatile float q3 = 0.0f;           /**< Quaternion component q3 */

float roll, pitch, yaw;

extern icm42670_t icm[9];
extern uint8_t imu_address[9];
extern uint8_t imu_ok[9];

// ===================================================================================================
// Local utilities
// ===================================================================================================

/**
 * @brief Fast inverse square root: 1/sqrt(x).
 */
static inline float invSqrt(float x) {
  float halfx = 0.5f * x;
  float y = x;
  long i = *(long *)&y;
  i = 0x5f3759df - (i >> 1);
  y = *(float *)&i;
  y = y * (1.5f - (halfx * y * y));
  return y;
}

// ===================================================================================================
// Madgwick core
// ===================================================================================================

/**
 * @brief   AHRS update (gyro + accel + mag). If magnetometer is invalid, falls back to IMU update.
 * @param   gx,gy,gz Gyroscope in rad/s
 * @param   ax,ay,az Accelerometer in g
 * @param   mx,my,mz Magnetometer (arbitrary units)
 */
void MadgwickAHRSupdate(float gx, float gy, float gz,
                        float ax, float ay, float az,
                        float mx, float my, float mz) {
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float hx, hy;
  float _2q0mx, _2q0my, _2q0mz, _2q1mx;
  float _2bx, _2bz, _4bx, _4bz;
  float _2q0, _2q1, _2q2, _2q3;
  float _2q0q2, _2q2q3;
  float q0q0, q0q1, q0q2, q0q3;
  float q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;

  // Fallback to IMU update if magnetometer is invalid
  if ((mx == 0.0f) && (my == 0.0f) && (mz == 0.0f)) {
    MadgwickAHRSupdateIMU(gx, gy, gz, ax, ay, az);
    return;
  }

  // Quaternion rate from gyroscope
  qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

  // Only compute feedback if accelerometer is valid
  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
    // Normalize accelerometer
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // Normalize magnetometer
    recipNorm = invSqrt(mx * mx + my * my + mz * mz);
    mx *= recipNorm;
    my *= recipNorm;
    mz *= recipNorm;

    // Auxiliary variables
    _2q0mx = 2.0f * q0 * mx;
    _2q0my = 2.0f * q0 * my;
    _2q0mz = 2.0f * q0 * mz;
    _2q1mx = 2.0f * q1 * mx;
    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;
    _2q0q2 = 2.0f * q0 * q2;
    _2q2q3 = 2.0f * q2 * q3;
    q0q0 = q0 * q0;
    q0q1 = q0 * q1;
    q0q2 = q0 * q2;
    q0q3 = q0 * q3;
    q1q1 = q1 * q1;
    q1q2 = q1 * q2;
    q1q3 = q1 * q3;
    q2q2 = q2 * q2;
    q2q3 = q2 * q3;
    q3q3 = q3 * q3;

    // Earth magnetic field reference
    hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
    hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
    _2bx = sqrtf(hx * hx + hy * hy);
    _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
    _4bx = 2.0f * _2bx;
    _4bz = 2.0f * _2bz;

    // Gradient descent step
    s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax)
         + _2q1 * (2.0f * q0q1 + _2q2q3 - ay)
         - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
         + (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
         + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

    s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax)
         + _2q0 * (2.0f * q0q1 + _2q2q3 - ay)
         - 4.0f * q1 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az)
         + _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
         + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
         + (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

    s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax)
         + _2q3 * (2.0f * q0q1 + _2q2q3 - ay)
         - 4.0f * q2 * (1.0f - 2.0f * q1q1 - 2.0f * q2q2 - az)
         + (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
         + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
         + (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

    s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax)
         + _2q2 * (2.0f * q0q1 + _2q2q3 - ay)
         + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx)
         + (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my)
         + _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);

    // Normalize gradient
    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;

    // Apply feedback
    qDot1 -= beta * s0;
    qDot2 -= beta * s1;
    qDot3 -= beta * s2;
    qDot4 -= beta * s3;
  }

  // Integrate quaternion rate
  q0 += qDot1 * INV_SAMPLE_FREQ;
  q1 += qDot2 * INV_SAMPLE_FREQ;
  q2 += qDot3 * INV_SAMPLE_FREQ;
  q3 += qDot4 * INV_SAMPLE_FREQ;

  // Normalize quaternion
  recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;
}

/**
 * @brief   IMU-only update (gyro + accel).
 * @param   gx,gy,gz Gyroscope in rad/s
 * @param   ax,ay,az Accelerometer in g
 */
void MadgwickAHRSupdateIMU(float gx, float gy, float gz,
                           float ax, float ay, float az) {
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float _2q0, _2q1, _2q2, _2q3;
  float _4q0, _4q1, _4q2, _8q1, _8q2;
  float q0q0, q1q1, q2q2, q3q3;

  // Quaternion rate from gyroscope
  qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

  // Only compute feedback if accelerometer is valid
  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
    // Normalize accelerometer
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // Auxiliary variables
    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;
    _4q0 = 4.0f * q0;
    _4q1 = 4.0f * q1;
    _4q2 = 4.0f * q2;
    _8q1 = 8.0f * q1;
    _8q2 = 8.0f * q2;
    q0q0 = q0 * q0;
    q1q1 = q1 * q1;
    q2q2 = q2 * q2;
    q3q3 = q3 * q3;

    // Gradient descent step
    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

    // Normalize gradient
    recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;

    // Apply feedback
    qDot1 -= beta * s0;
    qDot2 -= beta * s1;
    qDot3 -= beta * s2;
    qDot4 -= beta * s3;
  }

  // Integrate quaternion rate
  q0 += qDot1 * INV_SAMPLE_FREQ;
  q1 += qDot2 * INV_SAMPLE_FREQ;
  q2 += qDot3 * INV_SAMPLE_FREQ;
  q3 += qDot4 * INV_SAMPLE_FREQ;

  // Normalize quaternion
  recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;
}

// ===================================================================================================
// STM32 / ICM42670 wrappers
// ===================================================================================================

/**
 * @brief   Convert raw (±8g, ±500 dps) to units required by Madgwick, then run IMU update.
 * @param   ax_raw, ay_raw, az_raw Accelerometer raw counts
 * @param   gx_raw, gy_raw, gz_raw Gyroscope raw counts
 */

uint8_t index;
void IMU_UpdateAHRS(void) {
  // Raw accel g
  float ax = (float)imu_data[index][0] / ACCEL_SENS_8G;
  float ay = (float)imu_data[index][1] / ACCEL_SENS_8G;
  float az = (float)imu_data[index][2] / ACCEL_SENS_8G;

  // Raw gyro rad/s
  float gx = ((float)imu_data[index][3] / GYRO_SENS_500DPS) * DEG2RAD;
  float gy = ((float)imu_data[index][4] / GYRO_SENS_500DPS) * DEG2RAD;
  float gz = ((float)imu_data[index][5] / GYRO_SENS_500DPS) * DEG2RAD;

  MadgwickAHRSupdateIMU(gx, gy, gz, ax, ay, az);
}

/**
 * @brief   Get Euler angles (degrees) from the current quaternion.
 * @param   roll  Output roll angle in degrees
 * @param   pitch Output pitch angle in degrees
 * @param   yaw   Output yaw angle in degrees
 */
void IMU_GetEulerDeg(void) {
  roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD2DEG;
  pitch = asinf(2.0f * (q0 * q2 - q3 * q1)) * RAD2DEG;
  yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD2DEG;
}

/**
 * @brief   Low-pass filter all 9 IMUs into imu_data[9][6].
 *          Call this in your timer ISR after raw_acc/raw_gyro have been updated by get_data().
 *          Output: imu_data[i][0..5] = {ax, ay, az, gx, gy, gz} (filtered raw-scale values).
 */
void IMU_UpdateAll(void) {
	
  for (uint8_t i = 0; i < 9; i++) {
		if (imu_address[i] == 0x67) {
			icm42670_read_raw_accel(&icm[i], raw_acc[i]);
			icm42670_read_raw_gyro(&icm[i],  raw_gyro[i]);	
		}
		
    // Accel
    imu_data[i][0] = lpf_update(&filter[i][0], (float)raw_acc[i][0]);
    imu_data[i][1] = lpf_update(&filter[i][1], (float)raw_acc[i][1]);
    imu_data[i][2] = lpf_update(&filter[i][2], (float)raw_acc[i][2]);

    // Gyro
    imu_data[i][3] = lpf_update(&filter[i][3], (float)raw_gyro[i][0] - GYRO_OFFSET[i][0]);
		imu_data[i][4] = lpf_update(&filter[i][4], (float)raw_gyro[i][1] - GYRO_OFFSET[i][1]);
		imu_data[i][5] = lpf_update(&filter[i][5], (float)raw_gyro[i][2] - GYRO_OFFSET[i][2]);
  }
}

void IMU_UpdateAHRS_Average9_GetEuler(void) {
    // T?ng raw (counts)
    float ax_sum = 0.0f, ay_sum = 0.0f, az_sum = 0.0f;
    float gx_sum = 0.0f, gy_sum = 0.0f, gz_sum = 0.0f;

    for (int i = 0; i < 9; ++i) {
        ax_sum += imu_data[i][0];
        ay_sum += imu_data[i][1];
        az_sum += imu_data[i][2];
        gx_sum += imu_data[i][3];
        gy_sum += imu_data[i][4];
        gz_sum += imu_data[i][5];
    }

    const float invN = 1.0f / 9.0f;
		
    float ax_avg_c = ax_sum * invN;
    float ay_avg_c = ay_sum * invN;
    float az_avg_c = az_sum * invN;
    float gx_avg_c = gx_sum * invN;
    float gy_avg_c = gy_sum * invN;
    float gz_avg_c = gz_sum * invN;

    float ax = ax_avg_c / ACCEL_SENS_8G;
    float ay = ay_avg_c / ACCEL_SENS_8G;
    float az = az_avg_c / ACCEL_SENS_8G;
    float gx = (gx_avg_c / GYRO_SENS_500DPS) * DEG2RAD;
    float gy = (gy_avg_c / GYRO_SENS_500DPS) * DEG2RAD;
    float gz = (gz_avg_c / GYRO_SENS_500DPS) * DEG2RAD;

    IMU_UpdateAHRS();

		roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD2DEG;
		pitch = asinf (2.0f * (q0 * q2 - q3 * q1)) * RAD2DEG;
		yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD2DEG;
}

void IMU_SendEulerAveraged_UART(void) {
    IMU_UpdateAHRS_Average9_GetEuler();
    int len = snprintf(uart_buf, sizeof(uart_buf), "R%.2f,P%.2f,Y%.2f\r\n", roll, pitch, yaw);
    if (len < 0) return;
    if (len > (int)sizeof(uart_buf)) len = sizeof(uart_buf);
    HAL_UART_Transmit(&huart1, (uint8_t*)uart_buf, (uint16_t)len, 100);
}

/* ==================================== End of file ==================================== */