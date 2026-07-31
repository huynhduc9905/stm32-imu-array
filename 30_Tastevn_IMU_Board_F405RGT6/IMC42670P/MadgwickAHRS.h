/**
 * @file    MadgwickAHRS.h
 * @brief   Header file for Madgwick's IMU and AHRS algorithms with STM32 wrapper for ICM42670.
 * @author  SOH Madgwick
 * @date    2011-2012 (modified for STM32 project 2025)
 */

#ifndef MADGWICK_AHRS_H
#define MADGWICK_AHRS_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

  //----------------------------------------------------------------------------------------------------
  // Global variables

  extern volatile float beta; /**< 2 * proportional gain (Kp) */
  extern volatile float q0;   /**< Quaternion component q0 */
  extern volatile float q1;   /**< Quaternion component q1 */
  extern volatile float q2;   /**< Quaternion component q2 */
  extern volatile float q3;   /**< Quaternion component q3 */

  //---------------------------------------------------------------------------------------------------
  // Function declarations

  /**
 * @brief   IMU-only Madgwick update (accelerometer + gyroscope)
 * @param   gx Gyroscope X axis in rad/s
 * @param   gy Gyroscope Y axis in rad/s
 * @param   gz Gyroscope Z axis in rad/s
 * @param   ax Accelerometer X axis in g
 * @param   ay Accelerometer Y axis in g
 * @param   az Accelerometer Z axis in g
 */
  void MadgwickAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az);

  /**
 * @brief   Convert raw data (ICM42670, ±8g, ±500dps) and update Madgwick filter
 */
  void IMU_UpdateAHRS(void);

  /**
 * @brief   Get Euler angles (deg) from quaternion
 * @param   roll Output roll angle in degrees
 * @param   pitch Output pitch angle in degrees
 * @param   yaw Output yaw angle in degrees
 */
  void IMU_GetEulerDeg(void);
	void IMU_UpdateAHRS_Average9_GetEuler(void);

#ifdef __cplusplus
}
#endif

#endif /* MADGWICK_AHRS_H */
