#pragma once
#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file imu_comm.h
 * @brief UART command processing and IMU data transmission library.
 *
 * This library handles UART command parsing (SET/GET/IMU selection) and
 * periodic sending of filtered IMU sensor data via UART.
 */

#define RX_BUF_SIZE 64  /**< Size of UART RX buffer */

/** 
 * @brief Currently active IMU index (0–8).
 */
extern int active_imu;

/**
 * @brief Latest filtered accelerometer values.
 */
extern float ax_f, ay_f, az_f;

/**
 * @brief Global acceleration threshold value.
 */
extern float accel_value;

/**
 * @brief Process a command string received over UART.
 *
 * Supported commands:
 * - "SET <value>" : Update accel_value and save to Flash.
 * - "GET"         : Send accel_value via UART.
 * - "A".."I"      : Select active IMU index.
 *
 * @param cmd Null-terminated command string.
 */
void process_command(char *cmd);

/**
 * @brief UART receive complete callback handler.
 *
 * Should be called from HAL_UART_RxCpltCallback().
 *
 * @param huart Pointer to UART handle.
 */
void IMU_UART_RxCpltCallback(UART_HandleTypeDef *huart);

/**
 * @brief Send filtered IMU data (Accel + Gyro) via UART.
 *
 * This function reads raw data from the selected IMU, applies low-pass
 * filters, and transmits formatted values as CSV over UART.
 */
void IMU_SendData(void);

#ifdef __cplusplus
}
#endif
