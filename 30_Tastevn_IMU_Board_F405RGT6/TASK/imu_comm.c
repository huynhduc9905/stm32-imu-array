#include "imu_comm.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "icm42670.h"
#include "lpf.h"
#include "gyro_calib.h"
#include "cfg_flash.h"

extern LowPassFilter filter[9][6];
extern UART_HandleTypeDef huart1;
extern icm42670_t icm[9];
extern uint8_t mode;

uint8_t rx_byte;
int active_imu = 0;
char uart_buf[128];
char rx_buffer[RX_BUF_SIZE];
uint8_t rx_index = 0;

float accel_value = 0.0f;
float ax_f, ay_f, az_f;

void process_command(char *cmd) {
    if (strncmp(cmd, "SET", 3) == 0) {
        char *val_str = cmd + 3;
        while (*val_str == ' ') val_str++;

        float v = strtof(val_str, NULL);
        accel_value = v;
        cfg_save();

    } else if (strncmp(cmd, "GET", 3) == 0) {
        char buf[64];
        snprintf(buf, sizeof(buf), "ACCEL=%.6f\r\n", accel_value);
        HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)strlen(buf), 100);

    } else if (cmd[0] >= 'A' && cmd[0] <= 'I') {
        active_imu = cmd[0] - 'A';
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    if (rx_byte == '\n' || rx_byte == '\r') {
      rx_buffer[rx_index] = '\0';
      if (rx_index > 0) { process_command(rx_buffer); }
      rx_index = 0;
      memset(rx_buffer, 0, RX_BUF_SIZE);
    } else {
      if (rx_index < RX_BUF_SIZE - 1) {
        rx_buffer[rx_index++] = rx_byte;
      } else {
        rx_index = 0;
        memset(rx_buffer, 0, RX_BUF_SIZE);
      }
    }
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

void IMU_SendData(void) {
    int16_t acc[3], gyro[3];
    icm42670_read_raw_accel(&icm[active_imu], acc);
    icm42670_read_raw_gyro(&icm[active_imu], gyro);

    ax_f = lpf_update(&filter[active_imu][0], (float)acc[0]);
    ay_f = lpf_update(&filter[active_imu][1], (float)acc[1]);
    az_f = lpf_update(&filter[active_imu][2], (float)acc[2]);
    float gx_f = lpf_update(&filter[active_imu][3], (float)gyro[0]);
    float gy_f = lpf_update(&filter[active_imu][4], (float)gyro[1]);
    float gz_f = lpf_update(&filter[active_imu][5], (float)gyro[2]);

    int len = snprintf(uart_buf, sizeof(uart_buf),
                       "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
                       (double)ax_f, (double)ay_f, (double)az_f,
                       (double)gx_f, (double)gy_f, (double)gz_f);

    if (len < 0) return;
    if (len > (int)sizeof(uart_buf)) len = sizeof(uart_buf);

    HAL_UART_Transmit(&huart1, (uint8_t *)uart_buf, (uint16_t)len, 100);
}
