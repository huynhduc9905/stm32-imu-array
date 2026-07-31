#pragma once
#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"
#include "soft_spi.h"

/* ===== Register map (gi? nguyên t? b?n b?n g?i) ===== */
#define ICM42670_MCLK_RDY                0x00
#define ICM42670_DEVICE_CONFIG           0x01
#define ICM42670_SIGNAL_PATH_REST        0x02
#define ICM42670_DRIVE_CONFIG1           0x03
#define ICM42670_DRIVE_CONFIG2           0x04
#define ICM42670_DRIVE_CONFIG3           0x05
#define ICM42670_INT_CONFIG              0x06
#define ICM42670_TEMP_DATA1              0x09
#define ICM42670_TEMP_DATA0              0x0A
#define ICM42670_ACCEL_DATA_X1           0x0B
#define ICM42670_ACCEL_DATA_X0           0x0C
#define ICM42670_ACCEL_DATA_Y1           0x0D
#define ICM42670_ACCEL_DATA_Y0           0x0E
#define ICM42670_ACCEL_DATA_Z1           0x0F
#define ICM42670_ACCEL_DATA_Z0           0x10
#define ICM42670_GYRO_DATA_X1            0x11
#define ICM42670_GYRO_DATA_X0            0x12
#define ICM42670_GYRO_DATA_Y1            0x13
#define ICM42670_GYRO_DATA_Y0            0x14
#define ICM42670_GYRO_DATA_Z1            0x15
#define ICM42670_GYRO_DATA_Z0            0x16
#define ICM42670_TMST_FSYNCH             0x17
#define ICM42670_TMST_FSYNCL             0x18
#define ICM42670_APEX_DATA4              0x1D
#define ICM42670_APEX_DATA5              0x1E
#define ICM42670_PWR_MGMT0               0x1F
#define ICM42670_GYRO_CONFIG0            0x20
#define ICM42670_ACCEL_CONFIG0           0x21
#define ICM42670_TEMP_CONFIG0            0x22
#define ICM42670_GYRO_CONFIG1            0x23
#define ICM42670_ACCEL_CONFIG1           0x24
#define ICM42670_APEX_CONFIG0            0x25
#define ICM42670_APEX_CONFIG1            0x26
#define ICM42670_WOM_CONFIG              0x27
#define ICM42670_FIFO_CONFIG1            0x28
#define ICM42670_FIFO_CONFIG2            0x29
#define ICM42670_FIFO_CONFIG3            0x30
#define ICM42670_INT_SOURCE0             0x2B
#define ICM42670_INT_SOURCE1             0x2C
#define ICM42670_INT_SOURCE3             0x2D
#define ICM42670_INT_SOURCE4             0x2E
#define ICM42670_FIFO_LOST_PKT0          0x2F
#define ICM42670_FIFO_LOST_PKT1          0x30
#define ICM42670_APEX_DATA0              0x31
#define ICM42670_APEX_DATA1              0x32
#define ICM42670_APEX_DATA2              0x33
#define ICM42670_APEX_DATA3              0x34
#define ICM42670_INTF_CONFIG0            0x35
#define ICM42670_INTF_CONFIG1            0x36
#define ICM42670_INT_STATUS_DRDY         0x39
#define ICM42670_INT_STATUS              0x3A
#define ICM42670_INT_STATUS2             0x3B
#define ICM42670_INT_STATUS3             0x3C
#define ICM42670_FIFO_COUNTH             0x3D
#define ICM42670_FIFO_COUNTL             0x3E
#define ICM42670_FIFO_DATA               0x3F
#define ICM42670_WHO_AM_I                0x75
#define ICM42670_BLK_SEL_W               0x79
#define ICM42670_MADDR_W                 0x7A
#define ICM42670_M_W                     0x7B
#define ICM42670_BLK_SEL_R               0x7C
#define ICM42670_MADDR_R                 0x7D
#define ICM42670_M_R                     0x7E

/* USER BANK 1 (trích c?n dùng) */
#define ICM42670_TMST_CONFIG1            0x00
#define ICM42670_SENSOR_CONFIG3          0x06
#define ICM42670_ST_CONFIG               0x13
#define ICM42670_ST_STATUS1              0x63
#define ICM42670_ST_STATUS2              0x64
#define ICM42670_FDR_CONFIG              0x66
#define ICM42670_APEX_CONFIG12           0x67

/* Pre-defined settings (gi? nguyên macro) */
#define ICM42670_GYRO_RANGE_250		(0b11 << 5)
#define ICM42670_GYRO_RANGE_500		(0b10 << 5)
#define ICM42670_GYRO_RANGE_1000	(0b01 << 5)
#define ICM42670_GYRO_RANGE_2000	(0b00 << 5)
#define ICM42670_GYRO_ODR_12		0b1100
#define ICM42670_GYRO_ODR_25		0b1011
#define ICM42670_GYRO_ODR_50		0b1010
#define ICM42670_GYRO_ODR_100		0b1001
#define ICM42670_GYRO_ODR_200		0b1000
#define ICM42670_GYRO_ODR_400		0b0111
#define ICM42670_GYRO_ODR_800		0b0110
#define ICM42670_GYRO_ODR_1600		0b0101
#define ICM42670_GYRO_LPF_16HZ		0b0111
#define ICM42670_GYRO_LPF_25HZ		0b0110
#define ICM42670_GYRO_LPF_34HZ		0b0101
#define ICM42670_GYRO_LPF_53HZ		0b0100
#define ICM42670_GYRO_LPF_73HZ		0b0011
#define ICM42670_GYRO_LPF_121HZ		0b0010
#define ICM42670_GYRO_LPF_180HZ		0b0001
#define ICM42670_GYRO_LPF_DISABLE	0b0000
#define ICM42670_ACCEL_RANGE_2		(0b11 << 5)
#define ICM42670_ACCEL_RANGE_4		(0b10 << 5)
#define ICM42670_ACCEL_RANGE_8		(0b01 << 5)
#define ICM42670_ACCEL_RANGE_16		(0b00 << 5)
#define ICM42670_ACCEL_ODR_12		0b1100
#define ICM42670_ACCEL_ODR_25		0b1011
#define ICM42670_ACCEL_ODR_50		0b1010
#define ICM42670_ACCEL_ODR_100		0b1001
#define ICM42670_ACCEL_ODR_200		0b1000
#define ICM42670_ACCEL_ODR_400		0b0111
#define ICM42670_ACCEL_ODR_800		0b0110
#define ICM42670_ACCEL_ODR_1600		0b0101
#define ICM42670_ACCEL_LPF_16HZ		0b0111
#define ICM42670_ACCEL_LPF_25HZ		0b0110
#define ICM42670_ACCEL_LPF_34HZ		0b0101
#define ICM42670_ACCEL_LPF_53HZ		0b0100
#define ICM42670_ACCEL_LPF_73HZ		0b0011
#define ICM42670_ACCEL_LPF_121HZ	0b0010
#define ICM42670_ACCEL_LPF_180HZ	0b0001
#define ICM42670_ACCEL_LPF_DISABLE	0b0000

/**
 * @brief ICM42670 device configuration parameters.
 */
typedef struct {
    uint8_t   dev_idx;       /**< Device index in Soft-SPI CS list (0..8). */
    uint32_t  timeout_ms;    /**< Timeout in milliseconds (reserved, not used yet). */
    uint8_t   accel_range;   /**< Accelerometer range (use macros like ICM42670_ACCEL_RANGE_4). */
    uint8_t   accel_odr;     /**< Accelerometer output data rate (use macros like ICM42670_ACCEL_ODR_400). */
    uint8_t   accel_lpf;     /**< Accelerometer low-pass filter setting. */
    uint8_t   gyro_range;    /**< Gyroscope range (use macros like ICM42670_GYRO_RANGE_1000). */
    uint8_t   gyro_odr;      /**< Gyroscope output data rate. */
    uint8_t   gyro_lpf;      /**< Gyroscope low-pass filter setting. */
} icm42670_config_t;

/**
 * @brief ICM42670 device instance.
 */
typedef struct {
    icm42670_config_t cfg;   /**< Configuration parameters. */
    int16_t accel_off[3];    /**< Accelerometer offset [X, Y, Z]. */
    int16_t gyro_off[3];     /**< Gyroscope offset [X, Y, Z]. */
} icm42670_t;

/**
 * @brief Initialize the ICM42670 device.
 * @param dev Pointer to device instance.
 * @param cfg Pointer to configuration parameters.
 * @return HAL_OK on success, HAL_ERROR on failure (e.g., wrong WHO_AM_I).
 */
HAL_StatusTypeDef icm42670_init(icm42670_t *dev, const icm42670_config_t *cfg);

/**
 * @brief Put the device into sleep mode (disable accel/gyro).
 * @param dev Pointer to device instance.
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_sleep(icm42670_t *dev);

/**
 * @brief Wake up the device (enable accel/gyro in LN mode).
 * @param dev Pointer to device instance.
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_wakeup(icm42670_t *dev);

/**
 * @brief Write a single register.
 * @param dev Pointer to device instance.
 * @param reg Register address.
 * @param val Value to write.
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_write_reg(icm42670_t *dev, uint8_t reg, uint8_t val);

/**
 * @brief Read one or more registers.
 * @param dev Pointer to device instance.
 * @param reg Start register address.
 * @param buf Pointer to data buffer for read values.
 * @param len Number of bytes to read.
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_read_regs (icm42670_t *dev, uint8_t reg, uint8_t *buf, uint16_t len);

/**
 * @brief Read the WHO_AM_I register (0x75).
 * @param dev Pointer to device instance.
 * @param who Pointer to store WHO_AM_I value.
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_read_whoami(icm42670_t *dev, uint8_t *who);

/**
 * @brief Read raw accelerometer data.
 * @param dev Pointer to device instance.
 * @param out_xyz Output array [X, Y, Z] raw values (offset corrected).
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_read_raw_accel(icm42670_t *dev, int16_t out_xyz[3]);

/**
 * @brief Read raw gyroscope data.
 * @param dev Pointer to device instance.
 * @param out_xyz Output array [X, Y, Z] raw values (offset corrected).
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_read_raw_gyro (icm42670_t *dev, int16_t out_xyz[3]);

/**
 * @brief Read raw temperature data.
 * @param dev Pointer to device instance.
 * @param out_temp_raw Output raw temperature value.
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_read_raw_temp (icm42670_t *dev, int16_t *out_temp_raw);

/**
 * @brief Set accelerometer offset values in RAM.
 * @param dev Pointer to device instance.
 * @param off_xyz Input offset array [X, Y, Z].
 */
void icm42670_set_accel_offset(icm42670_t *dev, const int16_t off_xyz[3]);

/**
 * @brief Set gyroscope offset values in RAM.
 * @param dev Pointer to device instance.
 * @param off_xyz Input offset array [X, Y, Z].
 */
void icm42670_set_gyro_offset (icm42670_t *dev, const int16_t off_xyz[3]);

/**
 * @brief Get current accelerometer offset values.
 * @param dev Pointer to device instance.
 * @param out_xyz Output offset array [X, Y, Z].
 */
void icm42670_get_accel_offset(const icm42670_t *dev, int16_t out_xyz[3]);

/**
 * @brief Get current gyroscope offset values.
 * @param dev Pointer to device instance.
 * @param out_xyz Output offset array [X, Y, Z].
 */
void icm42670_get_gyro_offset (const icm42670_t *dev, int16_t out_xyz[3]);

/**
 * @brief Compute accelerometer offset by averaging samples.
 * @param dev Pointer to device instance.
 * @param samples Number of samples to average.
 * @param out_xyz Output computed offset [X, Y, Z].
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_compute_accel_offset(icm42670_t *dev, uint16_t samples, int16_t out_xyz[3]);

/**
 * @brief Compute gyroscope offset by averaging samples.
 * @param dev Pointer to device instance.
 * @param samples Number of samples to average.
 * @param out_xyz Output computed offset [X, Y, Z].
 * @return HAL_OK on success.
 */
HAL_StatusTypeDef icm42670_compute_gyro_offset (icm42670_t *dev, uint16_t samples, int16_t out_xyz[3]);

#ifdef __cplusplus
}
#endif
