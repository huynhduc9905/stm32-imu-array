#include "ICM42670.h"
#include <string.h>

/* ==== BUS helpers: sử dụng Soft-SPI đã có ==== */

/**
 * @brief Write a register via Soft-SPI (internal helper).
 * @param dev_idx Device index in Soft-SPI CS array.
 * @param reg Register address (bit7 cleared for write).
 * @param val Value to write.
 */
static inline void bus_write(uint8_t dev_idx, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg & 0x7F, val };  // bit7=0 => write
    SoftSPI_Transfer(dev_idx, buf, NULL, 2);
}

/**
 * @brief Read one or more registers via Soft-SPI (internal helper).
 * @param dev_idx Device index in Soft-SPI CS array.
 * @param reg Start register address (bit7 set for read).
 * @param data Pointer to data buffer for read values.
 * @param len Number of bytes to read.
 */
static inline void bus_read(uint8_t dev_idx, uint8_t reg, uint8_t *data, uint16_t len) {
    uint8_t hdr = reg | 0x80; // bit7=1 => read
    SoftSPI_Select(dev_idx);
    (void)SoftSPI_TransferByte(hdr);
    for (uint16_t i = 0; i < len; ++i) {
        data[i] = SoftSPI_TransferByte(0xFF);
    }
    SoftSPI_Deselect(dev_idx);
}

/**
 * @brief Write a single register to the ICM42670.
 * @param dev Pointer to device instance.
 * @param reg Register address.
 * @param val Value to write.
 * @return HAL_OK on success, HAL_ERROR on invalid pointer.
 */
HAL_StatusTypeDef icm42670_write_reg(icm42670_t *dev, uint8_t reg, uint8_t val) {
    if (!dev) return HAL_ERROR;
    bus_write(dev->cfg.dev_idx, reg, val);
    return HAL_OK;
}

/**
 * @brief Read one or more registers from the ICM42670.
 * @param dev Pointer to device instance.
 * @param reg Start register address.
 * @param buf Pointer to data buffer for read values.
 * @param len Number of bytes to read.
 * @return HAL_OK on success, HAL_ERROR on invalid pointer.
 */
HAL_StatusTypeDef icm42670_read_regs(icm42670_t *dev, uint8_t reg, uint8_t *buf, uint16_t len) {
    if (!dev || !buf) return HAL_ERROR;
    bus_read(dev->cfg.dev_idx, reg, buf, len);
    return HAL_OK;
}

/**
 * @brief Read WHO_AM_I register (0x75) from the ICM42670.
 * @param dev Pointer to device instance.
 * @param who Pointer to store WHO_AM_I value.
 * @return HAL_OK on success, HAL_ERROR on invalid pointer.
 */
HAL_StatusTypeDef icm42670_read_whoami(icm42670_t *dev, uint8_t *who) {
    if (!dev || !who) return HAL_ERROR;
    bus_read(dev->cfg.dev_idx, ICM42670_WHO_AM_I, who, 1);
    return HAL_OK;
}

/**
 * @brief Initialize the ICM42670 sensor.
 *
 * This function checks the WHO_AM_I register, powers up the accelerometer and gyroscope,
 * and applies the provided configuration (range, ODR, LPF).
 *
 * @param dev Pointer to device instance.
 * @param cfg Pointer to configuration parameters.
 * @return HAL_OK if initialization succeeds and WHO_AM_I matches 0x67, HAL_ERROR otherwise.
 */
HAL_StatusTypeDef icm42670_init(icm42670_t *dev, const icm42670_config_t *cfg) {
    if (!dev || !cfg) return HAL_ERROR;
    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    uint8_t who = 0;
    bus_read(cfg->dev_idx, ICM42670_WHO_AM_I, &who, 1);
    if (who != 0x67) {
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 1);
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, 0);
      return HAL_OK;

    } else {
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 0);
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, 1);
		}

    /* Power up gyro + accel in LN mode (example: 0x0F) */
    bus_write(cfg->dev_idx, ICM42670_PWR_MGMT0, 0x0F);

    /* Apply range + ODR */
    uint8_t gyro_cfg0  = (cfg->gyro_range & (0x3 << 5)) | (cfg->gyro_odr & 0x0F);
    uint8_t accel_cfg0 = (cfg->accel_range & (0x3 << 5)) | (cfg->accel_odr & 0x0F);
    bus_write(cfg->dev_idx, ICM42670_GYRO_CONFIG0,  gyro_cfg0);
    bus_write(cfg->dev_idx, ICM42670_ACCEL_CONFIG0, accel_cfg0);

    /* Apply LPF settings */
    bus_write(cfg->dev_idx, ICM42670_GYRO_CONFIG1,  cfg->gyro_lpf  & 0x0F);
    bus_write(cfg->dev_idx, ICM42670_ACCEL_CONFIG1, cfg->accel_lpf & 0x0F);
    
		HAL_Delay(100);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 0);
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, 0);
		
		return HAL_ERROR;
}

/**
 * @brief Put the ICM42670 into sleep mode (disable accel/gyro).
 * @param dev Pointer to device instance.
 * @return HAL_OK on success, HAL_ERROR on invalid pointer.
 */
HAL_StatusTypeDef icm42670_sleep(icm42670_t *dev) {
    if (!dev) return HAL_ERROR;
    bus_write(dev->cfg.dev_idx, ICM42670_PWR_MGMT0, 0x00);
    return HAL_OK;
}

/**
 * @brief Wake up the ICM42670 (enable accel/gyro in LN mode).
 * @param dev Pointer to device instance.
 * @return HAL_OK on success, HAL_ERROR on invalid pointer.
 */
HAL_StatusTypeDef icm42670_wakeup(icm42670_t *dev) {
    if (!dev) return HAL_ERROR;
    bus_write(dev->cfg.dev_idx, ICM42670_PWR_MGMT0, 0x0F);
    return HAL_OK;
}

/**
 * @brief Read raw accelerometer data (offset corrected).
 * @param dev Pointer to device instance.
 * @param out_xyz Output array [X, Y, Z] raw values.
 * @return HAL_OK on success, HAL_ERROR on invalid pointer.
 */
HAL_StatusTypeDef icm42670_read_raw_accel(icm42670_t *dev, int16_t out_xyz[3]) {
    if (!dev || !out_xyz) return HAL_ERROR;
    uint8_t b[6];
    bus_read(dev->cfg.dev_idx, ICM42670_ACCEL_DATA_X1, b, 6);
    out_xyz[0] = (int16_t)((b[0] << 8) | b[1]) - dev->accel_off[0];
    out_xyz[1] = (int16_t)((b[2] << 8) | b[3]) - dev->accel_off[1];
    out_xyz[2] = (int16_t)((b[4] << 8) | b[5]) - dev->accel_off[2];
    return HAL_OK;
}

/**
 * @brief Read raw gyroscope data (offset corrected).
 * @param dev Pointer to device instance.
 * @param out_xyz Output array [X, Y, Z] raw values.
 * @return HAL_OK on success, HAL_ERROR on invalid pointer.
 */
HAL_StatusTypeDef icm42670_read_raw_gyro(icm42670_t *dev, int16_t out_xyz[3]) {
    if (!dev || !out_xyz) return HAL_ERROR;
    uint8_t b[6];
    bus_read(dev->cfg.dev_idx, ICM42670_GYRO_DATA_X1, b, 6);
    out_xyz[0] = (int16_t)((b[0] << 8) | b[1]) - dev->gyro_off[0];
    out_xyz[1] = (int16_t)((b[2] << 8) | b[3]) - dev->gyro_off[1];
    out_xyz[2] = (int16_t)((b[4] << 8) | b[5]) - dev->gyro_off[2];
    return HAL_OK;
}

/**
 * @brief Read raw temperature data.
 * @param dev Pointer to device instance.
 * @param out_temp_raw Output raw temperature value.
 * @return HAL_OK on success, HAL_ERROR on invalid pointer.
 */
HAL_StatusTypeDef icm42670_read_raw_temp(icm42670_t *dev, int16_t *out_temp_raw) {
    if (!dev || !out_temp_raw) return HAL_ERROR;
    uint8_t b[2];
    bus_read(dev->cfg.dev_idx, ICM42670_TEMP_DATA1, b, 2);
    *out_temp_raw = (int16_t)((b[0] << 8) | b[1]);
    return HAL_OK;
}

/**
 * @brief Set accelerometer offset values (stored in RAM).
 * @param dev Pointer to device instance.
 * @param off_xyz Input offset array [X, Y, Z].
 */
void icm42670_set_accel_offset(icm42670_t *dev, const int16_t off_xyz[3]) {
    if (!dev || !off_xyz) return;
    dev->accel_off[0] = off_xyz[0];
    dev->accel_off[1] = off_xyz[1];
    dev->accel_off[2] = off_xyz[2];
}

/**
 * @brief Set gyroscope offset values (stored in RAM).
 * @param dev Pointer to device instance.
 * @param off_xyz Input offset array [X, Y, Z].
 */
void icm42670_set_gyro_offset(icm42670_t *dev, const int16_t off_xyz[3]) {
    if (!dev || !off_xyz) return;
    dev->gyro_off[0] = off_xyz[0];
    dev->gyro_off[1] = off_xyz[1];
    dev->gyro_off[2] = off_xyz[2];
}

/**
 * @brief Get current accelerometer offset values.
 * @param dev Pointer to device instance.
 * @param out_xyz Output offset array [X, Y, Z].
 */
void icm42670_get_accel_offset(const icm42670_t *dev, int16_t out_xyz[3]) {
    if (!dev || !out_xyz) return;
    out_xyz[0] = dev->accel_off[0];
    out_xyz[1] = dev->accel_off[1];
    out_xyz[2] = dev->accel_off[2];
}

/**
 * @brief Get current gyroscope offset values.
 * @param dev Pointer to device instance.
 * @param out_xyz Output offset array [X, Y, Z].
 */
void icm42670_get_gyro_offset(const icm42670_t *dev, int16_t out_xyz[3]) {
    if (!dev || !out_xyz) return;
    out_xyz[0] = dev->gyro_off[0];
    out_xyz[1] = dev->gyro_off[1];
    out_xyz[2] = dev->gyro_off[2];
}

/**
 * @brief Add vector b to vector a (int32_t accumulation).
 * @param a Accumulator vector [X, Y, Z].
 * @param b Input vector to add [X, Y, Z].
 */
static void add_vec3(int32_t a[3], const int16_t b[3]) {
    a[0] += b[0];
    a[1] += b[1];
    a[2] += b[2];
}

/**
 * @brief Divide vector a by d and output as int16_t.
 * @param a Input vector [X, Y, Z].
 * @param d Divisor.
 * @param out Output vector [X, Y, Z].
 */
static void div_vec3(int32_t a[3], uint16_t d, int16_t out[3]) {
    out[0] = (int16_t)(a[0] / (int32_t)d);
    out[1] = (int16_t)(a[1] / (int32_t)d);
    out[2] = (int16_t)(a[2] / (int32_t)d);
}

/**
 * @brief Compute accelerometer offset by averaging a number of samples.
 * @param dev Pointer to device instance.
 * @param samples Number of samples to average.
 * @param out_xyz Output computed offset [X, Y, Z].
 * @return HAL_OK on success, HAL_ERROR on invalid parameters.
 */
HAL_StatusTypeDef icm42670_compute_accel_offset(icm42670_t *dev, uint16_t samples, int16_t out_xyz[3]) {
    if (!dev || !out_xyz || samples == 0) return HAL_ERROR;
    int32_t acc[3] = {0};
    int16_t v[3];
    for (uint16_t i = 0; i < samples; ++i) {
        if (icm42670_read_raw_accel(dev, v) != HAL_OK) return HAL_ERROR;
        add_vec3(acc, v);
        HAL_Delay(1);
    }
    div_vec3(acc, samples, out_xyz);
    icm42670_set_accel_offset(dev, out_xyz);
    return HAL_OK;
}

/**
 * @brief Compute gyroscope offset by averaging a number of samples.
 * @param dev Pointer to device instance.
 * @param samples Number of samples to average.
 * @param out_xyz Output computed offset [X, Y, Z].
 * @return HAL_OK on success, HAL_ERROR on invalid parameters.
 */
HAL_StatusTypeDef icm42670_compute_gyro_offset(icm42670_t *dev, uint16_t samples, int16_t out_xyz[3]) {
    if (!dev || !out_xyz || samples == 0) return HAL_ERROR;
    int32_t acc[3] = {0};
    int16_t v[3];
    for (uint16_t i = 0; i < samples; ++i) {
        if (icm42670_read_raw_gyro(dev, v) != HAL_OK) return HAL_ERROR;
        add_vec3(acc, v);
        HAL_Delay(1);
    }
    div_vec3(acc, samples, out_xyz);
    icm42670_set_gyro_offset(dev, out_xyz);
    return HAL_OK;
}
