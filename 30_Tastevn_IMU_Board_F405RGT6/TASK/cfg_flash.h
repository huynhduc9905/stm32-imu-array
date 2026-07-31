#pragma once
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file cfg_flash.h
 * @brief Flash configuration storage library for STM32F405RG.
 *
 * This library provides functions to load and save configuration
 * data (e.g., accel_value) into Flash memory (Sector 11).
 */

/** Flash sector used for configuration storage */
#define CFG_SECTOR          FLASH_SECTOR_11

/** Base address of the configuration sector */
#define CFG_BASE_ADDR       ((uint32_t)0x080E0000U)

/** Magic value used to validate stored configuration */
#define CFG_MAGIC           ((uint32_t)0xC0DECAFEu)

/**
 * @brief Configuration structure stored in Flash.
 */
typedef struct {
    uint32_t magic;       /**< Magic number to validate config */
    float    accel_value; /**< Acceleration threshold value */
    uint32_t reserved;    /**< Reserved field (future use) */
} cfg_t;

/**
 * @brief Load configuration from Flash into global variables.
 *
 * @return true if a valid configuration was found and loaded.
 * @return false if no valid configuration exists.
 */
bool cfg_load(void);

/**
 * @brief Save current configuration (accel_value) to Flash.
 *
 * @return true if the operation succeeded.
 * @return false if Flash erase/programming failed.
 */
bool cfg_save(void);

#ifdef __cplusplus
}
#endif
