#include "cfg_flash.h"
#include <string.h>
#include <stdlib.h>

extern UART_HandleTypeDef huart1;
extern float accel_value;

/**
 * @brief Print a string to UART1.
 *
 * @param s Null-terminated string to send.
 */
static inline void uart_print(const char *s) {
    HAL_UART_Transmit(&huart1, (uint8_t*)s, (uint16_t)strlen(s), 100);
}

bool cfg_load(void) {
    const cfg_t *cfg = (const cfg_t *)CFG_BASE_ADDR;
    if (cfg->magic == CFG_MAGIC) {
        accel_value = cfg->accel_value;
        return true;
    }
    return false;
}

bool cfg_save(void) {
    HAL_StatusTypeDef st;
    uint32_t addr = CFG_BASE_ADDR;
    uint32_t sector_err = 0;

    cfg_t out = {
        .magic = CFG_MAGIC,
        .accel_value = accel_value,
        .reserved = 0xFFFFFFFFu
    };

    HAL_FLASH_Unlock();
    __disable_irq();

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase     = FLASH_TYPEERASE_SECTORS;
    erase.VoltageRange  = FLASH_VOLTAGE_RANGE_3;  // 2.7–3.6V
    erase.Sector        = CFG_SECTOR;
    erase.NbSectors     = 1;

    st = HAL_FLASHEx_Erase(&erase, &sector_err);
    if (st != HAL_OK) goto flash_fail;

    // Word 1: magic
    st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, (uint64_t)out.magic);
    if (st != HAL_OK) goto flash_fail;
    addr += 4;

    // Word 2: accel_value (float -> uint32_t)
    union { float f; uint32_t u; } u32f;
    u32f.f = out.accel_value;
    st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, (uint64_t)u32f.u);
    if (st != HAL_OK) goto flash_fail;
    addr += 4;

    // Word 3: reserved
    st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, (uint64_t)out.reserved);
    if (st != HAL_OK) goto flash_fail;

    __enable_irq();
    HAL_FLASH_Lock();
    return true;

flash_fail:
    __enable_irq();
    HAL_FLASH_Lock();
    return false;
}
