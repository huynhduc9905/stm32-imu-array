#pragma once
#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ===== Pin mapping ===== */
#define SOFTSPI_GPIO_MISO        GPIOA
#define SOFTSPI_PIN_MISO         GPIO_PIN_5

#define SOFTSPI_GPIO_MOSI        GPIOA
#define SOFTSPI_PIN_MOSI         GPIO_PIN_4

#define SOFTSPI_GPIO_SCLK        GPIOA
#define SOFTSPI_PIN_SCLK         GPIO_PIN_6

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} softspi_cs_t;

#define SOFTSPI_DEVICE_COUNT 9
extern softspi_cs_t g_softspi_cs[SOFTSPI_DEVICE_COUNT];

/* ===== Timing & mode ===== */
#ifndef SOFTSPI_DELAY_CYCLES
#define SOFTSPI_DELAY_CYCLES  8u
#endif

typedef enum {
    SOFTSPI_MODE0 = 0, // CPOL=0, CPHA=0
    SOFTSPI_MODE1 = 1, // CPOL=0, CPHA=1
    SOFTSPI_MODE2 = 2, // CPOL=1, CPHA=0
    SOFTSPI_MODE3 = 3  // CPOL=1, CPHA=1
} softspi_mode_t;

typedef struct {
    softspi_mode_t mode;     // 0..3
    uint32_t       miso_pull; // <<== CH?NH ? ÐÂY: dùng GPIO_NOPULL / GPIO_PULLUP / GPIO_PULLDOWN
    bool           msb_first; // true = MSB first
} softspi_cfg_t;

/* ===== API ===== */
void SoftSPI_Init(const softspi_cfg_t *cfg);
void SoftSPI_Select(uint8_t dev);
void SoftSPI_Deselect(uint8_t dev);

uint8_t SoftSPI_TransferByte(uint8_t tx);
void    SoftSPI_Transfer(uint8_t dev, const uint8_t *tx, uint8_t *rx, uint16_t len);

/* Register helpers */
HAL_StatusTypeDef SoftSPI_WriteReg(uint8_t dev, uint8_t reg, uint8_t val);
HAL_StatusTypeDef SoftSPI_ReadRegs(uint8_t dev, uint8_t reg, uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif
