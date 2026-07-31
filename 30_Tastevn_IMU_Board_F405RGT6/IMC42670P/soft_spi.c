#include "soft_spi.h"

/* ===== Danh sách CS theo yêu cầu ===== */
softspi_cs_t g_softspi_cs[SOFTSPI_DEVICE_COUNT] = {
    {GPIOB, GPIO_PIN_12}, // CS1
    {GPIOB, GPIO_PIN_11}, // CS2
    {GPIOB, GPIO_PIN_10}, // CS3
    {GPIOB, GPIO_PIN_15}, // CS4
    {GPIOB, GPIO_PIN_13}, // CS5
    {GPIOB, GPIO_PIN_14}, // CS6
    {GPIOC, GPIO_PIN_8},  // CS7
    {GPIOC, GPIO_PIN_9},  // CS8
    {GPIOC, GPIO_PIN_7},  // CS9
};

/* ===== Static state ===== */
static softspi_cfg_t g_cfg = {
    .mode = SOFTSPI_MODE0,
    .miso_pull = GPIO_PULLUP,
    .msb_first = true
};

static inline void SOFTSPI_DELAY(void) {
    for (volatile uint32_t i = 0; i < SOFTSPI_DELAY_CYCLES; ++i) {
        __NOP();
    }
}

/* Fast GPIO helpers dùng BSRR cho tốc độ */
static inline void GPIO_Set(GPIO_TypeDef *port, uint16_t pin)   { port->BSRR = pin; }
static inline void GPIO_Clr(GPIO_TypeDef *port, uint16_t pin)   { port->BSRR = (uint32_t)pin << 16; }
static inline uint32_t GPIO_Read(GPIO_TypeDef *port, uint16_t pin) { return (port->IDR & pin) ? 1u : 0u; }

/* Clock idle level tùy CPOL */
static inline uint8_t cpol_from(softspi_mode_t m) { return (m >= SOFTSPI_MODE2) ? 1u : 0u; }
/* Sample edge là leading nếu CPHA=0; trailing nếu CPHA=1 */
static inline uint8_t cpha_from(softspi_mode_t m) { return (m & 0x1u); }

/* ===== Init ===== */
void SoftSPI_Init(const softspi_cfg_t *cfg) {
    if (cfg) g_cfg = *cfg;

    /* Enable clocks */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* MISO input */
    GPIO_InitTypeDef gi = {0};
    gi.Pin   = SOFTSPI_PIN_MISO;
    gi.Mode  = GPIO_MODE_INPUT;
    gi.Pull  = g_cfg.miso_pull;
    gi.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SOFTSPI_GPIO_MISO, &gi);

    /* MOSI, SCLK output push-pull */
    gi.Pin   = SOFTSPI_PIN_MOSI | SOFTSPI_PIN_SCLK;
    gi.Mode  = GPIO_MODE_OUTPUT_PP;
    gi.Pull  = GPIO_NOPULL;
    gi.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SOFTSPI_GPIO_MOSI, &gi); // MOSI & SCLK cùng port A

    /* Set SCLK idle theo CPOL, MOSI low mặc định */
    if (cpol_from(g_cfg.mode)) GPIO_Set(SOFTSPI_GPIO_SCLK, SOFTSPI_PIN_SCLK);
    else                       GPIO_Clr(SOFTSPI_GPIO_SCLK, SOFTSPI_PIN_SCLK);
    GPIO_Clr(SOFTSPI_GPIO_MOSI, SOFTSPI_PIN_MOSI);

    /* CS outputs = inactive high */
    gi.Mode  = GPIO_MODE_OUTPUT_PP;
    gi.Pull  = GPIO_NOPULL;
    gi.Speed = GPIO_SPEED_FREQ_HIGH;

    for (int i = 0; i < SOFTSPI_DEVICE_COUNT; ++i) {
        gi.Pin = g_softspi_cs[i].pin;
        HAL_GPIO_Init(g_softspi_cs[i].port, &gi);
        GPIO_Set(g_softspi_cs[i].port, g_softspi_cs[i].pin);
    }
}

void SoftSPI_Select(uint8_t dev) {
    if (dev < SOFTSPI_DEVICE_COUNT) {
        GPIO_Clr(g_softspi_cs[dev].port, g_softspi_cs[dev].pin);
        /* small setup time from CS low to first clock */
        // SOFTSPI_DELAY();
    }
}

void SoftSPI_Deselect(uint8_t dev) {
    if (dev < SOFTSPI_DEVICE_COUNT) {
        /* small hold time after last clock before CS high */
        // SOFTSPI_DELAY();
        GPIO_Set(g_softspi_cs[dev].port, g_softspi_cs[dev].pin);
        // SOFTSPI_DELAY();
    }
}

/* Tạo xung theo CPOL/CPHA:
   - Với CPHA=0: sample ở leading edge (từ idle -> active)
   - Với CPHA=1: sample ở trailing edge (active -> idle)
*/
uint8_t SoftSPI_TransferByte(uint8_t tx) {
    uint8_t rx = 0;
    const uint8_t CPOL = cpol_from(g_cfg.mode);
    const uint8_t CPHA = cpha_from(g_cfg.mode);

    for (uint8_t i = 0; i < 8; ++i) {
        uint8_t bit;

        if (g_cfg.msb_first) bit = (tx & 0x80u) ? 1u : 0u;
        else                 bit = (tx & 0x01u) ? 1u : 0u;

        /* CPHA=0: set MOSI stable BEFORE leading edge */
        /* CPHA=1: shift happens AFTER leading edge; đặt MOSI ở giữa 2 cạnh */
        if (CPHA == 0) {
            if (bit) GPIO_Set(SOFTSPI_GPIO_MOSI, SOFTSPI_PIN_MOSI);
            else     GPIO_Clr(SOFTSPI_GPIO_MOSI, SOFTSPI_PIN_MOSI);
            SOFTSPI_DELAY();
        }

        /* Leading edge: toggle SCLK from idle -> active */
        if (CPOL == 0) GPIO_Set(SOFTSPI_GPIO_SCLK, SOFTSPI_PIN_SCLK);
        else           GPIO_Clr(SOFTSPI_GPIO_SCLK, SOFTSPI_PIN_SCLK);
        SOFTSPI_DELAY();

        if (CPHA == 0) {
            /* Sample on leading edge */
            rx <<= 1;
            rx |= (uint8_t)GPIO_Read(SOFTSPI_GPIO_MISO, SOFTSPI_PIN_MISO);
        } else {
            /* CPHA=1: set MOSI after leading edge, before trailing edge */
            if (bit) GPIO_Set(SOFTSPI_GPIO_MOSI, SOFTSPI_PIN_MOSI);
            else     GPIO_Clr(SOFTSPI_GPIO_MOSI, SOFTSPI_PIN_MOSI);
        }

        /* Trailing edge: return SCLK to idle */
        if (CPOL == 0) GPIO_Clr(SOFTSPI_GPIO_SCLK, SOFTSPI_PIN_SCLK);
        else           GPIO_Set(SOFTSPI_GPIO_SCLK, SOFTSPI_PIN_SCLK);
        SOFTSPI_DELAY();

        if (CPHA == 1) {
            /* Sample on trailing edge */
            rx <<= 1;
            rx |= (uint8_t)GPIO_Read(SOFTSPI_GPIO_MISO, SOFTSPI_PIN_MISO);
        }

        /* Shift TX for next bit */
        if (g_cfg.msb_first) tx <<= 1;
        else                 tx >>= 1;
    }

    return rx;
}

void SoftSPI_Transfer(uint8_t dev, const uint8_t *tx, uint8_t *rx, uint16_t len) {
    if (dev >= SOFTSPI_DEVICE_COUNT) return;

    /* (Tùy nhu cầu) khóa ngắt để giữ timing ổn định */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    SoftSPI_Select(dev);
    for (uint16_t i = 0; i < len; ++i) {
        uint8_t t = tx ? tx[i] : 0xFF;
        uint8_t r = SoftSPI_TransferByte(t);
        if (rx) rx[i] = r;
    }
    SoftSPI_Deselect(dev);

    if (!primask) __enable_irq();
}

/* ===== Helpers cho giao thức thanh ghi (thường gặp ở cảm biến) ===== */
/* Ghi 1 thanh ghi 8-bit: [reg][val] */
HAL_StatusTypeDef SoftSPI_WriteReg(uint8_t dev, uint8_t reg, uint8_t val) {
    if (dev >= SOFTSPI_DEVICE_COUNT) return HAL_ERROR;

    uint8_t buf[2] = { reg, val };
    SoftSPI_Transfer(dev, buf, NULL, 2);
    return HAL_OK;
}

/* Đọc len byte bắt đầu từ reg (bit7 của reg thường là bit Read/Write, tùy IC) */
HAL_StatusTypeDef SoftSPI_ReadRegs(uint8_t dev, uint8_t reg, uint8_t *buf, uint16_t len) {
    if (dev >= SOFTSPI_DEVICE_COUNT || buf == NULL) return HAL_ERROR;

    /* Ví dụ nhiều IC cần set bit7=1 để đọc; tùy chip bạn chỉnh lại */
    uint8_t hdr = reg | 0x80;

    SoftSPI_Select(dev);
    (void)SoftSPI_TransferByte(hdr);
    for (uint16_t i = 0; i < len; ++i) {
        buf[i] = SoftSPI_TransferByte(0xFF);
    }
    SoftSPI_Deselect(dev);

    return HAL_OK;
}
