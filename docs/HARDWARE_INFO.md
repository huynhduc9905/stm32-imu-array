# Hardware Information & Pin Connections Note

## Board & Microcontroller Overview
* **Board Name**: Tastevn STM32F405RGT6 9-IMU Array Board
* **MCU**: STM32F405RGT6
  * Architecture: ARM 32-bit Cortex®-M4 CPU with FPU
  * Core Clock: 168 MHz
  * Memory: 1MB Flash, 192KB SRAM
  * Package: LQFP64

## Sensor Array
* **Sensors**: 9x TDK InvenSense ICM-42670-P 6-axis IMUs (Accelerometer + Gyroscope)
* **Sampling Capabilities**: Configurable up to 1.6 kHz ODR per IMU, $\pm 16g$ accel, $\pm 2000^\circ/\text{s}$ gyro range.

---

## Detailed Pinout Reference

### Shared Software SPI Bus
| Signal Name | MCU Pin | Function | MCU Port/Pin | Notes |
|---|---|---|---|---|
| **SCLK / CLK_COM** | `PA6` | SPI Clock Out | `GPIOA Pin 6` | Output (High Speed) |
| **MOSI / MOSI_COM** | `PA4` | SPI Master-Out Slave-In | `GPIOA Pin 4` | Output (High Speed) |
| **MISO / MISO_COM** | `PA5` | SPI Master-In Slave-Out | `GPIOA Pin 5` | Input (Pull-up) |

### Chip Select (CS) Pins for 9 IMUs
| IMU Index | CS Pin Name | MCU Port/Pin | Default State |
|---|---|---|---|
| IMU #1 | `CS_1` | `GPIOB Pin 12` | HIGH (Deselected) |
| IMU #2 | `CS_2` | `GPIOB Pin 11` | HIGH (Deselected) |
| IMU #3 | `CS_3` | `GPIOB Pin 10` | HIGH (Deselected) |
| IMU #4 | `CS_4` | `GPIOB Pin 15` | HIGH (Deselected) |
| IMU #5 | `CS_5` | `GPIOB Pin 13` | HIGH (Deselected) |
| IMU #6 | `CS_6` | `GPIOB Pin 14` | HIGH (Deselected) |
| IMU #7 | `CS_7` | `GPIOC Pin 8` | HIGH (Deselected) |
| IMU #8 | `CS_8` | `GPIOC Pin 9` | HIGH (Deselected) |
| IMU #9 | `CS_9` | `GPIOC Pin 7` | HIGH (Deselected) |

### Control & Sync Pins
| Signal Name | MCU Pin | Peripheral | Description |
|---|---|---|---|
| **EN_IMU** | `PC4` | `GPIOC Pin 4` | IMU Array Power Enable (Set HIGH to power IMUs) |
| **FSYN_COM** | `PA7` | `TIM14_CH1` | Camera Frame Hardware Sync Pulse (PWM/Output) |

### Host Communications & Programming
| Interface | MCU Pins | Details |
|---|---|---|
| **USART1 Telemetry** | `PA9` (TX), `PA10` (RX) | Host telemetry data output (921,600 / 2,000,000 baud) |
| **USB OTG FS** | `PA11` (DM), `PA12` (DP) | Optional USB CDC Virtual COM port |
| **ST-Link SWD Debug** | `PA13` (SWDIO), `PA14` (SWCLK) | ST-Link v2/v3 programming & debugging |
