# STM32F405 9-IMU Array Firmware Design Specification

## 1. Executive Summary

This document specifies the architecture, hardware pinouts, software design, and host protocol for high-performance firmware running on an STM32F405RGT6 microcontroller connected to a 9-sensor TDK InvenSense ICM-42670-P IMU array. 

The primary objective is to deliver sub-millisecond synchronized, low-noise, fused accelerometer and gyroscope data to a host machine over UART for Visual-Inertial Odometry algorithms such as **ORB-SLAM3**. The environment is managed reproducibly using Nix, and the firmware is written in async `no_std` Rust using `embassy-stm32`.

---

## 2. Hardware Architecture & Pinout Mapping

### 2.1 Microcontroller & Peripherals
* **MCU**: STM32F405RGT6 (ARM Cortex-M4F @ 168 MHz, 1MB Flash, 192KB SRAM, hardware single-precision FPU).
* **Clock Source**: External 8 MHz HSE crystal, PLL configured to 168 MHz SYSCLK.
* **Timers**: 32-bit hardware Timer (TIM2 / TIM5) running at 1 MHz ($1\,\mu\text{s}$ tick resolution).

### 2.2 IMU Array (9x TDK InvenSense ICM-42670-P)
All 9 IMUs share a software SPI bus for maximum throughput and dedicated Chip Select lines:

| Signal Name | Pin Name | Peripheral / Function | Description |
|---|---|---|---|
| **SCLK / CLK_COM** | `PA6` | GPIO Output (High Speed) | Shared SPI Clock Line |
| **MOSI / MOSI_COM**| `PA4` | GPIO Output (High Speed) | Shared Master-Out-Slave-In |
| **MISO / MISO_COM**| `PA5` | GPIO Input (Pull-up) | Shared Master-In-Slave-Out |
| **CS_1** | `PB12` | GPIO Output (Push-Pull) | Chip Select IMU #1 |
| **CS_2** | `PB11` | GPIO Output (Push-Pull) | Chip Select IMU #2 |
| **CS_3** | `PB10` | GPIO Output (Push-Pull) | Chip Select IMU #3 |
| **CS_4** | `PB15` | GPIO Output (Push-Pull) | Chip Select IMU #4 |
| **CS_5** | `PB13` | GPIO Output (Push-Pull) | Chip Select IMU #5 |
| **CS_6** | `PB14` | GPIO Output (Push-Pull) | Chip Select IMU #6 |
| **CS_7** | `PC8` | GPIO Output (Push-Pull) | Chip Select IMU #7 |
| **CS_8** | `PC9` | GPIO Output (Push-Pull) | Chip Select IMU #8 |
| **CS_9** | `PC7` | GPIO Output (Push-Pull) | Chip Select IMU #9 |
| **EN_IMU** | `PC4` | GPIO Output (High) | Main Power Enable for IMU Array |
| **FSYN_COM** | `PA7` | TIM14_CH1 PWM | Optical camera frame hardware sync pulse |

### 2.3 Host Communication & Debug Interface
| Signal Name | Pin Name | Peripheral | Description |
|---|---|---|---|
| **USART1_TX** | `PA9` | USART1 (DMA) | High-speed binary telemetry out (921,600 baud) |
| **USART1_RX** | `PA10` | USART1 (DMA) | Command & config reception in |
| **SWDIO** | `PA13` | SWD Debug | ST-Link programming line |
| **SWCLK** | `PA14` | SWD Debug | ST-Link clock line |

---

## 3. Reproducible Development Environment (Nix & Cargo)

### 3.1 `flake.nix` Design
The workspace will feature a Nix flake supplying:
* `rust-bin.selectLatestNightlyWith` (or stable) targeting `thumbv7em-none-eabihf`.
* `cargo`, `rust-analyzer`, `rustfmt`, `clippy`.
* Flash & Debug Tools: `probe-rs`, `stlink`, `openocd`, `flip-link`.
* Native Build Dependencies: `pkg-config`, `libusb1`, `udev`.

### 3.2 Cargo Target Config (`.cargo/config.toml`)
* Target: `thumbv7em-none-eabihf`
* Memory Linker: `flip-link` to catch stack overflows before they corrupt memory.
* Runner: `probe-rs run --chip STM32F405RGTx --protocol swd`.

---

## 4. Software Architecture (`embassy-stm32`)

### 4.1 Modular Task Architecture
```
                           +-----------------------------------+
                           |     Embassy Async Executor        |
                           +-----------------+-----------------+
                                             |
         +-----------------------------------+------------------------------------+
         |                                   |                                    |
+--------v----------+              +---------v---------+                +---------v----------+
|  Sampling Timer   |              | IMU Sweep & Fusion|                |  Telemetry Transmit|
| (500Hz / 1kHz)    |              | Engine            |                | Task (DMA UART)    |
+-------------------+              +-------------------+                +--------------------+
```

1. **High-Speed Soft-SPI Driver**:
   * Uses direct GPIO register BSRR manipulation for zero-overhead SPI bit toggling.
   * Performs sequential burst reads of accelerometer ($X,Y,Z$) and gyroscope ($X,Y,Z$) registers for IMUs 1 through 9.
   * Total sweep duration for 9 sensors: $< 120\,\mu\text{s}$.

2. **Microsecond Timestamping**:
   * Each measurement batch is tagged with a hardware 64-bit microsecond counter derived from TIM2/TIM5.
   * Eliminates system tick jitter.

3. **Spatial-Temporal Sensor Array Fusion**:
   * **Individual Calibration**: Applies $3\times3$ scale/misalignment matrices, zero-bias offsets, and temperature compensation per IMU.
   * **Outlier Filtering**: Rejects erroneous IMU readings using Mahalanobis distance thresholds.
   * **Inverse-Variance Weighted Average**: Fuses measurements across all active sensors:
     $$\mathbf{a}_{\text{fused}} = \frac{1}{M} \sum_{i=1}^{M} \mathbf{R}_i (\mathbf{a}_i - \mathbf{b}_{a,i})$$
   * Reduces random walk noise by $\sqrt{9} = 3\times$ compared to a single IMU.

---

## 5. Host Communication Protocol (ORB-SLAM3 Compatible)

### 5.1 Telemetry Packet Specification
Data is transmitted continuously over USART1 at **921,600 baud** using non-blocking DMA (`BufferedUart`).

| Offset | Field | Type | Size (Bytes) | Description |
|---|---|---|---|---|
| 0..1 | `sync` | `[u8; 2]` | 2 | Magic bytes `0xAA`, `0x55` |
| 2..5 | `seq` | `u32` | 4 | Monotonic sequence packet counter |
| 6..13 | `timestamp_us` | `u64` | 8 | Hardware microsecond timestamp |
| 14..25 | `accel_xyz` | `[f32; 3]` | 12 | Fused acceleration in $\text{m/s}^2$ |
| 26..37 | `gyro_xyz` | `[f32; 3]` | 12 | Fused angular velocity in $\text{rad/s}$ |
| 38..39 | `crc16` | `u16` | 2 | CRC16-CCITT checksum over bytes 0..37 |
| **Total** | | | **40 Bytes** | |

At 500 Hz sample rate, 40 bytes/packet requires $20,000 \text{ bytes/sec} = 200 \text{ kbps}$, well within 921,600 baud limit ($92.16 \text{ kB/s}$).

---

## 6. Verification & Flashing Strategy

1. **Nix Shell**: Environment verified with `nix develop`.
2. **Hardware Flashing**: `cargo run --release` invokes `probe-rs` over ST-Link.
3. **Accuracy Verification**: Host python/Rust script parses binary telemetry stream to measure noise spectral density (PSD), zero-motion drift, and packet loss.
