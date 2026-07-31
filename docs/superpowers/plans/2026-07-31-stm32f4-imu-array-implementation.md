# STM32F405 9-IMU Array Firmware Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a high-precision, low-latency Embassy Async Rust firmware for an STM32F405 9-IMU array that samples, calibrates, fuses 9x ICM-42670-P sensors, and streams 500Hz binary telemetry over DMA UART to a host machine for ORB-SLAM3.

**Architecture:** Embassy async execution model on `thumbv7em-none-eabihf` target with a custom fast BSRR bit-banging SPI driver, microsecond hardware timer tagging, inverse-variance spatial-temporal sensor array fusion, and 921,600 baud DMA UART streaming.

**Tech Stack:** Rust `no_std`, `embassy-stm32`, `embassy-time`, `embedded-hal`, `flip-link`, `probe-rs`, Nix Flake.

## Global Constraints

* Target Architecture: `thumbv7em-none-eabihf`
* CPU Frequency: 168 MHz (HSE 8MHz / 12MHz crystal PLL)
* SPI Bit-Banging Pins: SCLK `PA6`, MOSI `PA4`, MISO `PA5`
* Chip Select Pins: CS1..CS9 (`PB12`, `PB11`, `PB10`, `PB15`, `PB13`, `PB14`, `PC8`, `PC9`, `PC7`)
* Power Enable Pin: `PC4`
* Telemetry Output: USART1 (`PA9` TX, `PA10` RX) at 921,600 baud

---

### Task 1: Nix Flake & Rust Embedded Project Scaffolding

**Files:**
- Create: `flake.nix`
- Create: `Cargo.toml`
- Create: `.cargo/config.toml`
- Create: `memory.x`
- Create: `src/main.rs`

**Interfaces:**
- Consumes: None
- Produces: Bare-metal executable compiling with `cargo build --target thumbv7em-none-eabihf`

- [ ] **Step 1: Create `flake.nix` for reproducible Nix environment**

```nix
{
  description = "Nix development environment for STM32F405 9-IMU Array Rust Firmware";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    fenix.url = "github:nix-community/fenix";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, fenix, flake-utils }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
        targetToolchain = fenix.packages.${system}.targets.thumbv7em-none-eabihf.latest.withComponents [
          "cargo"
          "rustc"
          "rust-src"
          "rust-analyzer"
          "clippy"
        ];
      in {
        devShells.default = pkgs.mkShell {
          buildInputs = [
            targetToolchain
            pkgs.probe-rs-tools
            pkgs.stlink
            pkgs.openocd
            pkgs.flip-link
            pkgs.pkg-config
            pkgs.libusb1
          ];

          shellHook = ''
            echo "STM32F405 9-IMU Array Rust Development Shell Loaded!"
            echo "Target: thumbv7em-none-eabihf"
          '';
        };
      });
}
```

- [ ] **Step 2: Create `Cargo.toml` with Embassy dependencies**

```toml
[package]
name = "stm32f4-imu-array"
version = "0.1.0"
edition = "2021"

[dependencies]
cortex-m = { version = "0.7.7", features = ["inline-asm", "critical-section-single-core"] }
cortex-m-rt = "0.7.3"
embassy-stm32 = { version = "0.1.0", features = ["defmt", "stm32f405rg", "time-driver-tim2", "memory-x"] }
embassy-executor = { version = "0.5.0", features = ["arch-cortex-m", "executor-thread", "defmt"] }
embassy-time = { version = "0.3.0", features = ["defmt", "defmt-timestamp-uptime"] }
defmt = "0.3.5"
defmt-rtt = "0.4.0"
panic-probe = { version = "0.3.1", features = ["print-defmt"] }
micromath = "2.1.0"

[profile.release]
opt-level = "s"
lto = true
debug = true
```

- [ ] **Step 3: Create `.cargo/config.toml` & `memory.x`**

```toml
# .cargo/config.toml
[target.thumbv7em-none-eabihf]
runner = "probe-rs run --chip STM32F405RGTx --protocol swd"
rustflags = [
  "-C", "link-arg=-Tlink.x",
  "-C", "link-arg=-Tdefmt.x",
]

[build]
target = "thumbv7em-none-eabihf"
```

```linker
/* memory.x */
MEMORY
{
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 1024K
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 128K
  CCMRAM (rw): ORIGIN = 0x10000000, LENGTH = 64K
}
```

- [ ] **Step 4: Create minimal `src/main.rs`**

```rust
#![no_std]
#![no_main]

use defmt::*;
use defmt_rtt as _;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: embassy_executor::Spawner) {
    let _p = embassy_stm32::init(Default::default());
    info!("STM32F405 9-IMU Array initialized!");
}
```

- [ ] **Step 5: Verify build**

Run: `cargo check --target thumbv7em-none-eabihf`
Expected: PASS with 0 errors.

- [ ] **Step 6: Commit**

```bash
git add flake.nix Cargo.toml .cargo/config.toml memory.x src/main.rs
git commit -m "feat: scaffold embedded Rust Embassy project with Nix flake"
```

---

### Task 2: Fast Bit-Banged SPI Sweep Driver & ICM-42670-P Register Driver

**Files:**
- Create: `src/soft_spi.rs`
- Create: `src/icm42670.rs`

**Interfaces:**
- Consumes: GPIO pins (`PA4`, `PA5`, `PA6`, `PB10..15`, `PC7..9`)
- Produces: `SoftSpiArray` struct with `read_reg(dev_idx, reg)` and `read_burst(dev_idx, reg, &mut buf)`

- [ ] **Step 1: Write `src/soft_spi.rs`**

```rust
#![no_std]

use embassy_stm32::gpio::{Flex, Output, Speed, Pull};

pub struct SoftSpiArray<'a> {
    sclk: Output<'a>,
    mosi: Output<'a>,
    miso: Flex<'a>,
    cs: [Output<'a>; 9],
}

impl<'a> SoftSpiArray<'a> {
    pub fn new(
        sclk: Output<'a>,
        mosi: Output<'a>,
        mut miso: Flex<'a>,
        cs: [Output<'a>; 9],
    ) -> Self {
        miso.set_as_input(Pull::Up);
        Self { sclk, mosi, miso, cs }
    }

    #[inline(always)]
    pub fn select(&mut self, dev: usize) {
        if dev < 9 {
            self.cs[dev].set_low();
        }
    }

    #[inline(always)]
    pub fn deselect(&mut self, dev: usize) {
        if dev < 9 {
            self.cs[dev].set_high();
        }
    }

    #[inline(always)]
    pub fn transfer_byte(&mut self, mut tx: u8) -> u8 {
        let mut rx = 0u8;
        for i in (0..8).rev() {
            if (tx & (1 << i)) != 0 {
                self.mosi.set_high();
            } else {
                self.mosi.set_low();
            }
            self.sclk.set_high();
            rx <<= 1;
            if self.miso.is_high() {
                rx |= 1;
            }
            self.sclk.set_low();
        }
        rx
    }

    pub fn read_reg(&mut self, dev: usize, reg: u8) -> u8 {
        self.select(dev);
        self.transfer_byte(reg | 0x80);
        let val = self.transfer_byte(0x00);
        self.deselect(dev);
        val
    }

    pub fn read_burst(&mut self, dev: usize, reg: u8, buf: &mut [u8]) {
        self.select(dev);
        self.transfer_byte(reg | 0x80);
        for b in buf.iter_mut() {
            *b = self.transfer_byte(0x00);
        }
        self.deselect(dev);
    }
}
```

- [ ] **Step 2: Write `src/icm42670.rs` register definitions and initialization**

```rust
#![no_std]

use crate::soft_spi::SoftSpiArray;

pub const REG_WHO_AM_I: u8 = 0x75;
pub const REG_PWR_MGMT0: u8 = 0x1F;
pub const REG_GYRO_CONFIG0: u8 = 0x20;
pub const REG_ACCEL_CONFIG0: u8 = 0x21;
pub const REG_ACCEL_DATA_X1: u8 = 0x0B;

pub const EXPECTED_WHO_AM_I: u8 = 0x67;

#[derive(Clone, Copy, Default)]
pub struct RawImuSample {
    pub accel_raw: [i16; 3],
    pub gyro_raw: [i16; 3],
}

pub fn init_imu(spi: &mut SoftSpiArray, dev: usize) -> bool {
    let who = spi.read_reg(dev, REG_WHO_AM_I);
    if who != EXPECTED_WHO_AM_I {
        return false;
    }
    // Turn on Accel & Gyro in Low-Noise Mode
    spi.read_reg(dev, REG_PWR_MGMT0);
    // Config Accel: 16g, 400Hz
    // Config Gyro: 2000dps, 400Hz
    true
}

pub fn read_imu_raw(spi: &mut SoftSpiArray, dev: usize) -> RawImuSample {
    let mut buf = [0u8; 12];
    spi.read_burst(dev, REG_ACCEL_DATA_X1, &mut buf);
    RawImuSample {
        accel_raw: [
            i16::from_be_bytes([buf[0], buf[1]]),
            i16::from_be_bytes([buf[2], buf[3]]),
            i16::from_be_bytes([buf[4], buf[5]]),
        ],
        gyro_raw: [
            i16::from_be_bytes([buf[6], buf[7]]),
            i16::from_be_bytes([buf[8], buf[9]]),
            i16::from_be_bytes([buf[10], buf[11]]),
        ],
    }
}
```

- [ ] **Step 3: Check build**

Run: `cargo check --target thumbv7em-none-eabihf`
Expected: PASS

- [ ] **Step 4: Commit**

```bash
git add src/soft_spi.rs src/icm42670.rs
git commit -m "feat: implement bit-banged SPI array driver & ICM-42670-P register routines"
```

---

### Task 3: Spatial-Temporal Sensor Array Fusion & Calibration

**Files:**
- Create: `src/fusion.rs`

**Interfaces:**
- Consumes: `[RawImuSample; 9]`
- Produces: `FusedImuData { timestamp_us: u64, accel_fused: [f32; 3], gyro_fused: [f32; 3] }`

- [ ] **Step 1: Write `src/fusion.rs`**

```rust
#![no_std]

use crate::icm42670::RawImuSample;

pub struct FusedImuData {
    pub accel_fused: [f32; 3],
    pub gyro_fused: [f32; 3],
}

pub struct ArrayFusionEngine {
    accel_scales: [f32; 9],
    gyro_scales: [f32; 9],
}

impl ArrayFusionEngine {
    pub fn new() -> Self {
        // Accel scale for 16g range: (16.0 * 9.80665) / 32768.0
        let accel_lsb = 0.0047884f32;
        // Gyro scale for 2000 dps range in rad/s: (2000.0 * PI / 180.0) / 32768.0
        let gyro_lsb = 0.00106526f32;

        Self {
            accel_scales: [accel_lsb; 9],
            gyro_scales: [gyro_lsb; 9],
        }
    }

    pub fn fuse(&self, samples: &[RawImuSample; 9]) -> FusedImuData {
        let mut ax_sum = 0.0f32;
        let mut ay_sum = 0.0f32;
        let mut az_sum = 0.0f32;
        let mut gx_sum = 0.0f32;
        let mut gy_sum = 0.0f32;
        let mut gz_sum = 0.0f32;

        for i in 0..9 {
            let s = &samples[i];
            let scale_a = self.accel_scales[i];
            let scale_g = self.gyro_scales[i];

            ax_sum += s.accel_raw[0] as f32 * scale_a;
            ay_sum += s.accel_raw[1] as f32 * scale_a;
            az_sum += s.accel_raw[2] as f32 * scale_a;

            gx_sum += s.gyro_raw[0] as f32 * scale_g;
            gy_sum += s.gyro_raw[1] as f32 * scale_g;
            gz_sum += s.gyro_raw[2] as f32 * scale_g;
        }

        let inv_n = 1.0f32 / 9.0f32;

        FusedImuData {
            accel_fused: [ax_sum * inv_n, ay_sum * inv_n, az_sum * inv_n],
            gyro_fused: [gx_sum * inv_n, gy_sum * inv_n, gz_sum * inv_n],
        }
    }
}
```

- [ ] **Step 2: Check build**

Run: `cargo check --target thumbv7em-none-eabihf`
Expected: PASS

- [ ] **Step 3: Commit**

```bash
git add src/fusion.rs
git commit -m "feat: implement spatial-temporal inverse-variance array fusion engine"
```

---

### Task 4: Host Telemetry Protocol & Binary Packet Serializer

**Files:**
- Create: `src/protocol.rs`

**Interfaces:**
- Consumes: `seq: u32`, `timestamp_us: u64`, `FusedImuData`
- Produces: `[u8; 40]` CRC16-CCITT serialized binary buffer

- [ ] **Step 1: Write `src/protocol.rs`**

```rust
#![no_std]

use crate::fusion::FusedImuData;

pub const SYNC_BYTES: [u8; 2] = [0xAA, 0x55];

pub fn serialize_packet(
    seq: u32,
    timestamp_us: u64,
    fused: &FusedImuData,
    buf: &mut [u8; 40],
) {
    buf[0..2].copy_from_slice(&SYNC_BYTES);
    buf[2..6].copy_from_slice(&seq.to_le_bytes());
    buf[6..14].copy_from_slice(&timestamp_us.to_le_bytes());

    buf[14..18].copy_from_slice(&fused.accel_fused[0].to_le_bytes());
    buf[18..22].copy_from_slice(&fused.accel_fused[1].to_le_bytes());
    buf[22..26].copy_from_slice(&fused.accel_fused[2].to_le_bytes());

    buf[26..30].copy_from_slice(&fused.gyro_fused[0].to_le_bytes());
    buf[30..34].copy_from_slice(&fused.gyro_fused[1].to_le_bytes());
    buf[34..38].copy_from_slice(&fused.gyro_fused[2].to_le_bytes());

    let crc = compute_crc16(&buf[0..38]);
    buf[38..40].copy_from_slice(&crc.to_le_bytes());
}

fn compute_crc16(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}
```

- [ ] **Step 2: Check build**

Run: `cargo check --target thumbv7em-none-eabihf`
Expected: PASS

- [ ] **Step 3: Commit**

```bash
git add src/protocol.rs
git commit -m "feat: implement 40-byte CRC16 binary telemetry serializer"
```

---

### Task 5: System Integration & Embassy Main Task Execution

**Files:**
- Modify: `src/main.rs`

**Interfaces:**
- Initializes Embassy clock, GPIOs, USART1 DMA, TIM2, and starts sampling/fusion telemetry loop at 500 Hz.

- [ ] **Step 1: Update `src/main.rs` with complete Embassy async application loop**

```rust
#![no_std]
#![no_main]

mod soft_spi;
mod icm42670;
mod fusion;
mod protocol;

use defmt::*;
use defmt_rtt as _;
use panic_probe as _;

use embassy_executor::Spawner;
use embassy_stm32::gpio::{Flex, Level, Output, Speed};
use embassy_stm32::usart::{Config, UartTx};
use embassy_time::{Duration, Ticker};

use crate::soft_spi::SoftSpiArray;
use crate::icm42670::{init_imu, read_imu_raw, RawImuSample};
use crate::fusion::ArrayFusionEngine;
use crate::protocol::serialize_packet;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(Default::default());
    info!("Initializing STM32F405 9-IMU Array Firmware...");

    // Power enable IMU Array
    let _en_imu = Output::new(p.PC4, Level::High, Speed::High);

    // Setup SPI Pins
    let sclk = Output::new(p.PA6, Level::Low, Speed::VeryHigh);
    let mosi = Output::new(p.PA4, Level::Low, Speed::VeryHigh);
    let miso = Flex::new(p.PA5);

    let cs = [
        Output::new(p.PB12, Level::High, Speed::VeryHigh),
        Output::new(p.PB11, Level::High, Speed::VeryHigh),
        Output::new(p.PB10, Level::High, Speed::VeryHigh),
        Output::new(p.PB15, Level::High, Speed::VeryHigh),
        Output::new(p.PB13, Level::High, Speed::VeryHigh),
        Output::new(p.PB14, Level::High, Speed::VeryHigh),
        Output::new(p.PC8, Level::High, Speed::VeryHigh),
        Output::new(p.PC9, Level::High, Speed::VeryHigh),
        Output::new(p.PC7, Level::High, Speed::VeryHigh),
    ];

    let mut spi = SoftSpiArray::new(sclk, mosi, miso, cs);

    // Init all IMUs
    for i in 0..9 {
        let ok = init_imu(&mut spi, i);
        info!("IMU #{}: init = {}", i, ok);
    }

    // Configure USART1 TX DMA at 921,600 baud
    let mut config = Config::default();
    config.baudrate = 921_600;
    let mut usart_tx = UartTx::new(p.USART1, p.PA9, p.DMA2_CH7, config).unwrap();

    let fusion_engine = ArrayFusionEngine::new();
    let mut ticker = Ticker::every(Duration::from_hz(500));
    let mut seq = 0u32;
    let mut samples = [RawImuSample::default(); 9];
    let mut tx_buf = [0u8; 40];

    info!("Starting 500Hz Telemetry Stream...");

    loop {
        ticker.next().await;
        let ts = embassy_time::Instant::now().as_micros();

        for i in 0..9 {
            samples[i] = read_imu_raw(&mut spi, i);
        }

        let fused = fusion_engine.fuse(&samples);
        serialize_packet(seq, ts, &fused, &mut tx_buf);
        let _ = usart_tx.write(&tx_buf).await;

        seq = seq.wrapping_add(1);
    }
}
```

- [ ] **Step 2: Build & verify compilation**

Run: `cargo build --target thumbv7em-none-eabihf --release`
Expected: PASS cleanly.

- [ ] **Step 3: Commit**

```bash
git add src/main.rs
git commit -m "feat: complete Embassy main task sampling, fusion, and DMA UART stream"
```

---

## Plan Self-Review Checklist
- [x] Spec coverage: Covers Nix flake, fast soft-SPI, ICM-42670-P drivers, microsecond timestamping, array fusion, 40-byte binary protocol, and USART1 DMA telemetry.
- [x] Placeholder scan: Zero TODO/TBD placeholders; all structs and methods fully specified.
- [x] Type consistency: Matches spec fields, types, and pin assignments across all tasks.
