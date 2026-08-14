use embassy_stm32::gpio::{AnyPin, Flex, Output, Pull};

use crate::icm42670::{ImuError, SpiTransport};

/// Maximum valid device index (0..=8, nine sensors).
pub const MAX_DEVICE_INDEX: usize = 8;

/// Typed error for SPI array operations.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SpiArrayError {
    /// Device index out of valid range (must be 0..=8).
    InvalidDevice(usize),
}

pub struct SoftSpiArray<'a> {
    #[allow(dead_code)]
    sclk: Output<'a, AnyPin>,
    #[allow(dead_code)]
    mosi: Output<'a, AnyPin>,
    #[allow(dead_code)]
    miso: Flex<'a, AnyPin>,
    #[allow(dead_code)]
    cs: [Output<'a, AnyPin>; 9],
}

struct CsPin {
    bsrr: *mut u32,
    pin_mask: u32,
}

const CS_MAP: [CsPin; 9] = [
    CsPin {
        bsrr: 0x4002_0418 as *mut u32,
        pin_mask: 1 << 12,
    }, // CS1 PB12
    CsPin {
        bsrr: 0x4002_0418 as *mut u32,
        pin_mask: 1 << 11,
    }, // CS2 PB11
    CsPin {
        bsrr: 0x4002_0418 as *mut u32,
        pin_mask: 1 << 10,
    }, // CS3 PB10
    CsPin {
        bsrr: 0x4002_0418 as *mut u32,
        pin_mask: 1 << 15,
    }, // CS4 PB15
    CsPin {
        bsrr: 0x4002_0418 as *mut u32,
        pin_mask: 1 << 13,
    }, // CS5 PB13
    CsPin {
        bsrr: 0x4002_0418 as *mut u32,
        pin_mask: 1 << 14,
    }, // CS6 PB14
    CsPin {
        bsrr: 0x4002_0818 as *mut u32,
        pin_mask: 1 << 8,
    }, // CS7 PC8
    CsPin {
        bsrr: 0x4002_0818 as *mut u32,
        pin_mask: 1 << 9,
    }, // CS8 PC9
    CsPin {
        bsrr: 0x4002_0818 as *mut u32,
        pin_mask: 1 << 7,
    }, // CS9 PC7
];

impl<'a> SoftSpiArray<'a> {
    pub fn new(
        sclk: Output<'a, AnyPin>,
        mosi: Output<'a, AnyPin>,
        mut miso: Flex<'a, AnyPin>,
        cs: [Output<'a, AnyPin>; 9],
    ) -> Self {
        miso.set_as_input(Pull::Up);
        Self {
            sclk,
            mosi,
            miso,
            cs,
        }
    }

    #[inline(always)]
    pub fn select(&mut self, dev: usize) {
        if dev < 9 {
            unsafe {
                CS_MAP[dev].bsrr.write_volatile(CS_MAP[dev].pin_mask << 16);
            }
        }
    }

    #[inline(always)]
    pub fn deselect(&mut self, dev: usize) {
        if dev < 9 {
            unsafe {
                CS_MAP[dev].bsrr.write_volatile(CS_MAP[dev].pin_mask);
            }
        }
    }

    #[inline(always)]
    pub fn transfer_byte(&mut self, tx: u8) -> u8 {
        let gpioa_bsrr = 0x4002_0018 as *mut u32;
        let gpioa_idr = 0x4002_0010 as *const u32;
        let mut rx = 0u8;
        for i in (0..8).rev() {
            unsafe {
                if (tx & (1 << i)) != 0 {
                    gpioa_bsrr.write_volatile(1 << 4);
                } else {
                    gpioa_bsrr.write_volatile(1 << (4 + 16));
                }
                gpioa_bsrr.write_volatile(1 << 6);
                #[cfg(target_arch = "arm")]
                {
                    cortex_m::asm::nop();
                    cortex_m::asm::nop();
                }
                rx <<= 1;
                if (gpioa_idr.read_volatile() & (1 << 5)) != 0 {
                    rx |= 1;
                }
                gpioa_bsrr.write_volatile(1 << (6 + 16));
            }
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

    pub fn write_reg(&mut self, dev: usize, reg: u8, val: u8) {
        self.select(dev);
        self.transfer_byte(reg & 0x7F);
        self.transfer_byte(val);
        self.deselect(dev);
    }

    pub fn read_burst(&mut self, dev: usize, reg: u8, buf: &mut [u8]) {
        self.select(dev);
        self.transfer_byte(reg | 0x80);
        for b in buf.iter_mut() {
            *b = self.transfer_byte(0x00);
        }
        self.deselect(dev);
    }

    // --- Checked API: validates device index before every operation ---

    /// Validate a device index is in range (0..=8).
    #[inline]
    fn validate_device(dev: usize) -> Result<(), SpiArrayError> {
        if dev > MAX_DEVICE_INDEX {
            Err(SpiArrayError::InvalidDevice(dev))
        } else {
            Ok(())
        }
    }

    /// Checked read: returns a typed error if `dev` is out of range.
    pub fn read_reg_checked(&mut self, dev: usize, reg: u8) -> Result<u8, SpiArrayError> {
        Self::validate_device(dev)?;
        Ok(self.read_reg(dev, reg))
    }

    /// Checked write: returns a typed error if `dev` is out of range.
    pub fn write_reg_checked(&mut self, dev: usize, reg: u8, val: u8) -> Result<(), SpiArrayError> {
        Self::validate_device(dev)?;
        self.write_reg(dev, reg, val);
        Ok(())
    }

    /// Checked burst read: returns a typed error if `dev` is out of range.
    pub fn read_burst_checked(
        &mut self,
        dev: usize,
        reg: u8,
        buf: &mut [u8],
    ) -> Result<(), SpiArrayError> {
        Self::validate_device(dev)?;
        self.read_burst(dev, reg, buf);
        Ok(())
    }
}

// --- SpiTransport implementation for real hardware ---

impl<'a> SpiTransport for SoftSpiArray<'a> {
    fn read_reg(&mut self, dev: u8, reg: u8) -> Result<u8, ImuError> {
        self.read_reg_checked(dev as usize, reg)
            .map_err(|_| ImuError::InvalidDevice(dev))
    }

    fn write_reg(&mut self, dev: u8, reg: u8, val: u8) -> Result<(), ImuError> {
        self.write_reg_checked(dev as usize, reg, val)
            .map_err(|_| ImuError::InvalidDevice(dev))
    }

    fn read_burst(&mut self, dev: u8, reg: u8, buf: &mut [u8]) -> Result<(), ImuError> {
        self.read_burst_checked(dev as usize, reg, buf)
            .map_err(|_| ImuError::InvalidDevice(dev))
    }

    fn delay_us(&mut self, us: u32) {
        // Calibrated busy-wait. `cortex_m::asm::delay(n)` blocks for ~n core
        // cycles; at 168 MHz that is 168 cycles per microsecond. The previous
        // hand-rolled nop loop assumed a fixed cycles-per-iteration that the
        // optimizer is free to change, so the calibrated primitive is used to
        // keep MREG (10 us) and reset (1 ms) delays correct regardless of
        // codegen.
        cortex_m::asm::delay(us.saturating_mul(168));
    }
}
