use embassy_stm32::gpio::{AnyPin, Flex, Output, Pull};

pub struct SoftSpiArray<'a> {
    sclk: Output<'a, AnyPin>,
    mosi: Output<'a, AnyPin>,
    miso: Flex<'a, AnyPin>,
    cs: [Output<'a, AnyPin>; 9],
}

impl<'a> SoftSpiArray<'a> {
    pub fn new(
        sclk: Output<'a, AnyPin>,
        mosi: Output<'a, AnyPin>,
        mut miso: Flex<'a, AnyPin>,
        cs: [Output<'a, AnyPin>; 9],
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
    pub fn transfer_byte(&mut self, tx: u8) -> u8 {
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
}
