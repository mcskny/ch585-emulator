// LCD_CMD (`0x00`) bits
pub const RB_LCD_SYS_EN: u8 = 0x01;
pub const RB_LCD_ON: u8 = 0x02;
pub const RB_LCD_BIAS: u8 = 0x04;
pub const RB_LCD_DUTY: u8 = 0x18;
pub const RB_LCD_SCAN_CLK: u8 = 0x60;
pub const RB_LCD_VLCD_SEL: u8 = 0x80;

/// Hardware segment LCD driver (`0x4000_6000..=0x4000_6017`, gated by `RB_SLP_CLK_LCD`).
#[derive(Debug, Clone)]
pub struct Lcd {
    pub cmd: u8,         // 0x00 R8_LCD_CMD (also aliased R32_LCD_CMD in CH58x_lcd.h)
    pub ram: [u32; 4],   // 0x04..0x13 R32_LCD_RAM0..R32_LCD_RAM3 (16 bytes)
    pub seg_en: u32,     // 0x14 R32_LCD_SEG_EN (SEG0..SEG27)
}

impl Default for Lcd {
    fn default() -> Self {
        Self::new()
    }
}

impl Lcd {
    pub fn new() -> Self {
        Self {
            cmd: 0,
            ram: [0; 4],
            seg_en: 0,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    #[inline]
    pub fn is_enabled(&self) -> bool {
        (self.cmd & (RB_LCD_SYS_EN | RB_LCD_ON)) == (RB_LCD_SYS_EN | RB_LCD_ON)
    }

    #[inline]
    pub fn duty_coms(&self) -> u8 {
        match (self.cmd & RB_LCD_DUTY) >> 3 {
            0 => 2,
            1 => 3,
            _ => 4,
        }
    }

    #[inline]
    pub fn bias_third(&self) -> bool {
        (self.cmd & RB_LCD_BIAS) != 0
    }

    #[inline]
    pub fn vlcd_2v5(&self) -> bool {
        (self.cmd & RB_LCD_VLCD_SEL) != 0
    }

    #[inline]
    pub fn scan_clk_hz(&self) -> u32 {
        match (self.cmd & RB_LCD_SCAN_CLK) >> 5 {
            0 => 256,
            1 => 512,
            2 => 1000,
            _ => 128,
        }
    }

    #[inline]
    pub fn ram_byte(&self, idx: usize) -> u8 {
        if idx >= 16 {
            return 0;
        }
        (self.ram[idx / 4] >> ((idx % 4) * 8)) as u8
    }

    /// Inspect whether `(seg 0..27, com 0..3)` is driven active in LCD RAM.
    #[inline]
    pub fn segment_on(&self, seg: u8, com: u8) -> bool {
        if !self.is_enabled() || seg >= 28 || com >= self.duty_coms() {
            return false;
        }
        if (self.seg_en & (1u32 << seg)) == 0 {
            return false;
        }
        // CH585 packs 2 segments per byte (4 bits/segment: low nibble even seg, high nibble odd seg)
        let byte = self.ram_byte((seg / 2) as usize);
        let shift = (seg & 1) * 4 + com;
        ((byte >> shift) & 1) != 0
    }

    pub fn read_u8(&self, offset: u32) -> u8 {
        match offset {
            0x00 => self.cmd,
            0x04..=0x13 => {
                let w = ((offset - 0x04) / 4) as usize;
                let b = (offset - 0x04) % 4;
                (self.ram[w] >> (b * 8)) as u8
            }
            0x14..=0x17 => (self.seg_en >> ((offset - 0x14) * 8)) as u8,
            _ => 0,
        }
    }

    pub fn write_u8(&mut self, offset: u32, val: u8) {
        match offset {
            0x00 => self.cmd = val,
            0x04..=0x13 => {
                let w = ((offset - 0x04) / 4) as usize;
                let s = ((offset - 0x04) % 4) * 8;
                self.ram[w] = (self.ram[w] & !(0xFF << s)) | ((val as u32) << s);
            }
            0x14..=0x17 => {
                let s = (offset - 0x14) * 8;
                self.seg_en = ((self.seg_en & !(0xFF << s)) | ((val as u32) << s)) & 0x0FFF_FFFF;
            }
            _ => {}
        }
    }

    pub fn read_u32(&self, offset: u32) -> u32 {
        match offset {
            0x00 => self.cmd as u32,
            0x04..=0x10 if (offset & 3) == 0 => self.ram[((offset - 0x04) / 4) as usize],
            0x14 => self.seg_en,
            _ => {
                let b0 = self.read_u8(offset) as u32;
                let b1 = self.read_u8(offset + 1) as u32;
                let b2 = self.read_u8(offset + 2) as u32;
                let b3 = self.read_u8(offset + 3) as u32;
                b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)
            }
        }
    }

    pub fn write_u32(&mut self, offset: u32, val: u32) {
        match offset {
            0x00 => self.cmd = val as u8,
            0x04..=0x10 if (offset & 3) == 0 => self.ram[((offset - 0x04) / 4) as usize] = val,
            0x14 => self.seg_en = val & 0x0FFF_FFFF,
            _ => {
                let b = val.to_le_bytes();
                for i in 0..4 {
                    self.write_u8(offset + i as u32, b[i]);
                }
            }
        }
    }
}
