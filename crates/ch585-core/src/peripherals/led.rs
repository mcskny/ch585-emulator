use std::collections::VecDeque;

use crate::peripherals::irq;
use crate::pfic::Pfic;

// R8_LED_CTRL_MOD (`0x00`) bits
pub const RB_LED_BIT_ORDER: u8 = 0x01;
pub const RB_LED_ALL_CLEAR: u8 = 0x02;
pub const RB_LED_OUT_POLAR: u8 = 0x04;
pub const RB_LED_OUT_EN: u8 = 0x08;
pub const RB_LED_DMA_EN: u8 = 0x10;
pub const RB_LED_IE_FIFO: u8 = 0x20;
pub const RB_LED_CHAN_MOD: u8 = 0xC0;

// R8_LED_CTRL_MOD1 (`0x02`) bits
pub const RB_LED_DMA_LOOP: u8 = 0x01;
pub const RB_IE_SEND_END: u8 = 0x02;

// R16_LED_STATUS (`0x04`) bits
pub const RB_LED_FIFO_COUNT: u16 = 0x000F;
pub const RB_LED_CLOCK: u16 = 0x0020;
pub const RB_LED_IF_FIFO: u16 = 0x0040;
pub const RB_LED_LOAD_FAIL: u16 = 0x0080;
pub const RB_LED_IF_DMA_END: u16 = 0x0100;
pub const RB_LED_IF_DMA_INT: u16 = 0x0200;
const STATUS_RW1C_MASK: u16 = RB_LED_IF_FIFO | RB_LED_IF_DMA_END | RB_LED_IF_DMA_INT;

/// Hardware LED dot-matrix / parallel serial controller (`0x4000_F000..=0x4000_F01F`, IRQ 39).
#[derive(Debug, Clone)]
pub struct Led {
    pub ctrl_mod: u8,     // 0x00
    pub clock_div: u8,    // 0x01
    pub ctrl_mod1: u8,    // 0x02
    pub status_flags: u16,// 0x04 RW1C bits (IF_FIFO, IF_DMA_END, IF_DMA_INT)
    pub fifo: VecDeque<u32>, // 0x08 (max 8 words)
    pub dma_len: u16,     // 0x10 (& 0x0FFF)
    pub dma_cnt: u16,     // 0x14 (& 0x0FFF)
    pub dma_beg: u32,     // 0x18 (& 0x01FFFC)
    pub dma_cur: u32,     // 0x1C (& 0x01FFFC)

    shift_cycles_rem: u32,
    pub dma_active_step: bool,
    pub tx_words: Vec<u32>,
    last_irq_asserted: bool,
    irq_dirty: bool,
}

impl Default for Led {
    fn default() -> Self {
        Self::new()
    }
}

impl Led {
    pub fn new() -> Self {
        Self {
            ctrl_mod: 0,
            clock_div: 1,
            ctrl_mod1: 0,
            status_flags: 0,
            fifo: VecDeque::with_capacity(8),
            dma_len: 0,
            dma_cnt: 0,
            dma_beg: 0,
            dma_cur: 0,
            shift_cycles_rem: 0,
            dma_active_step: false,
            tx_words: Vec::new(),
            last_irq_asserted: false,
            irq_dirty: true,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    #[inline]
    pub fn channels(&self) -> u32 {
        match (self.ctrl_mod & RB_LED_CHAN_MOD) >> 6 {
            0 => 1,
            1 => 2,
            2 => 4,
            _ => 8,
        }
    }

    #[inline]
    fn word_cycles(&self) -> u32 {
        let bits_per_chan = 32 / self.channels();
        let div = (self.clock_div as u32).max(1);
        bits_per_chan.saturating_mul(div).max(4)
    }

    #[inline]
    fn has_pending_dma_word(&self) -> bool {
        (self.ctrl_mod & RB_LED_DMA_EN) != 0 && self.dma_cnt > 0
    }

    #[inline]
    pub fn is_busy(&self) -> bool {
        (self.ctrl_mod & RB_LED_OUT_EN) != 0
            && (self.shift_cycles_rem > 0 || !self.fifo.is_empty() || self.has_pending_dma_word())
    }

    #[inline]
    pub fn next_event_cycles(&self) -> Option<u32> {
        if self.is_busy() {
            Some(self.shift_cycles_rem.max(1))
        } else {
            None
        }
    }

    #[inline]
    pub fn irq_asserted(&self) -> bool {
        let fifo_irq = (self.ctrl_mod & RB_LED_IE_FIFO) != 0
            && (self.status_flags & RB_LED_IF_FIFO) != 0;
        let dma_irq = ((self.ctrl_mod & RB_LED_DMA_EN) != 0
            || (self.ctrl_mod1 & RB_IE_SEND_END) != 0)
            && (self.status_flags & (RB_LED_IF_DMA_END | RB_LED_IF_DMA_INT)) != 0;
        fifo_irq || dma_irq
    }

    #[inline]
    fn update_fifo_flag(&mut self) {
        if self.fifo.len() <= 2 {
            if (self.status_flags & RB_LED_IF_FIFO) == 0 {
                self.status_flags |= RB_LED_IF_FIFO;
                self.irq_dirty = true;
            }
        }
    }

    #[inline]
    fn encode_wire_word(&self, mut word: u32) -> u32 {
        if (self.ctrl_mod & RB_LED_BIT_ORDER) == 0 {
            // MSB-first vs LSB-first preserved structurally; bit polarity inversion applied if requested
        }
        if (self.ctrl_mod & RB_LED_OUT_POLAR) != 0 {
            word = !word;
        }
        word
    }

    pub fn step(&mut self, mut cycles: u32, pfic: &mut Pfic, sram: &[u8]) {
        self.dma_active_step = false;

        if (self.ctrl_mod & RB_LED_OUT_EN) != 0 && cycles > 0 {
            while cycles > 0 && self.is_busy() {
                if self.shift_cycles_rem == 0 {
                    // Load next 32-bit word from FIFO or DMA
                    if let Some(raw) = self.fifo.pop_front() {
                        let out = self.encode_wire_word(raw);
                        self.tx_words.push(out);
                        self.shift_cycles_rem = self.word_cycles();
                        self.update_fifo_flag();
                    } else if self.has_pending_dma_word() {
                        let off = (self.dma_cur & 0x01_FFFC) as usize;
                        let raw = if off + 4 <= sram.len() {
                            u32::from_le_bytes([
                                sram[off],
                                sram[off + 1],
                                sram[off + 2],
                                sram[off + 3],
                            ])
                        } else {
                            0
                        };
                        self.dma_active_step = true;
                        let out = self.encode_wire_word(raw);
                        self.tx_words.push(out);
                        self.dma_cur = (self.dma_cur.wrapping_add(4)) & 0x01_FFFC;
                        self.dma_cnt = self.dma_cnt.saturating_sub(1);
                        self.shift_cycles_rem = self.word_cycles();
                        if self.dma_cnt == 0 {
                            self.status_flags |= RB_LED_IF_DMA_END | RB_LED_IF_DMA_INT;
                            self.irq_dirty = true;
                            if (self.ctrl_mod1 & RB_LED_DMA_LOOP) != 0 && self.dma_len > 0 {
                                self.dma_cnt = self.dma_len;
                                self.dma_cur = self.dma_beg;
                            }
                        }
                    } else {
                        break;
                    }
                }

                if cycles >= self.shift_cycles_rem {
                    cycles -= self.shift_cycles_rem;
                    self.shift_cycles_rem = 0;
                } else {
                    self.shift_cycles_rem -= cycles;
                    cycles = 0;
                }
            }
        }

        if self.irq_dirty {
            let asserted = self.irq_asserted();
            if asserted != self.last_irq_asserted {
                self.last_irq_asserted = asserted;
                pfic.sync_level_irq(irq::LED, asserted);
            }
            self.irq_dirty = false;
        }
    }

    pub fn read_status_u16(&self) -> u16 {
        let fifo_cnt = (self.fifo.len().min(8) as u16) & RB_LED_FIFO_COUNT;
        let clk_bit = if self.is_busy() { RB_LED_CLOCK } else { 0 };
        fifo_cnt | clk_bit | (self.status_flags & STATUS_RW1C_MASK)
    }

    pub fn read_u8(&self, offset: u32) -> u8 {
        match offset {
            0x00 => self.ctrl_mod,
            0x01 => self.clock_div,
            0x02 => self.ctrl_mod1,
            0x04 => self.read_status_u16() as u8,
            0x05 => (self.read_status_u16() >> 8) as u8,
            0x10 => self.dma_len as u8,
            0x11 => (self.dma_len >> 8) as u8,
            0x14 => self.dma_cnt as u8,
            0x15 => (self.dma_cnt >> 8) as u8,
            0x18..=0x1B => (self.dma_beg >> ((offset - 0x18) * 8)) as u8,
            0x1C..=0x1F => (self.dma_cur >> ((offset - 0x1C) * 8)) as u8,
            _ => 0,
        }
    }

    pub fn write_u8(&mut self, offset: u32, val: u8) {
        match offset {
            0x00 => {
                if (val & RB_LED_ALL_CLEAR) != 0 {
                    self.fifo.clear();
                    self.status_flags = 0;
                    self.shift_cycles_rem = 0;
                }
                let prev_dma = (self.ctrl_mod & RB_LED_DMA_EN) != 0;
                let next_dma = (val & RB_LED_DMA_EN) != 0;
                self.ctrl_mod = val & !RB_LED_ALL_CLEAR;
                if !prev_dma && next_dma && self.dma_cnt == 0 && self.dma_len > 0 {
                    self.dma_cnt = self.dma_len;
                    self.dma_cur = self.dma_beg;
                }
                self.irq_dirty = true;
            }
            0x01 => self.clock_div = val,
            0x02 => {
                self.ctrl_mod1 = val;
                self.irq_dirty = true;
            }
            0x04 => {
                self.status_flags &= !(val as u16 & STATUS_RW1C_MASK);
                self.irq_dirty = true;
            }
            0x05 => {
                self.status_flags &= !(((val as u16) << 8) & STATUS_RW1C_MASK);
                self.irq_dirty = true;
            }
            0x10 => {
                self.dma_len = (self.dma_len & 0x0F00) | (val as u16);
                self.dma_cnt = self.dma_len;
                self.dma_cur = self.dma_beg;
            }
            0x11 => {
                self.dma_len = (self.dma_len & 0x00FF) | (((val as u16) & 0x0F) << 8);
                self.dma_cnt = self.dma_len;
                self.dma_cur = self.dma_beg;
            }
            0x18..=0x1B => {
                let s = (offset - 0x18) * 8;
                self.dma_beg = ((self.dma_beg & !(0xFF << s)) | ((val as u32) << s)) & 0x01_FFFC;
                self.dma_cur = self.dma_beg;
            }
            _ => {}
        }
    }

    pub fn read_u16(&self, offset: u32) -> u16 {
        match offset {
            0x04 => self.read_status_u16(),
            0x10 => self.dma_len,
            0x14 => self.dma_cnt,
            _ => (self.read_u8(offset) as u16) | ((self.read_u8(offset + 1) as u16) << 8),
        }
    }

    pub fn write_u16(&mut self, offset: u32, val: u16) {
        match offset {
            0x04 => {
                self.status_flags &= !(val & STATUS_RW1C_MASK);
                self.irq_dirty = true;
            }
            0x10 => {
                self.dma_len = val & 0x0FFF;
                self.dma_cnt = self.dma_len;
                self.dma_cur = self.dma_beg;
            }
            _ => {
                self.write_u8(offset, val as u8);
                self.write_u8(offset + 1, (val >> 8) as u8);
            }
        }
    }

    pub fn read_u32(&self, offset: u32) -> u32 {
        match offset {
            0x04 => self.read_status_u16() as u32,
            0x10 => self.dma_len as u32,
            0x14 => self.dma_cnt as u32,
            0x18 => self.dma_beg,
            0x1C => self.dma_cur,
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
            0x08 => {
                if self.fifo.len() < 8 {
                    self.fifo.push_back(val);
                    if self.fifo.len() <= 2 {
                        self.status_flags |= RB_LED_IF_FIFO;
                    } else {
                        self.status_flags &= !RB_LED_IF_FIFO;
                    }
                    self.irq_dirty = true;
                }
            }
            0x10 => self.write_u16(0x10, val as u16),
            0x18 => {
                self.dma_beg = val & 0x01_FFFC;
                self.dma_cur = self.dma_beg;
            }
            _ => {
                let b = val.to_le_bytes();
                for i in 0..4 {
                    self.write_u8(offset + i as u32, b[i]);
                }
            }
        }
    }
}
