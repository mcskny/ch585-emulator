use std::fmt;

use crate::pfic::Pfic;

/// Hardware I2C peripheral (`0x4000_4800..=0x4000_4823`, IRQ 30).
///
/// Register layout and state machine semantics match WCH `CH585SFR.h` / `CH58x_i2c.c`:
/// - `0x00` `R16_I2C_CTRL1`
/// - `0x04` `R16_I2C_CTRL2`
/// - `0x08` `R16_I2C_OADDR1`
/// - `0x0C` `R16_I2C_OADDR2`
/// - `0x10` `R16_I2C_DATAR`
/// - `0x14` `R16_I2C_STAR1`
/// - `0x18` `R16_I2C_STAR2`
/// - `0x1C` `R16_I2C_CKCFGR`
/// - `0x20` `R16_I2C_RTR`
pub const I2C_IRQN: u8 = 30;

// CTRL1 bits
pub const RB_I2C_PE: u16 = 0x0001;
pub const RB_I2C_SMBUS: u16 = 0x0002;
pub const RB_I2C_SMBTYPE: u16 = 0x0008;
pub const RB_I2C_EBARP: u16 = 0x0010;
pub const RB_I2C_ENPEC: u16 = 0x0020;
pub const RB_I2C_ENGC: u16 = 0x0040;
pub const RB_I2C_NOSTRETCH: u16 = 0x0080;
pub const RB_I2C_START: u16 = 0x0100;
pub const RB_I2C_STOP: u16 = 0x0200;
pub const RB_I2C_ACK: u16 = 0x0400;
pub const RB_I2C_POS: u16 = 0x0800;
pub const RB_I2C_PEC: u16 = 0x1000;
pub const RB_I2C_ALERT: u16 = 0x2000;
pub const RB_I2C_SWRST: u16 = 0x8000;

// CTRL2 bits
pub const RB_I2C_FREQ: u16 = 0x003F;
pub const RB_I2C_ITERREN: u16 = 0x0100;
pub const RB_I2C_ITEVTEN: u16 = 0x0200;
pub const RB_I2C_ITBUFEN: u16 = 0x0400;

// OADDR1 / OADDR2 bits
pub const RB_I2C_ADD0: u16 = 0x0001;
pub const RB_I2C_ADD7_1: u16 = 0x00FE;
pub const RB_I2C_ADD9_8: u16 = 0x0300;
pub const RB_I2C_ADDMODE: u16 = 0x8000;
pub const RB_I2C_ENDUAL: u16 = 0x0001;
pub const RB_I2C_ADD2: u16 = 0x00FE;

// STAR1 bits
pub const RB_I2C_SB: u16 = 0x0001;
pub const RB_I2C_ADDR: u16 = 0x0002;
pub const RB_I2C_BTF: u16 = 0x0004;
pub const RB_I2C_ADD10: u16 = 0x0008;
pub const RB_I2C_STOPF: u16 = 0x0010;
pub const RB_I2C_RXNE: u16 = 0x0040;
pub const RB_I2C_TXE: u16 = 0x0080;
pub const RB_I2C_BERR: u16 = 0x0100;
pub const RB_I2C_ARLO: u16 = 0x0200;
pub const RB_I2C_AF: u16 = 0x0400;
pub const RB_I2C_OVR: u16 = 0x0800;
pub const RB_I2C_PECERR: u16 = 0x1000;
pub const RB_I2C_TIMEOUT: u16 = 0x4000;
pub const RB_I2C_SMBALERT: u16 = 0x8000;
const STAR1_RW0_ERR_MASK: u16 = 0xDF00;
const STAR1_ALL_ERR_MASK: u16 = 0xDF00;
const STAR1_EVT_MASK: u16 = RB_I2C_SB | RB_I2C_ADDR | RB_I2C_ADD10 | RB_I2C_STOPF | RB_I2C_BTF;
const STAR1_BUF_MASK: u16 = RB_I2C_RXNE | RB_I2C_TXE;

// STAR2 bits
pub const RB_I2C_MSL: u16 = 0x0001;
pub const RB_I2C_BUSY: u16 = 0x0002;
pub const RB_I2C_TRA: u16 = 0x0004;
pub const RB_I2C_GENCALL: u16 = 0x0010;
pub const RB_I2C_SMBDEFAULT: u16 = 0x0020;
pub const RB_I2C_SMBHOST: u16 = 0x0040;
pub const RB_I2C_DUALF: u16 = 0x0080;
pub const RB_I2C_PECX_MASK: u16 = 0xFF00;

// CKCFGR bits
pub const RB_I2C_CCR: u16 = 0x0FFF;
pub const RB_I2C_DUTY: u16 = 0x4000;
pub const RB_I2C_F_S: u16 = 0x8000;

// RTR bits
pub const RB_I2C_TRISE: u16 = 0x003F;

#[inline]
fn crc8_pec_step(mut pec: u8, byte: u8) -> u8 {
    pec ^= byte;
    for _ in 0..8 {
        if (pec & 0x80) != 0 {
            pec = (pec << 1) ^ 0x07;
        } else {
            pec <<= 1;
        }
    }
    pec
}

/// Virtual slave device attached directly to a single chip's I2C bus.
pub trait I2cSlave: Send {
    /// Called on START/repeated-START + address phase. Return `true` to ACK the address.
    /// `addr` is the 7-bit address (`0..=0x7F`) when `is_10bit == false`, or the 10-bit
    /// address (`0..=0x3FF`) when `is_10bit == true`.
    fn on_address(&mut self, addr: u16, is_10bit: bool, read: bool) -> bool;

    /// Called when the master writes one byte to this slave. Return `true` to ACK, `false` to NACK.
    fn on_write(&mut self, byte: u8) -> bool {
        let _ = byte;
        true
    }

    /// Called when the master reads one byte from this slave.
    fn on_read(&mut self) -> u8 {
        0xFF
    }

    /// Called on STOP condition or repeated START terminating the current transaction.
    fn on_stop(&mut self) {}
}

/// Generic virtual register-bank / EEPROM slave implementing [`I2cSlave`].
#[derive(Debug, Clone)]
pub struct I2cMemorySlave {
    pub addr: u16,
    pub is_10bit: bool,
    pub mem: Vec<u8>,
    pub ptr: usize,
    addr_phase_pending: bool,
    pub nack_writes: bool,
    pub tx_count: u64,
    pub rx_count: u64,
}

impl I2cMemorySlave {
    pub fn new_7bit(addr_7bit: u8, size: usize) -> Self {
        Self {
            addr: (addr_7bit & 0x7F) as u16,
            is_10bit: false,
            mem: vec![0xFF; size.max(1)],
            ptr: 0,
            addr_phase_pending: false,
            nack_writes: false,
            tx_count: 0,
            rx_count: 0,
        }
    }

    pub fn new_10bit(addr_10bit: u16, size: usize) -> Self {
        Self {
            addr: addr_10bit & 0x03FF,
            is_10bit: true,
            mem: vec![0xFF; size.max(1)],
            ptr: 0,
            addr_phase_pending: false,
            nack_writes: false,
            tx_count: 0,
            rx_count: 0,
        }
    }
}

impl I2cSlave for I2cMemorySlave {
    fn on_address(&mut self, addr: u16, is_10bit: bool, read: bool) -> bool {
        if self.is_10bit == is_10bit && self.addr == addr {
            if !read {
                self.addr_phase_pending = true;
            }
            true
        } else {
            false
        }
    }

    fn on_write(&mut self, byte: u8) -> bool {
        if self.nack_writes {
            return false;
        }
        if self.addr_phase_pending {
            self.ptr = (byte as usize) % self.mem.len();
            self.addr_phase_pending = false;
        } else {
            let idx = self.ptr % self.mem.len();
            self.mem[idx] = byte;
            self.ptr = (idx + 1) % self.mem.len();
            self.rx_count += 1;
        }
        true
    }

    fn on_read(&mut self) -> u8 {
        let idx = self.ptr % self.mem.len();
        let val = self.mem[idx];
        self.ptr = (idx + 1) % self.mem.len();
        self.tx_count += 1;
        val
    }

    fn on_stop(&mut self) {
        self.addr_phase_pending = false;
    }
}

/// Bus-level master action exposed for multi-chip `MultiChipCluster` bridging.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum I2cMasterAction {
    Address {
        addr: u16,
        is_10bit: bool,
        read: bool,
    },
    WriteByte(u8),
    ReadByte {
        ack: bool,
    },
    Stop,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MasterPhase {
    Idle,
    StartPending,
    WaitAddr1,
    Addr10SecondPending,
    AddrWaitClear,
    TxWaitData,
    TxShifting(u8),
    RxIdle,
    RxShifting,
    StopPending,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SlavePhase {
    Idle,
    ReceivingAddrAckWait,
    Receiving,
    TransmittingAddrAckWait,
    Transmitting,
}

pub struct I2c {
    pub ctrl1: u16,
    pub ctrl2: u16,
    pub oaddr1: u16,
    pub oaddr2: u16,
    pub datar_rx: u8,
    pub datar_tx: u8,
    tx_dr_loaded: bool,
    pub star1: u16,
    pub star2: u16,
    pub ckcfgr: u16,
    pub rtr: u16,
    pub pec_calc: u8,

    master_phase: MasterPhase,
    slave_phase: SlavePhase,
    shift_cycles_rem: u32,
    addr1_pending: bool,
    active_local_slave: Option<usize>,
    active_10bit_addr: Option<u16>,
    star1_read_for_addr: bool,
    star1_read_for_stopf: bool,
    last_irq_asserted: bool,
    pub irq_dirty: bool,

    pub slaves: Vec<Box<dyn I2cSlave>>,
    pub bus_connected: bool,
    pub pending_master_action: Option<I2cMasterAction>,
    last_bus_error: bool,
}

impl fmt::Debug for I2c {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("I2c")
            .field("ctrl1", &format_args!("{:#06x}", self.ctrl1))
            .field("ctrl2", &format_args!("{:#06x}", self.ctrl2))
            .field("star1", &format_args!("{:#06x}", self.star1))
            .field("star2", &format_args!("{:#06x}", self.star2))
            .field("master_phase", &self.master_phase)
            .field("slave_phase", &self.slave_phase)
            .field("slaves", &self.slaves.len())
            .finish()
    }
}

impl Default for I2c {
    fn default() -> Self {
        Self::new()
    }
}

impl I2c {
    pub fn new() -> Self {
        Self {
            ctrl1: 0,
            ctrl2: 0,
            oaddr1: 0,
            oaddr2: 0,
            datar_rx: 0,
            datar_tx: 0,
            tx_dr_loaded: false,
            star1: 0,
            star2: 0,
            ckcfgr: 0,
            rtr: 0x0002,
            pec_calc: 0,
            master_phase: MasterPhase::Idle,
            slave_phase: SlavePhase::Idle,
            shift_cycles_rem: 0,
            addr1_pending: false,
            active_local_slave: None,
            active_10bit_addr: None,
            star1_read_for_addr: false,
            star1_read_for_stopf: false,
            last_irq_asserted: false,
            irq_dirty: true,
            slaves: Vec::new(),
            bus_connected: false,
            pending_master_action: None,
            last_bus_error: false,
        }
    }

    pub fn reset(&mut self) {
        let slaves = std::mem::take(&mut self.slaves);
        let bus_connected = self.bus_connected;
        *self = Self::new();
        self.slaves = slaves;
        self.bus_connected = bus_connected;
    }

    pub fn attach_slave(&mut self, slave: Box<dyn I2cSlave>) {
        self.slaves.push(slave);
    }

    #[inline]
    fn byte_transfer_cycles(&self) -> u32 {
        let ccr = (self.ckcfgr & RB_I2C_CCR) as u32;
        if ccr == 0 {
            return 160;
        }
        let mult = if (self.ckcfgr & RB_I2C_F_S) != 0 {
            if (self.ckcfgr & RB_I2C_DUTY) != 0 {
                25
            } else {
                3
            }
        } else {
            2
        };
        // 9 SCL clocks (8 data bits + ACK bit) * SCL period in PCLK/SYSCLK cycles.
        ccr.saturating_mul(mult).saturating_mul(9).clamp(18, 50_000)
    }

    #[inline]
    fn pec_enabled(&self) -> bool {
        (self.ctrl1 & RB_I2C_ENPEC) != 0
    }

    #[inline]
    fn update_pec(&mut self, byte: u8) {
        if self.pec_enabled() {
            self.pec_calc = crc8_pec_step(self.pec_calc, byte);
            self.star2 = (self.star2 & !RB_I2C_PECX_MASK) | ((self.pec_calc as u16) << 8);
        }
    }

    #[inline]
    pub fn irq_asserted(&self) -> bool {
        if (self.ctrl1 & RB_I2C_PE) == 0 {
            return false;
        }
        let evt = (self.ctrl2 & RB_I2C_ITEVTEN) != 0 && (self.star1 & STAR1_EVT_MASK) != 0;
        let buf = (self.ctrl2 & (RB_I2C_ITEVTEN | RB_I2C_ITBUFEN))
            == (RB_I2C_ITEVTEN | RB_I2C_ITBUFEN)
            && (self.star1 & STAR1_BUF_MASK) != 0;
        let err = (self.ctrl2 & RB_I2C_ITERREN) != 0 && (self.star1 & STAR1_ALL_ERR_MASK) != 0;
        evt || buf || err
    }

    #[inline]
    pub fn is_busy_or_pending(&self) -> bool {
        self.shift_cycles_rem > 0
            || self.master_phase != MasterPhase::Idle
            || self.pending_master_action.is_some()
            || self.irq_asserted()
    }

    #[inline]
    pub fn next_event_cycles(&self) -> Option<u32> {
        if self.shift_cycles_rem > 0 {
            Some(self.shift_cycles_rem.max(1))
        } else if matches!(
            self.master_phase,
            MasterPhase::StartPending | MasterPhase::StopPending
        ) {
            Some(1)
        } else {
            None
        }
    }

    #[inline]
    fn release_local_slave(&mut self) {
        if let Some(idx) = self.active_local_slave.take() {
            if let Some(s) = self.slaves.get_mut(idx) {
                s.on_stop();
            }
        }
    }

    fn abort_disable(&mut self) {
        self.release_local_slave();
        self.star1 = 0;
        self.star2 = 0;
        self.pec_calc = 0;
        self.tx_dr_loaded = false;
        self.shift_cycles_rem = 0;
        self.addr1_pending = false;
        self.active_10bit_addr = None;
        self.star1_read_for_addr = false;
        self.star1_read_for_stopf = false;
        self.master_phase = MasterPhase::Idle;
        self.slave_phase = SlavePhase::Idle;
        self.pending_master_action = None;
        self.ctrl1 &= !(RB_I2C_START | RB_I2C_STOP | RB_I2C_PEC);
        self.irq_dirty = true;
    }

    #[inline]
    pub fn step(&mut self, cycles: u32, pfic: &mut Pfic) {
        if (self.ctrl1 & RB_I2C_PE) != 0 {
            match self.master_phase {
                MasterPhase::StartPending => {
                    self.ctrl1 &= !RB_I2C_START;
                    self.star1 &= !(RB_I2C_SB | RB_I2C_ADDR | RB_I2C_ADD10 | RB_I2C_BTF | RB_I2C_TXE);
                    self.star1 |= RB_I2C_SB;
                    self.star2 |= RB_I2C_MSL | RB_I2C_BUSY;
                    self.star2 &= !RB_I2C_TRA;
                    self.tx_dr_loaded = false;
                    self.master_phase = MasterPhase::WaitAddr1;
                    self.irq_dirty = true;
                }
                MasterPhase::StopPending => {
                    self.finish_master_stop();
                }
                MasterPhase::TxShifting(byte) => {
                    if cycles >= self.shift_cycles_rem {
                        self.shift_cycles_rem = 0;
                        self.complete_tx_shift(byte);
                    } else {
                        self.shift_cycles_rem -= cycles;
                    }
                }
                MasterPhase::RxShifting => {
                    if cycles >= self.shift_cycles_rem {
                        self.shift_cycles_rem = 0;
                        self.complete_rx_shift();
                    } else {
                        self.shift_cycles_rem -= cycles;
                    }
                }
                _ => {}
            }
        }

        if self.irq_dirty {
            let asserted = self.irq_asserted();
            if asserted != self.last_irq_asserted {
                self.last_irq_asserted = asserted;
                pfic.sync_level_irq(I2C_IRQN, asserted);
            }
            self.irq_dirty = false;
        }
    }

    fn start_tx_shift(&mut self, byte: u8) {
        self.master_phase = MasterPhase::TxShifting(byte);
        self.shift_cycles_rem = self.byte_transfer_cycles();
        self.irq_dirty = true;
    }

    fn start_rx_shift(&mut self) {
        self.master_phase = MasterPhase::RxShifting;
        self.shift_cycles_rem = self.byte_transfer_cycles();
        self.irq_dirty = true;
    }

    fn dispatch_master_address(&mut self, addr: u16, is_10bit: bool, read: bool) {
        self.release_local_slave();
        let mut acked = false;
        for (i, s) in self.slaves.iter_mut().enumerate() {
            if s.on_address(addr, is_10bit, read) {
                self.active_local_slave = Some(i);
                acked = true;
                break;
            }
        }
        if acked {
            self.finish_master_address_ack(read);
        } else if self.bus_connected {
            self.pending_master_action = Some(I2cMasterAction::Address {
                addr,
                is_10bit,
                read,
            });
            self.master_phase = MasterPhase::AddrWaitClear;
        } else {
            self.finish_master_nack();
        }
    }

    fn finish_master_address_ack(&mut self, read: bool) {
        self.star1 &= !(RB_I2C_SB | RB_I2C_ADD10 | RB_I2C_AF);
        self.star1 |= RB_I2C_ADDR;
        self.star2 |= RB_I2C_MSL | RB_I2C_BUSY;
        if read {
            self.star2 &= !RB_I2C_TRA;
            self.star1 &= !RB_I2C_TXE;
        } else {
            self.star2 |= RB_I2C_TRA;
            self.star1 |= RB_I2C_TXE;
        }
        self.master_phase = MasterPhase::AddrWaitClear;
        self.irq_dirty = true;
    }

    fn finish_master_nack(&mut self) {
        self.star1 &= !(RB_I2C_SB | RB_I2C_ADDR | RB_I2C_ADD10);
        self.star1 |= RB_I2C_AF;
        self.tx_dr_loaded = false;
        self.master_phase = MasterPhase::Idle;
        self.irq_dirty = true;
    }

    fn complete_tx_shift(&mut self, byte: u8) {
        if self.addr1_pending {
            self.addr1_pending = false;
            let addr7 = (byte >> 1) as u16;
            let read = (byte & 1) != 0;
            if (byte & 0xF8) == 0xF0 {
                if read {
                    let addr10 = self
                        .active_10bit_addr
                        .unwrap_or((((byte >> 1) & 0x03) as u16) << 8);
                    self.dispatch_master_address(addr10, true, true);
                    return;
                }
                // First byte of 10-bit write address
                self.star1 &= !RB_I2C_SB;
                self.star1 |= RB_I2C_ADD10;
                self.active_10bit_addr = Some((((byte >> 1) & 0x03) as u16) << 8);
                self.master_phase = MasterPhase::Addr10SecondPending;
                self.irq_dirty = true;
                return;
            }
            self.active_10bit_addr = None;
            self.dispatch_master_address(addr7, false, read);
            return;
        }

        if (self.star1 & RB_I2C_ADD10) != 0 {
            // 2nd byte of 10-bit write address
            let base = self.active_10bit_addr.unwrap_or(0) & 0x0300;
            let addr10 = base | (byte as u16);
            self.active_10bit_addr = Some(addr10);
            self.dispatch_master_address(addr10, true, false);
            return;
        }

        // Data byte write in Master TX mode
        self.update_pec(byte);
        if let Some(idx) = self.active_local_slave {
            let acked = self.slaves[idx].on_write(byte);
            self.finish_master_data_write(acked);
        } else if self.bus_connected {
            self.pending_master_action = Some(I2cMasterAction::WriteByte(byte));
            self.master_phase = MasterPhase::TxWaitData;
        } else {
            self.finish_master_nack();
        }
    }

    fn finish_master_data_write(&mut self, acked: bool) {
        if !acked {
            self.star1 &= !RB_I2C_BTF;
            self.star1 |= RB_I2C_AF;
            self.tx_dr_loaded = false;
            self.master_phase = MasterPhase::Idle;
            self.irq_dirty = true;
            return;
        }
        if self.tx_dr_loaded {
            // Next byte already queued in DATAR -> shift it immediately while TXE stays 1
            let next = self.datar_tx;
            self.tx_dr_loaded = false;
            self.star1 |= RB_I2C_TXE;
            self.star1 &= !RB_I2C_BTF;
            self.start_tx_shift(next);
        } else if (self.ctrl1 & RB_I2C_STOP) != 0 {
            self.finish_master_stop();
        } else {
            self.star1 |= RB_I2C_TXE | RB_I2C_BTF;
            self.master_phase = MasterPhase::TxWaitData;
            if (self.ctrl1 & RB_I2C_START) != 0 {
                self.master_phase = MasterPhase::StartPending;
            }
            self.irq_dirty = true;
        }
    }

    fn complete_rx_shift(&mut self) {
        let ack = (self.ctrl1 & RB_I2C_ACK) != 0;
        if let Some(idx) = self.active_local_slave {
            let byte = self.slaves[idx].on_read();
            self.finish_master_data_read(byte);
        } else if self.bus_connected {
            self.pending_master_action = Some(I2cMasterAction::ReadByte { ack });
            self.master_phase = MasterPhase::RxIdle;
        } else {
            self.finish_master_data_read(0xFF);
        }
    }

    fn finish_master_data_read(&mut self, byte: u8) {
        self.update_pec(byte);
        if (self.star1 & RB_I2C_RXNE) != 0 {
            self.star1 |= RB_I2C_OVR;
        }
        self.datar_rx = byte;
        self.star1 |= RB_I2C_RXNE;
        self.master_phase = MasterPhase::RxIdle;
        self.irq_dirty = true;
    }

    fn finish_master_stop(&mut self) {
        self.release_local_slave();
        if self.bus_connected && self.pending_master_action.is_none() {
            self.pending_master_action = Some(I2cMasterAction::Stop);
        }
        self.ctrl1 &= !RB_I2C_STOP;
        self.star1 &= !(RB_I2C_SB | RB_I2C_ADDR | RB_I2C_ADD10 | RB_I2C_BTF | RB_I2C_TXE);
        self.star2 &= !(RB_I2C_MSL | RB_I2C_BUSY | RB_I2C_TRA);
        self.tx_dr_loaded = false;
        self.pec_calc = 0;
        self.star2 &= !RB_I2C_PECX_MASK;
        self.active_10bit_addr = None;
        self.master_phase = if (self.ctrl1 & RB_I2C_START) != 0 {
            MasterPhase::StartPending
        } else {
            MasterPhase::Idle
        };
        self.irq_dirty = true;
    }

    // --- External MultiChipCluster master completion hooks ---

    pub fn complete_master_address(&mut self, acked: bool, read: bool) {
        self.pending_master_action = None;
        if acked {
            self.finish_master_address_ack(read);
        } else {
            self.finish_master_nack();
        }
    }

    pub fn complete_master_write(&mut self, acked: bool) {
        self.pending_master_action = None;
        self.finish_master_data_write(acked);
    }

    pub fn complete_master_read(&mut self, byte: u8) {
        self.pending_master_action = None;
        self.finish_master_data_read(byte);
    }

    pub fn clear_pending_master_action(&mut self) {
        self.pending_master_action = None;
    }

    // --- External MultiChipCluster slave-side bus handlers ---

    fn match_own_address(&self, addr: u16, is_10bit: bool, read: bool) -> Option<(bool, bool)> {
        if (self.ctrl1 & RB_I2C_PE) == 0 || (self.ctrl1 & RB_I2C_ACK) == 0 {
            return None;
        }
        if !is_10bit && !read && addr == 0 && (self.ctrl1 & RB_I2C_ENGC) != 0 {
            return Some((false, true)); // general call
        }
        let own_10bit = (self.oaddr1 & RB_I2C_ADDMODE) != 0;
        if is_10bit == own_10bit {
            let own1 = if own_10bit {
                self.oaddr1 & 0x03FF
            } else {
                (self.oaddr1 & RB_I2C_ADD7_1) >> 1
            };
            if addr == own1 {
                return Some((false, false));
            }
        }
        if !is_10bit && (self.oaddr2 & RB_I2C_ENDUAL) != 0 {
            let own2 = (self.oaddr2 & RB_I2C_ADD2) >> 1;
            if addr == own2 {
                return Some((true, false));
            }
        }
        None
    }

    pub fn slave_try_address(&mut self, addr: u16, is_10bit: bool, read: bool) -> bool {
        let Some((dualf, gencall)) = self.match_own_address(addr, is_10bit, read) else {
            return false;
        };
        self.star1 &= !(RB_I2C_STOPF | RB_I2C_AF);
        self.star1 |= RB_I2C_ADDR;
        self.star2 &= !(RB_I2C_MSL | RB_I2C_TRA | RB_I2C_DUALF | RB_I2C_GENCALL);
        self.star2 |= RB_I2C_BUSY;
        if dualf {
            self.star2 |= RB_I2C_DUALF;
        }
        if gencall {
            self.star2 |= RB_I2C_GENCALL;
        }
        if read {
            self.star2 |= RB_I2C_TRA;
            self.tx_dr_loaded = false;
            self.slave_phase = SlavePhase::TransmittingAddrAckWait;
        } else {
            self.slave_phase = SlavePhase::ReceivingAddrAckWait;
        }
        self.irq_dirty = true;
        true
    }

    /// Returns `Err(())` when slave is clock-stretching (previous byte unread in `DATAR`).
    pub fn slave_try_write(&mut self, byte: u8) -> Result<bool, ()> {
        if (self.ctrl1 & RB_I2C_PE) == 0 {
            return Ok(false);
        }
        if (self.star1 & RB_I2C_RXNE) != 0 {
            if (self.ctrl1 & RB_I2C_NOSTRETCH) != 0 {
                self.star1 |= RB_I2C_OVR;
                self.irq_dirty = true;
                return Ok(false);
            }
            return Err(());
        }
        if self.slave_phase == SlavePhase::ReceivingAddrAckWait && (self.star1 & RB_I2C_ADDR) != 0 {
            return Err(());
        }
        let ack = (self.ctrl1 & RB_I2C_ACK) != 0;
        self.datar_rx = byte;
        self.star1 |= RB_I2C_RXNE;
        self.update_pec(byte);
        self.irq_dirty = true;
        Ok(ack)
    }

    /// Returns `Err(())` when slave is clock-stretching waiting for firmware to write `DATAR`.
    pub fn slave_try_read(&mut self) -> Result<u8, ()> {
        if (self.ctrl1 & RB_I2C_PE) == 0 {
            return Ok(0xFF);
        }
        if (self.star1 & RB_I2C_ADDR) != 0 {
            if (self.ctrl1 & RB_I2C_NOSTRETCH) != 0 {
                return Ok(0xFF);
            }
            return Err(());
        }
        if !self.tx_dr_loaded {
            if (self.ctrl1 & RB_I2C_NOSTRETCH) != 0 {
                self.star1 |= RB_I2C_OVR;
                self.irq_dirty = true;
                return Ok(0xFF);
            }
            return Err(());
        }
        let out = self.datar_tx;
        self.tx_dr_loaded = false;
        self.star1 |= RB_I2C_TXE;
        self.update_pec(out);
        self.irq_dirty = true;
        Ok(out)
    }

    pub fn slave_on_nack(&mut self) {
        self.star1 |= RB_I2C_AF;
        self.star1 &= !(RB_I2C_TXE | RB_I2C_BTF);
        self.tx_dr_loaded = false;
        self.irq_dirty = true;
    }

    pub fn slave_on_stop(&mut self) {
        if self.slave_phase != SlavePhase::Idle {
            self.star1 &= !(RB_I2C_TXE | RB_I2C_BTF);
            self.star1 |= RB_I2C_STOPF;
            self.star2 &= !(RB_I2C_BUSY | RB_I2C_TRA | RB_I2C_DUALF | RB_I2C_GENCALL);
            self.slave_phase = SlavePhase::Idle;
            self.irq_dirty = true;
        }
    }

    // --- Register access ---

    pub fn read_u16(&mut self, offset: u32) -> u16 {
        match offset & !0x03 {
            0x00 => self.ctrl1,
            0x04 => self.ctrl2,
            0x08 => self.oaddr1,
            0x0C => self.oaddr2,
            0x10 => self.read_datar() as u16,
            0x14 => {
                if (self.star1 & RB_I2C_ADDR) != 0 {
                    self.star1_read_for_addr = true;
                }
                if (self.star1 & RB_I2C_STOPF) != 0 {
                    self.star1_read_for_stopf = true;
                }
                self.star1
            }
            0x18 => {
                if self.star1_read_for_addr && (self.star1 & RB_I2C_ADDR) != 0 {
                    self.star1 &= !RB_I2C_ADDR;
                    self.star1_read_for_addr = false;
                    self.on_addr_cleared();
                }
                self.star2
            }
            0x1C => self.ckcfgr,
            0x20 => self.rtr,
            _ => 0,
        }
    }

    fn on_addr_cleared(&mut self) {
        if (self.star2 & RB_I2C_MSL) != 0 {
            if (self.star2 & RB_I2C_TRA) != 0 {
                self.star1 |= RB_I2C_TXE;
                self.master_phase = MasterPhase::TxWaitData;
            } else {
                // Master receiver starts clocking the first byte once ADDR is cleared
                self.start_rx_shift();
            }
        } else if (self.star2 & RB_I2C_TRA) != 0 {
            // Slave transmitter requests first byte via TXE
            self.star1 |= RB_I2C_TXE;
            self.slave_phase = SlavePhase::Transmitting;
        } else {
            self.slave_phase = SlavePhase::Receiving;
        }
        self.irq_dirty = true;
    }

    fn read_datar(&mut self) -> u8 {
        let val = self.datar_rx;
        self.star1 &= !(RB_I2C_RXNE | RB_I2C_BTF);
        if (self.star2 & RB_I2C_MSL) != 0
            && (self.star2 & RB_I2C_TRA) == 0
            && self.master_phase == MasterPhase::RxIdle
        {
            let ack = (self.ctrl1 & RB_I2C_ACK) != 0;
            let stop = (self.ctrl1 & RB_I2C_STOP) != 0;
            let start = (self.ctrl1 & RB_I2C_START) != 0;
            if stop {
                self.master_phase = MasterPhase::StopPending;
            } else if start {
                self.master_phase = MasterPhase::StartPending;
            } else if ack {
                self.start_rx_shift();
            }
        }
        self.irq_dirty = true;
        val
    }

    pub fn write_u16(&mut self, offset: u32, val: u16) {
        match offset & !0x03 {
            0x00 => {
                if self.star1_read_for_stopf && (self.star1 & RB_I2C_STOPF) != 0 {
                    self.star1 &= !RB_I2C_STOPF;
                    self.star1_read_for_stopf = false;
                }
                if (val & RB_I2C_SWRST) != 0 {
                    self.abort_disable();
                    self.ctrl1 = RB_I2C_SWRST;
                    return;
                }
                let prev_pe = (self.ctrl1 & RB_I2C_PE) != 0;
                let next_pe = (val & RB_I2C_PE) != 0;
                self.ctrl1 = val & !RB_I2C_SWRST;
                if prev_pe && !next_pe {
                    self.abort_disable();
                    self.ctrl1 = val & !RB_I2C_SWRST;
                    return;
                }
                if (self.ctrl1 & RB_I2C_PE) != 0 {
                    if (self.ctrl1 & RB_I2C_START) != 0
                        && self.pending_master_action.is_none()
                        && matches!(
                            self.master_phase,
                            MasterPhase::Idle | MasterPhase::TxWaitData | MasterPhase::RxIdle
                        )
                    {
                        self.master_phase = MasterPhase::StartPending;
                    }
                    if (self.ctrl1 & RB_I2C_STOP) != 0 && self.pending_master_action.is_none() {
                        match self.master_phase {
                            MasterPhase::TxWaitData | MasterPhase::RxIdle | MasterPhase::AddrWaitClear => {
                                self.finish_master_stop();
                            }
                            MasterPhase::Idle if (self.star2 & RB_I2C_MSL) != 0 => {
                                self.finish_master_stop();
                            }
                            _ => {}
                        }
                    }
                    if (self.ctrl1 & RB_I2C_PEC) != 0 {
                        self.ctrl1 &= !RB_I2C_PEC;
                        if (self.star2 & RB_I2C_TRA) != 0 {
                            let pec = self.pec_calc;
                            self.write_datar(pec);
                        }
                    }
                }
                self.irq_dirty = true;
            }
            0x04 => {
                self.ctrl2 = val & (RB_I2C_FREQ | RB_I2C_ITERREN | RB_I2C_ITEVTEN | RB_I2C_ITBUFEN);
                self.irq_dirty = true;
            }
            0x08 => self.oaddr1 = val & (RB_I2C_ADDMODE | RB_I2C_ADD9_8 | RB_I2C_ADD7_1 | RB_I2C_ADD0),
            0x0C => self.oaddr2 = val & (RB_I2C_ADD2 | RB_I2C_ENDUAL),
            0x10 => self.write_datar(val as u8),
            0x14 => {
                // RW0 error flags: writing 0 clears, writing 1 leaves unchanged
                self.star1 &= val | !STAR1_RW0_ERR_MASK;
                self.irq_dirty = true;
            }
            0x18 => {} // STAR2 is read-only
            0x1C => self.ckcfgr = val & (RB_I2C_F_S | RB_I2C_DUTY | RB_I2C_CCR),
            0x20 => self.rtr = val & RB_I2C_TRISE,
            _ => {}
        }
    }

    fn write_datar(&mut self, byte: u8) {
        if (self.ctrl1 & RB_I2C_PE) == 0 {
            return;
        }
        if (self.star2 & RB_I2C_MSL) != 0 || self.master_phase == MasterPhase::WaitAddr1 {
            match self.master_phase {
                MasterPhase::WaitAddr1 => {
                    self.star1 &= !RB_I2C_SB;
                    self.addr1_pending = true;
                    self.master_phase = MasterPhase::TxShifting(byte);
                    self.shift_cycles_rem = self.byte_transfer_cycles();
                }
                MasterPhase::Addr10SecondPending => {
                    self.addr1_pending = false;
                    self.master_phase = MasterPhase::TxShifting(byte);
                    self.shift_cycles_rem = self.byte_transfer_cycles();
                }
                MasterPhase::AddrWaitClear | MasterPhase::TxWaitData => {
                    if self.pending_master_action.is_some() {
                        self.datar_tx = byte;
                        self.tx_dr_loaded = true;
                        self.star1 &= !(RB_I2C_TXE | RB_I2C_BTF);
                    } else {
                        self.star1 &= !RB_I2C_BTF;
                        self.star1 |= RB_I2C_TXE;
                        self.tx_dr_loaded = false;
                        self.start_tx_shift(byte);
                    }
                }
                MasterPhase::TxShifting(_) => {
                    self.datar_tx = byte;
                    self.tx_dr_loaded = true;
                    self.star1 &= !(RB_I2C_TXE | RB_I2C_BTF);
                }
                _ => {
                    self.datar_tx = byte;
                }
            }
        } else {
            // Slave TX path
            self.datar_tx = byte;
            self.tx_dr_loaded = true;
            self.star1 &= !(RB_I2C_TXE | RB_I2C_BTF);
        }
        self.irq_dirty = true;
    }

    pub fn read_u8(&mut self, offset: u32) -> u8 {
        let lo = (offset & 1) == 0;
        if !lo {
            let v = match offset & !0x03 {
                0x00 => (self.ctrl1 >> 8) as u8,
                0x04 => (self.ctrl2 >> 8) as u8,
                0x08 => (self.oaddr1 >> 8) as u8,
                0x0C => (self.oaddr2 >> 8) as u8,
                0x14 => (self.star1 >> 8) as u8,
                0x18 => (self.star2 >> 8) as u8,
                0x1C => (self.ckcfgr >> 8) as u8,
                0x20 => (self.rtr >> 8) as u8,
                _ => 0,
            };
            return v;
        }
        if (offset & 0x03) == 0 {
            self.read_u16(offset) as u8
        } else {
            0
        }
    }

    pub fn write_u8(&mut self, offset: u32, val: u8) {
        let reg = offset & !0x03;
        if (offset & 0x03) >= 2 {
            return;
        }
        if reg == 0x10 {
            if (offset & 0x03) == 0 {
                self.write_datar(val);
            }
            return;
        }
        let cur = match reg {
            0x00 => self.ctrl1,
            0x04 => self.ctrl2,
            0x08 => self.oaddr1,
            0x0C => self.oaddr2,
            0x14 => self.star1,
            0x1C => self.ckcfgr,
            0x20 => self.rtr,
            _ => return,
        };
        let next = if (offset & 1) == 0 {
            (cur & 0xFF00) | (val as u16)
        } else {
            (cur & 0x00FF) | ((val as u16) << 8)
        };
        self.write_u16(reg, next);
    }

    pub fn read_u32(&mut self, offset: u32) -> u32 {
        self.read_u16(offset) as u32
    }

    pub fn write_u32(&mut self, offset: u32, val: u32) {
        self.write_u16(offset, val as u16);
    }

    #[allow(dead_code)]
    pub(crate) fn clear_bus_error_flag(&mut self) {
        self.last_bus_error = false;
    }
}
