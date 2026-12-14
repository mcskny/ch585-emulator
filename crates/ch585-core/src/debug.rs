use std::collections::BTreeSet;

use crate::bus::Bus;
use crate::cluster::MultiChipCluster;
use crate::peripherals::adc::AdcWaveform;
use crate::peripherals::gpio::ExtPinDrive;
use crate::soc::{Ch585Machine, SysBus};

// RISC-V Debug Module (0.13) / WCH-Link DMI register addresses
pub const DMI_DATA0: u8 = 0x04;
pub const DMI_DMCONTROL: u8 = 0x10;
pub const DMI_DMSTATUS: u8 = 0x11;
pub const DMI_HARTINFO: u8 = 0x12;
pub const DMI_ABSTRACTCS: u8 = 0x16;
pub const DMI_COMMAND: u8 = 0x17;

/// RISC-V Debug Spec 0.13 / WCH-Link SWD Debug Module Interface (DMI) model.
#[derive(Debug, Clone)]
pub struct DebugModule {
    pub dmactive: bool,
    pub halted: bool,
    pub resume_ack: bool,
    pub data0: u32,
    pub cmderr: u8,
}

impl Default for DebugModule {
    fn default() -> Self {
        Self::new()
    }
}

impl DebugModule {
    pub fn new() -> Self {
        Self {
            dmactive: true,
            halted: false,
            resume_ack: false,
            data0: 0,
            cmderr: 0,
        }
    }

    pub fn dmi_read(&self, addr: u8) -> u32 {
        match addr {
            DMI_DATA0 => self.data0,
            DMI_DMCONTROL => u32::from(self.dmactive),
            DMI_DMSTATUS => {
                // version = 2 (v0.13), authenticated = 1
                let mut st = (1 << 7) | 2u32;
                if self.halted {
                    st |= (1 << 8) | (1 << 9); // anyhalted | allhalted
                } else {
                    st |= (1 << 10) | (1 << 11); // anyrunning | allrunning
                }
                if self.resume_ack {
                    st |= (1 << 16) | (1 << 17); // anyresumeack | allresumeack
                }
                st
            }
            DMI_HARTINFO => 0x0001_0000,
            DMI_ABSTRACTCS => ((self.cmderr as u32 & 0x07) << 8) | 1,
            _ => 0,
        }
    }

    pub fn dmi_write(&mut self, mach: &mut Ch585Machine, addr: u8, val: u32) {
        match addr {
            DMI_DATA0 => self.data0 = val,
            DMI_DMCONTROL => {
                self.dmactive = (val & 1) != 0;
                if !self.dmactive {
                    self.halted = false;
                    self.resume_ack = false;
                    self.cmderr = 0;
                    return;
                }
                if (val & (1 << 1)) != 0 {
                    // ndmreset
                    mach.hard_reset();
                }
                if (val & (1 << 31)) != 0 {
                    // haltreq
                    self.halted = true;
                    self.resume_ack = false;
                } else if (val & (1 << 30)) != 0 {
                    // resumereq
                    self.halted = false;
                    self.resume_ack = true;
                }
            }
            DMI_ABSTRACTCS => {
                // RW1C cmderr[10:8]
                let clr = ((val >> 8) & 0x07) as u8;
                self.cmderr &= !clr;
            }
            DMI_COMMAND => {
                if !self.halted {
                    self.cmderr = 4; // halt/resume error: hart not halted
                    return;
                }
                let cmdtype = (val >> 24) & 0xFF;
                if cmdtype != 0 {
                    self.cmderr = 2; // unsupported command
                    return;
                }
                let transfer = (val & (1 << 17)) != 0;
                let write = (val & (1 << 16)) != 0;
                let regno = (val & 0xFFFF) as u16;
                if transfer {
                    match regno {
                        0x1000..=0x101F => {
                            let idx = (regno - 0x1000) as usize;
                            if write {
                                if idx != 0 {
                                    mach.cpu.regs[idx] = self.data0;
                                }
                            } else {
                                self.data0 = mach.cpu.regs[idx];
                            }
                        }
                        0x07B1 => {
                            // dpc
                            if write {
                                mach.cpu.pc = self.data0;
                            } else {
                                self.data0 = mach.cpu.pc;
                            }
                        }
                        0x0000..=0x0FFF => {
                            if write {
                                mach.cpu.write_csr(regno, self.data0);
                            } else {
                                self.data0 = mach.cpu.read_csr(regno);
                            }
                        }
                        _ => self.cmderr = 2,
                    }
                }
            }
            _ => {}
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopReason {
    Halted,
    Step,
    Breakpoint(u32),
    WatchWrite(u32),
    WatchRead(u32),
    WatchAccess(u32),
    CycleLimit,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GdbAction {
    Reply(String),
    NoReply,
    Detach,
    Kill,
}

/// GDB Remote Serial Protocol (RSP) debug session for `Ch585Machine`.
#[derive(Debug, Clone)]
pub struct DebugSession {
    pub dm: DebugModule,
    pub breakpoints: BTreeSet<u32>,
    pub write_watchpoints: Vec<(u32, u32)>,
    pub read_watchpoints: Vec<(u32, u32)>,
    pub access_watchpoints: Vec<(u32, u32)>,
    pub last_stop: StopReason,
}

impl Default for DebugSession {
    fn default() -> Self {
        Self::new()
    }
}

impl DebugSession {
    pub fn new() -> Self {
        let mut dm = DebugModule::new();
        dm.halted = true;
        Self {
            dm,
            breakpoints: BTreeSet::new(),
            write_watchpoints: Vec::new(),
            read_watchpoints: Vec::new(),
            access_watchpoints: Vec::new(),
            last_stop: StopReason::Halted,
        }
    }

    fn ranges_overlap(a_start: u32, a_len: u32, b_start: u32, b_len: u32) -> bool {
        let a_end = a_start as u64 + a_len.max(1) as u64;
        let b_end = b_start as u64 + b_len.max(1) as u64;
        (a_start as u64) < b_end && (b_start as u64) < a_end
    }

    fn has_watchpoints(&self) -> bool {
        !self.write_watchpoints.is_empty()
            || !self.read_watchpoints.is_empty()
            || !self.access_watchpoints.is_empty()
    }

    fn check_watchpoints(&self, bus: &crate::soc::SysBus) -> Option<StopReason> {
        if let Some((addr, width)) = bus.last_mem_write {
            for &(w_addr, w_len) in &self.write_watchpoints {
                if Self::ranges_overlap(addr, width as u32, w_addr, w_len) {
                    return Some(StopReason::WatchWrite(w_addr));
                }
            }
            for &(w_addr, w_len) in &self.access_watchpoints {
                if Self::ranges_overlap(addr, width as u32, w_addr, w_len) {
                    return Some(StopReason::WatchAccess(w_addr));
                }
            }
        }
        if let Some((addr, width)) = bus.last_mem_read {
            for &(w_addr, w_len) in &self.read_watchpoints {
                if Self::ranges_overlap(addr, width as u32, w_addr, w_len) {
                    return Some(StopReason::WatchRead(w_addr));
                }
            }
            for &(w_addr, w_len) in &self.access_watchpoints {
                if Self::ranges_overlap(addr, width as u32, w_addr, w_len) {
                    return Some(StopReason::WatchAccess(w_addr));
                }
            }
        }
        None
    }

    pub fn step_one(&mut self, mach: &mut Ch585Machine) -> StopReason {
        self.dm.halted = false;
        let watch = self.has_watchpoints();
        mach.bus.watch_active = watch;
        mach.bus.last_mem_read = None;
        mach.bus.last_mem_write = None;
        mach.step();
        mach.bus.watch_active = false;
        self.dm.halted = true;
        if watch {
            if let Some(reason) = self.check_watchpoints(&mach.bus) {
                self.last_stop = reason;
                return reason;
            }
        }
        self.last_stop = StopReason::Step;
        StopReason::Step
    }

    pub fn continue_run(&mut self, mach: &mut Ch585Machine, max_cycles: u64) -> StopReason {
        self.dm.halted = false;
        let watch = self.has_watchpoints();
        mach.bus.watch_active = watch;
        let mut ran = 0u64;
        while ran < max_cycles {
            if watch {
                mach.bus.last_mem_read = None;
                mach.bus.last_mem_write = None;
            }
            let cyc = mach.step() as u64;
            ran = ran.saturating_add(cyc.max(1));
            if watch {
                if let Some(reason) = self.check_watchpoints(&mach.bus) {
                    mach.bus.watch_active = false;
                    self.dm.halted = true;
                    self.last_stop = reason;
                    return reason;
                }
            }
            let pc = mach.cpu.pc;
            if self.breakpoints.contains(&pc) {
                mach.bus.watch_active = false;
                self.dm.halted = true;
                self.last_stop = StopReason::Breakpoint(pc);
                return self.last_stop;
            }
        }
        mach.bus.watch_active = false;
        self.dm.halted = true;
        self.last_stop = StopReason::CycleLimit;
        StopReason::CycleLimit
    }

    pub fn format_stop_reply(&self, reason: StopReason) -> String {
        match reason {
            StopReason::Halted | StopReason::Step | StopReason::Breakpoint(_) => "T05".to_string(),
            StopReason::WatchWrite(addr) => format!("T05watch:{addr:08x};"),
            StopReason::WatchRead(addr) => format!("T05rwatch:{addr:08x};"),
            StopReason::WatchAccess(addr) => format!("T05awatch:{addr:08x};"),
            StopReason::CycleLimit => "T02".to_string(),
        }
    }

    pub fn handle_packet(&mut self, mach: &mut Ch585Machine, payload: &str) -> GdbAction {
        if payload == "?" {
            return GdbAction::Reply(self.format_stop_reply(self.last_stop));
        }
        if payload == "g" {
            let mut out = String::with_capacity(33 * 8);
            for r in 0..32usize {
                push_le_u32_hex(&mut out, mach.cpu.regs[r]);
            }
            push_le_u32_hex(&mut out, mach.cpu.pc);
            return GdbAction::Reply(out);
        }
        if let Some(hex_regs) = payload.strip_prefix('G') {
            if hex_regs.len() < 33 * 8 {
                return GdbAction::Reply("E01".to_string());
            }
            for r in 0..32usize {
                let Some(val) = parse_le_u32_hex(&hex_regs[r * 8..(r + 1) * 8]) else {
                    return GdbAction::Reply("E01".to_string());
                };
                if r != 0 {
                    mach.cpu.regs[r] = val;
                }
            }
            if let Some(pc) = parse_le_u32_hex(&hex_regs[32 * 8..33 * 8]) {
                mach.cpu.pc = pc;
            }
            return GdbAction::Reply("OK".to_string());
        }
        if let Some(reg_s) = payload.strip_prefix('p') {
            let Ok(regno) = u32::from_str_radix(reg_s, 16) else {
                return GdbAction::Reply("E01".to_string());
            };
            let val = match regno {
                0..=31 => mach.cpu.regs[regno as usize],
                32 => mach.cpu.pc,
                65..=4160 => mach.cpu.read_csr((regno - 65) as u16),
                _ => return GdbAction::Reply("E01".to_string()),
            };
            let mut out = String::with_capacity(8);
            push_le_u32_hex(&mut out, val);
            return GdbAction::Reply(out);
        }
        if let Some(rest) = payload.strip_prefix('P') {
            let Some((reg_s, val_s)) = rest.split_once('=') else {
                return GdbAction::Reply("E01".to_string());
            };
            let Ok(regno) = u32::from_str_radix(reg_s, 16) else {
                return GdbAction::Reply("E01".to_string());
            };
            let Some(val) = parse_le_u32_hex(val_s) else {
                return GdbAction::Reply("E01".to_string());
            };
            match regno {
                0 => {}
                1..=31 => mach.cpu.regs[regno as usize] = val,
                32 => mach.cpu.pc = val,
                65..=4160 => mach.cpu.write_csr((regno - 65) as u16, val),
                _ => return GdbAction::Reply("E01".to_string()),
            }
            return GdbAction::Reply("OK".to_string());
        }
        if let Some(rest) = payload.strip_prefix('m') {
            let Some((addr_s, len_s)) = rest.split_once(',') else {
                return GdbAction::Reply("E01".to_string());
            };
            let (Ok(addr), Ok(len)) = (u32::from_str_radix(addr_s, 16), usize::from_str_radix(len_s, 16)) else {
                return GdbAction::Reply("E01".to_string());
            };
            let mut out = String::with_capacity(len * 2);
            for i in 0..len {
                let b = read_mem_u8(mach, addr.wrapping_add(i as u32));
                out.push(HEX_CHARS[(b >> 4) as usize]);
                out.push(HEX_CHARS[(b & 0x0F) as usize]);
            }
            return GdbAction::Reply(out);
        }
        if let Some(rest) = payload.strip_prefix('M') {
            let Some((meta, hex_bytes)) = rest.split_once(':') else {
                return GdbAction::Reply("E01".to_string());
            };
            let Some((addr_s, len_s)) = meta.split_once(',') else {
                return GdbAction::Reply("E01".to_string());
            };
            let (Ok(addr), Ok(len)) = (u32::from_str_radix(addr_s, 16), usize::from_str_radix(len_s, 16)) else {
                return GdbAction::Reply("E01".to_string());
            };
            if hex_bytes.len() < len * 2 {
                return GdbAction::Reply("E01".to_string());
            }
            for i in 0..len {
                let Ok(b) = u8::from_str_radix(&hex_bytes[i * 2..i * 2 + 2], 16) else {
                    return GdbAction::Reply("E01".to_string());
                };
                write_mem_u8(mach, addr.wrapping_add(i as u32), b);
            }
            return GdbAction::Reply("OK".to_string());
        }
        if let Some(rest) = payload.strip_prefix('X') {
            let Some((meta, bin_data)) = rest.split_once(':') else {
                return GdbAction::Reply("E01".to_string());
            };
            let Some((addr_s, len_s)) = meta.split_once(',') else {
                return GdbAction::Reply("E01".to_string());
            };
            let (Ok(addr), Ok(len)) = (u32::from_str_radix(addr_s, 16), usize::from_str_radix(len_s, 16)) else {
                return GdbAction::Reply("E01".to_string());
            };
            let decoded = unescape_rsp_binary(bin_data.as_bytes());
            if decoded.len() < len {
                return GdbAction::Reply("E01".to_string());
            }
            for (i, &b) in decoded[..len].iter().enumerate() {
                write_mem_u8(mach, addr.wrapping_add(i as u32), b);
            }
            return GdbAction::Reply("OK".to_string());
        }
        if payload == "s" || payload == "vCont;s" || payload.starts_with("vCont;s:") {
            let r = self.step_one(mach);
            return GdbAction::Reply(self.format_stop_reply(r));
        }
        if let Some(addr_s) = payload.strip_prefix('s') {
            if let Ok(addr) = u32::from_str_radix(addr_s, 16) {
                mach.cpu.pc = addr;
            }
            let r = self.step_one(mach);
            return GdbAction::Reply(self.format_stop_reply(r));
        }
        if payload == "c" || payload == "vCont;c" || payload.starts_with("vCont;c:") {
            let r = self.continue_run(mach, 10_000_000);
            return GdbAction::Reply(self.format_stop_reply(r));
        }
        if let Some(addr_s) = payload.strip_prefix('c') {
            if let Ok(addr) = u32::from_str_radix(addr_s, 16) {
                mach.cpu.pc = addr;
            }
            let r = self.continue_run(mach, 10_000_000);
            return GdbAction::Reply(self.format_stop_reply(r));
        }
        if let Some(rest) = payload.strip_prefix('Z') {
            return GdbAction::Reply(self.handle_watch_bp(true, rest));
        }
        if let Some(rest) = payload.strip_prefix('z') {
            return GdbAction::Reply(self.handle_watch_bp(false, rest));
        }
        if payload.starts_with("qSupported") {
            return GdbAction::Reply(
                "PacketSize=4000;qXfer:features:read+;vContSupported+;hwbreak+".to_string(),
            );
        }
        if payload == "vCont?" {
            return GdbAction::Reply("vCont;c;s".to_string());
        }
        if payload == "qAttached" {
            return GdbAction::Reply("1".to_string());
        }
        if payload == "qC" {
            return GdbAction::Reply("QC1".to_string());
        }
        if payload == "qfThreadInfo" {
            return GdbAction::Reply("m1".to_string());
        }
        if payload == "qsThreadInfo" {
            return GdbAction::Reply("l".to_string());
        }
        if payload.starts_with("Hg") || payload.starts_with("Hc") {
            return GdbAction::Reply("OK".to_string());
        }
        if payload == "qTStatus" {
            return GdbAction::Reply("T0".to_string());
        }
        if payload.starts_with("qXfer:features:read:target.xml:") {
            let xml = "l<target version=\"1.0\"><architecture>riscv:rv32</architecture></target>";
            return GdbAction::Reply(xml.to_string());
        }
        if let Some(cmd_hex) = payload.strip_prefix("qRcmd,") {
            let cmd = decode_hex_ascii(cmd_hex);
            let msg = self.handle_monitor_cmd(mach, cmd.trim());
            return GdbAction::Reply(encode_hex_ascii(msg.as_bytes()));
        }
        if payload == "D" {
            return GdbAction::Detach;
        }
        if payload == "k" {
            return GdbAction::Kill;
        }
        GdbAction::Reply(String::new())
    }

    fn handle_monitor_cmd(&mut self, mach: &mut Ch585Machine, cmd: &str) -> String {
        let parts: Vec<&str> = cmd.split_whitespace().collect();
        match parts.as_slice() {
            ["reset"] => {
                mach.hard_reset();
                self.dm.halted = true;
                "reset ok\n".to_string()
            }
            ["info"] => format!(
                "pc=0x{:08x} cycles={} time_ns={} mode={:?}\n",
                mach.cpu.pc, mach.bus.total_cycles, mach.bus.total_time_ns, mach.bus.power_mode
            ),
            ["periph"] => format!(
                "GPIO PA=0x{:04x} PB=0x{:06x}\nI2C en={} busy={}\nUSBHS enum={} host_en={} USBFS enum={}\nLED en={} words={} LCD en={} duty=1/{}\nTKEY en={} raw={} NFC field={} energy={}mV rx={}\n",
                mach.bus.gpio.effective_pa_pin(),
                mach.bus.gpio.effective_pb_pin(),
                (mach.bus.i2c.ctrl1 & 1) != 0,
                (mach.bus.i2c.star2 & 2) != 0,
                mach.bus.usbhs.enumerated,
                mach.bus.usbhs.host_enabled(),
                mach.bus.usbfs.enumerated,
                (mach.bus.led.ctrl_mod & 0x08) != 0,
                mach.bus.led.tx_words.len(),
                mach.bus.lcd.is_enabled(),
                mach.bus.lcd.duty_coms(),
                (mach.bus.adc.tkey_cfg & 1) != 0,
                mach.bus.adc.data,
                mach.bus.nfc.field_on,
                mach.bus.nfc.external_field_mv,
                mach.bus.nfc.rx_log.len(),
            ),
            ["pin", pin_s, lvl_s] => {
                let up = pin_s.to_ascii_uppercase();
                let (port, idx) = if let Some(rest) = up.strip_prefix("PA") {
                    ('A', rest.parse::<u8>().unwrap_or(255))
                } else if let Some(rest) = up.strip_prefix("PB") {
                    ('B', rest.parse::<u8>().unwrap_or(255))
                } else {
                    return format!("bad pin '{pin_s}'\n");
                };
                if (port == 'A' && idx >= 16) || (port == 'B' && idx >= 24) {
                    return format!("pin out of range '{pin_s}'\n");
                }
                let drv = match lvl_s.to_ascii_lowercase().as_str() {
                    "high" | "1" => ExtPinDrive::High,
                    "low" | "0" => ExtPinDrive::Low,
                    "float" | "z" => ExtPinDrive::Floating,
                    _ => return format!("bad drive '{lvl_s}'\n"),
                };
                mach.set_pin_drive(port, idx, drv);
                mach.poll_ext();
                format!("pin P{port}{idx} = {drv:?}\n")
            }
            ["adc", ch_s, mv_s] => {
                let (Ok(ch), Ok(mv)) = (ch_s.parse::<usize>(), mv_s.parse::<i32>()) else {
                    return "usage: monitor adc <0..13> <mv>\n".to_string();
                };
                if ch >= 14 {
                    return "adc channel out of range\n".to_string();
                }
                mach.bus.adc.channels[ch] = AdcWaveform::Dc(mv);
                format!("adc[{ch}] = {mv}mV\n")
            }
            ["tkey", ch_s, pf_s] => {
                let (Ok(ch), Ok(pf)) = (ch_s.parse::<usize>(), pf_s.parse::<f32>()) else {
                    return "usage: monitor tkey <0..13> <pf>\n".to_string();
                };
                if ch >= 14 {
                    return "tkey channel out of range\n".to_string();
                }
                mach.bus.adc.set_touch_pf(ch, pf);
                format!("tkey[{ch}] = {pf:.1}pF\n")
            }
            ["nfc", mv_s] => {
                let Ok(mv) = mv_s.parse::<i32>() else {
                    return "usage: monitor nfc <mv>\n".to_string();
                };
                mach.bus.nfc.external_field_mv = mv;
                mach.bus.adc.nfc_energy_mv = mv;
                format!("nfc_energy = {mv}mV\n")
            }
            _ => format!("unknown monitor command: {cmd}\n"),
        }
    }

    fn handle_watch_bp(&mut self, insert: bool, rest: &str) -> String {
        let mut parts = rest.split(',');
        let (Some(kind_s), Some(addr_s), Some(len_s)) = (parts.next(), parts.next(), parts.next()) else {
            return "E01".to_string();
        };
        let (Ok(kind), Ok(addr), Ok(len)) = (
            kind_s.parse::<u8>(),
            u32::from_str_radix(addr_s, 16),
            u32::from_str_radix(len_s, 16),
        ) else {
            return "E01".to_string();
        };
        match kind {
            0 | 1 => {
                if insert {
                    self.breakpoints.insert(addr);
                } else {
                    self.breakpoints.remove(&addr);
                }
                "OK".to_string()
            }
            2 => {
                update_watch(&mut self.write_watchpoints, insert, (addr, len));
                "OK".to_string()
            }
            3 => {
                update_watch(&mut self.read_watchpoints, insert, (addr, len));
                "OK".to_string()
            }
            4 => {
                update_watch(&mut self.access_watchpoints, insert, (addr, len));
                "OK".to_string()
            }
            _ => String::new(),
        }
    }
}

fn update_watch(list: &mut Vec<(u32, u32)>, insert: bool, entry: (u32, u32)) {
    if insert {
        if !list.contains(&entry) {
            list.push(entry);
        }
    } else {
        list.retain(|&x| x != entry);
    }
}

fn read_mem_u8(mach: &mut Ch585Machine, addr: u32) -> u8 {
    let f = addr as usize;
    if f < SysBus::FLASH_SIZE {
        return mach.bus.flash[f];
    }
    let s = addr.wrapping_sub(0x2000_0000) as usize;
    if s < SysBus::SRAM_SIZE {
        return mach.bus.sram[s];
    }
    mach.bus.read_u8(addr)
}

fn write_mem_u8(mach: &mut Ch585Machine, addr: u32, val: u8) {
    let f = addr as usize;
    if f < SysBus::FLASH_SIZE {
        mach.bus.flash[f] = val;
        mach.bus.flash_version = mach.bus.flash_version.wrapping_add(1);
        return;
    }
    let s = addr.wrapping_sub(0x2000_0000) as usize;
    if s < SysBus::SRAM_SIZE {
        mach.bus.sram[s] = val;
        mach.bus.flash_version = mach.bus.flash_version.wrapping_add(1);
        return;
    }
    mach.bus.write_u8(addr, val);
}

const HEX_CHARS: [char; 16] = [
    '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'a', 'b', 'c', 'd', 'e', 'f',
];

fn push_le_u32_hex(out: &mut String, val: u32) {
    for b in val.to_le_bytes() {
        out.push(HEX_CHARS[(b >> 4) as usize]);
        out.push(HEX_CHARS[(b & 0x0F) as usize]);
    }
}

fn parse_le_u32_hex(s: &str) -> Option<u32> {
    if s.len() < 8 {
        return None;
    }
    let b0 = u8::from_str_radix(&s[0..2], 16).ok()?;
    let b1 = u8::from_str_radix(&s[2..4], 16).ok()?;
    let b2 = u8::from_str_radix(&s[4..6], 16).ok()?;
    let b3 = u8::from_str_radix(&s[6..8], 16).ok()?;
    Some(u32::from_le_bytes([b0, b1, b2, b3]))
}

fn encode_hex_ascii(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(HEX_CHARS[(b >> 4) as usize]);
        out.push(HEX_CHARS[(b & 0x0F) as usize]);
    }
    out
}

fn decode_hex_ascii(s: &str) -> String {
    let mut bytes = Vec::with_capacity(s.len() / 2);
    let bs = s.as_bytes();
    let mut i = 0;
    while i + 1 < bs.len() {
        if let Ok(b) = u8::from_str_radix(&s[i..i + 2], 16) {
            bytes.push(b);
        }
        i += 2;
    }
    String::from_utf8_lossy(&bytes).into_owned()
}

fn unescape_rsp_binary(raw: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(raw.len());
    let mut i = 0;
    while i < raw.len() {
        if raw[i] == b'}' && i + 1 < raw.len() {
            out.push(raw[i + 1] ^ 0x20);
            i += 2;
        } else {
            out.push(raw[i]);
            i += 1;
        }
    }
    out
}

/// Format a payload into a `$<payload>#<xx>` GDB RSP frame.
pub fn format_rsp_packet(payload: &str) -> String {
    let sum: u8 = payload.bytes().fold(0u8, |acc, b| acc.wrapping_add(b));
    format!("${payload}#{:02x}", sum)
}

/// Validate checksum and extract payload from a `$<payload>#<xx>` GDB RSP frame.
pub fn parse_rsp_packet(frame: &str) -> Option<&str> {
    let start = frame.find('$')?;
    let rest = &frame[start + 1..];
    let hash = rest.find('#')?;
    if rest.len() < hash + 3 {
        return None;
    }
    let payload = &rest[..hash];
    let csum = u8::from_str_radix(&rest[hash + 1..hash + 3], 16).ok()?;
    let calc = payload.bytes().fold(0u8, |acc, b| acc.wrapping_add(b));
    if calc == csum {
        Some(payload)
    } else {
        None
    }
}

/// Start a blocking single-client GDB Remote Serial Protocol TCP server on `bind_addr`.
#[cfg(not(target_arch = "wasm32"))]
pub fn serve_gdb_tcp(mach: &mut Ch585Machine, bind_addr: &str) -> std::io::Result<()> {
    let listener = std::net::TcpListener::bind(bind_addr)?;
    serve_gdb_listener(mach, listener)
}

/// Serve one GDB Remote Serial Protocol client from an already-bound `TcpListener`.
#[cfg(not(target_arch = "wasm32"))]
pub fn serve_gdb_listener(
    mach: &mut Ch585Machine,
    listener: std::net::TcpListener,
) -> std::io::Result<()> {
    use std::io::{Read, Write};

    let (mut stream, _) = listener.accept()?;
    let mut session = DebugSession::new();
    let mut buf = Vec::with_capacity(4096);
    let mut tmp = [0u8; 1024];

    loop {
        let n = stream.read(&mut tmp)?;
        if n == 0 {
            break;
        }
        buf.extend_from_slice(&tmp[..n]);

        while !buf.is_empty() {
            if buf[0] == 0x03 {
                // Ctrl-C interrupt
                buf.remove(0);
                session.dm.halted = true;
                session.last_stop = StopReason::Halted;
                let frame = format_rsp_packet("T02");
                stream.write_all(frame.as_bytes())?;
                continue;
            }
            if buf[0] == b'+' || buf[0] == b'-' {
                buf.remove(0);
                continue;
            }
            if let Some(dollar) = buf.iter().position(|&b| b == b'$') {
                if dollar > 0 {
                    buf.drain(..dollar);
                }
                if let Some(hash_rel) = buf[1..].iter().position(|&b| b == b'#') {
                    let hash = 1 + hash_rel;
                    if buf.len() >= hash + 3 {
                        let frame_bytes: Vec<u8> = buf.drain(..hash + 3).collect();
                        let frame_str = String::from_utf8_lossy(&frame_bytes);
                        if let Some(payload) = parse_rsp_packet(&frame_str) {
                            stream.write_all(b"+")?;
                            match session.handle_packet(mach, payload) {
                                GdbAction::Reply(r) => {
                                    let resp = format_rsp_packet(&r);
                                    stream.write_all(resp.as_bytes())?;
                                }
                                GdbAction::NoReply => {}
                                GdbAction::Detach => {
                                    stream.write_all(format_rsp_packet("OK").as_bytes())?;
                                    return Ok(());
                                }
                                GdbAction::Kill => {
                                    return Ok(());
                                }
                            }
                        } else {
                            stream.write_all(b"-")?;
                        }
                        continue;
                    }
                }
                break;
            } else {
                buf.clear();
            }
        }
    }
    Ok(())
}

/// Multi-chip GDB Remote Serial Protocol session mapping each chip `0..N` in a
/// [`MultiChipCluster`] to GDB thread ID `1..=N`.
#[derive(Debug, Clone)]
pub struct ClusterDebugSession {
    pub sessions: Vec<DebugSession>,
    pub selected_g_thread: usize,
    pub selected_c_thread: usize,
}

impl ClusterDebugSession {
    pub fn new(chip_count: usize) -> Self {
        let count = chip_count.max(1);
        Self {
            sessions: (0..count).map(|_| DebugSession::new()).collect(),
            selected_g_thread: 0,
            selected_c_thread: 0,
        }
    }

    fn ensure_len(&mut self, count: usize) {
        while self.sessions.len() < count {
            self.sessions.push(DebugSession::new());
        }
    }

    fn parse_tid(s: &str, count: usize) -> Option<usize> {
        if s == "-1" || s == "0" {
            return Some(0);
        }
        let tid = usize::from_str_radix(s, 16).ok()?;
        if tid >= 1 && tid <= count {
            Some(tid - 1)
        } else {
            None
        }
    }

    pub fn handle_packet(
        &mut self,
        cluster: &mut MultiChipCluster,
        payload: &str,
    ) -> GdbAction {
        let count = cluster.chips.len();
        if count == 0 {
            return GdbAction::Reply("E01".to_string());
        }
        self.ensure_len(count);
        self.selected_g_thread = self.selected_g_thread.min(count - 1);
        self.selected_c_thread = self.selected_c_thread.min(count - 1);

        if payload == "qfThreadInfo" {
            let ids: Vec<String> = (1..=count).map(|id| format!("{id:x}")).collect();
            return GdbAction::Reply(format!("m{}", ids.join(",")));
        }
        if payload == "qsThreadInfo" {
            return GdbAction::Reply("l".to_string());
        }
        if payload == "qC" {
            return GdbAction::Reply(format!("QC{:x}", self.selected_g_thread + 1));
        }
        if let Some(tid_s) = payload.strip_prefix('T') {
            return match Self::parse_tid(tid_s, count) {
                Some(_) => GdbAction::Reply("OK".to_string()),
                None => GdbAction::Reply("E01".to_string()),
            };
        }
        if let Some(tid_s) = payload.strip_prefix("Hg") {
            return match Self::parse_tid(tid_s, count) {
                Some(idx) => {
                    self.selected_g_thread = idx;
                    GdbAction::Reply("OK".to_string())
                }
                None => GdbAction::Reply("E01".to_string()),
            };
        }
        if let Some(tid_s) = payload.strip_prefix("Hc") {
            return match Self::parse_tid(tid_s, count) {
                Some(idx) => {
                    self.selected_c_thread = idx;
                    GdbAction::Reply("OK".to_string())
                }
                None => GdbAction::Reply("E01".to_string()),
            };
        }

        let is_exec = payload == "s"
            || payload == "c"
            || payload.starts_with("vCont;s")
            || payload.starts_with("vCont;c");
        let target = if is_exec {
            self.selected_c_thread
        } else {
            self.selected_g_thread
        };
        let action = self.sessions[target].handle_packet(&mut cluster.chips[target], payload);
        if is_exec {
            cluster.sync_gpio_wires();
            cluster.sync_uart_wires();
            cluster.sync_spi_wires();
            cluster.sync_i2c_buses();
            cluster.sync_nfc_links();
            cluster.sync_usb_links();
        }
        action
    }
}
