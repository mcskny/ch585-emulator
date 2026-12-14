use std::collections::BTreeMap;

use crate::peripherals::gpio::{ExtPinDrive, ExtPull};
use crate::peripherals::i2c::I2cMasterAction;
use crate::peripherals::irq;
use crate::peripherals::usbhs::{UsbHostClusterAction, UsbHostSpeed};
use crate::rf::{RfMedium, RfMediumConfig};
use crate::soc::Ch585Machine;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct GpioPinRef {
    pub chip: usize,
    pub port: char,
    pub idx: u8,
}

impl GpioPinRef {
    pub fn new(chip: usize, port: char, idx: u8) -> Self {
        Self {
            chip,
            port: port.to_ascii_uppercase(),
            idx,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GpioWire {
    pub a: GpioPinRef,
    pub b: GpioPinRef,
    pub pull: ExtPull,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UartWire {
    pub src_chip: usize,
    pub src_uart: usize,
    pub dst_chip: usize,
    pub dst_uart: usize,
    pub tx_cursor: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpiWire {
    pub src_chip: usize,
    pub src_spi: usize,
    pub dst_chip: usize,
    pub dst_spi: usize,
    pub tx_cursor: usize,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct I2cBus {
    pub chips: Vec<usize>,
    pub active_master: Option<usize>,
    pub active_slaves: Vec<usize>,
}

/// Directed 13.56 MHz NFC-A link from a PCD reader chip to a PICC target chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NfcLink {
    pub pcd_chip: usize,
    pub picc_chip: usize,
}

/// Direct USB 2.0 High-Speed Host (`U2H`) to Device (`USB2`) link between two chips.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UsbLink {
    pub host_chip: usize,
    pub device_chip: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum OwnDrive {
    StrongHigh,
    StrongLow,
    WeakPullUp,
    WeakPullDown,
    HighZ,
}

/// Synchronized multi-chip cluster sharing a nanosecond clock, GPIO/UART/SPI/I2C buses, and a 2.4 GHz RF ether.
pub struct MultiChipCluster {
    pub chips: Vec<Ch585Machine>,
    pub names: Vec<String>,
    pub rf_medium: RfMedium,
    pub gpio_wires: Vec<GpioWire>,
    pub uart_wires: Vec<UartWire>,
    pub spi_wires: Vec<SpiWire>,
    pub i2c_buses: Vec<I2cBus>,
    pub nfc_links: Vec<NfcLink>,
    pub usb_links: Vec<UsbLink>,
    pub sim_time_ns: u64,
    pub quantum_us: u64,
}

impl Default for MultiChipCluster {
    fn default() -> Self {
        Self::new()
    }
}

impl MultiChipCluster {
    pub fn new() -> Self {
        Self::with_rf_config(RfMediumConfig::default())
    }

    pub fn with_rf_config(rf_cfg: RfMediumConfig) -> Self {
        Self {
            chips: Vec::new(),
            names: Vec::new(),
            rf_medium: RfMedium::new(rf_cfg),
            gpio_wires: Vec::new(),
            uart_wires: Vec::new(),
            spi_wires: Vec::new(),
            i2c_buses: Vec::new(),
            nfc_links: Vec::new(),
            usb_links: Vec::new(),
            sim_time_ns: 0,
            quantum_us: 50,
        }
    }

    /// Add a chip to the cluster, assigning a distinct MAC suffix if it still holds the factory default.
    pub fn add_chip(&mut self, name: impl Into<String>, mut mach: Ch585Machine) -> usize {
        let idx = self.chips.len();
        let default_mac = [0x58, 0x50, 0x00, 0x12, 0x34, 0x56];
        if idx > 0 && mach.bus.ble.local_mac == default_mac {
            mach.set_mac_address([0x58, 0x50, 0x00, 0x12, 0x34, 0x56u8.wrapping_add(idx as u8)]);
        }
        self.sim_time_ns = self.sim_time_ns.max(mach.bus.total_time_ns);
        self.chips.push(mach);
        self.names.push(name.into());
        idx
    }

    pub fn chip(&self, idx: usize) -> &Ch585Machine {
        &self.chips[idx]
    }

    pub fn chip_mut(&mut self, idx: usize) -> &mut Ch585Machine {
        &mut self.chips[idx]
    }

    pub fn next_rf_event_ns(&self) -> Option<u64> {
        self.rf_medium.next_event_ns(self.sim_time_ns, &self.chips)
    }

    pub fn connect_gpio(&mut self, a: GpioPinRef, b: GpioPinRef) {
        self.connect_gpio_with_pull(a, b, ExtPull::None);
    }

    pub fn connect_gpio_with_pull(&mut self, a: GpioPinRef, b: GpioPinRef, pull: ExtPull) {
        self.gpio_wires.push(GpioWire { a, b, pull });
    }

    pub fn connect_uart(
        &mut self,
        src_chip: usize,
        src_uart: usize,
        dst_chip: usize,
        dst_uart: usize,
    ) {
        self.uart_wires.push(UartWire {
            src_chip,
            src_uart,
            dst_chip,
            dst_uart,
            tx_cursor: 0,
        });
    }

    pub fn connect_uart_duplex(
        &mut self,
        chip_a: usize,
        uart_a: usize,
        chip_b: usize,
        uart_b: usize,
    ) {
        self.connect_uart(chip_a, uart_a, chip_b, uart_b);
        self.connect_uart(chip_b, uart_b, chip_a, uart_a);
    }

    pub fn connect_spi(
        &mut self,
        src_chip: usize,
        src_spi: usize,
        dst_chip: usize,
        dst_spi: usize,
    ) {
        self.spi_wires.push(SpiWire {
            src_chip,
            src_spi,
            dst_chip,
            dst_spi,
            tx_cursor: 0,
        });
    }

    pub fn connect_spi_duplex(
        &mut self,
        chip_a: usize,
        spi_a: usize,
        chip_b: usize,
        spi_b: usize,
    ) {
        self.connect_spi(chip_a, spi_a, chip_b, spi_b);
        self.connect_spi(chip_b, spi_b, chip_a, spi_a);
    }

    pub fn connect_i2c(&mut self, chip_a: usize, chip_b: usize) {
        self.connect_i2c_bus(&[chip_a, chip_b]);
    }

    pub fn connect_i2c_bus(&mut self, chips: &[usize]) {
        let mut unique = Vec::with_capacity(chips.len());
        for &c in chips {
            if c < self.chips.len() && !unique.contains(&c) {
                self.chips[c].bus.i2c.bus_connected = true;
                unique.push(c);
            }
        }
        if unique.len() >= 2 {
            self.i2c_buses.push(I2cBus {
                chips: unique,
                active_master: None,
                active_slaves: Vec::new(),
            });
        }
    }

    pub fn connect_nfc(&mut self, pcd_chip: usize, picc_chip: usize) {
        if pcd_chip < self.chips.len() && picc_chip < self.chips.len() && pcd_chip != picc_chip {
            self.nfc_links.push(NfcLink {
                pcd_chip,
                picc_chip,
            });
        }
    }

    /// Connect `host_chip`'s USB 2.0 HS Host (`U2H`) directly to `device_chip`'s USB 2.0 HS Device controller.
    pub fn connect_usb(&mut self, host_chip: usize, device_chip: usize) {
        if host_chip < self.chips.len() && device_chip < self.chips.len() && host_chip != device_chip
        {
            self.chips[host_chip].bus.usbhs.host_cluster_linked = true;
            self.chips[device_chip].bus.usbhs.host_attached = false;
            self.usb_links.push(UsbLink {
                host_chip,
                device_chip,
            });
        }
    }

    pub fn sync_usb_links(&mut self) {
        for link in &self.usb_links {
            if link.host_chip >= self.chips.len() || link.device_chip >= self.chips.len() {
                continue;
            }
            let host_up = self.chips[link.host_chip].bus.powered
                && self.chips[link.host_chip].bus.usbhs.host_enabled();
            let dev_up = self.chips[link.device_chip].bus.powered
                && self.chips[link.device_chip].bus.usbhs.device_enabled();

            // 1. Sync root port connect / disconnect state
            if host_up {
                let was_conn = (self.chips[link.host_chip].bus.usbhs.u2h_port_st & 0x0001) != 0;
                if dev_up && !was_conn {
                    let h = &mut self.chips[link.host_chip].bus.usbhs;
                    let spd = if (h.u2h_cfg & 0x40) != 0 {
                        UsbHostSpeed::Full as u16
                    } else {
                        UsbHostSpeed::High as u16
                    };
                    h.u2h_port_st = (h.u2h_port_st & !0x0600) | spd | 0x0001;
                    h.u2h_port_chg |= 0x01;
                } else if !dev_up && was_conn {
                    let h = &mut self.chips[link.host_chip].bus.usbhs;
                    h.u2h_port_st &= !(0x0001 | 0x0002);
                    h.u2h_port_chg |= 0x01;
                }
            }

            // 2. Deliver completed port reset to device
            let do_reset = self.chips[link.host_chip].bus.usbhs.pending_host_reset;
            if do_reset {
                self.chips[link.host_chip].bus.usbhs.pending_host_reset = false;
                if dev_up {
                    let d = &mut self.chips[link.device_chip].bus.usbhs;
                    d.dev_ad = 0;
                    d.mis_st = 0x89; // HS_MOD | SIE_FREE | READY
                    d.int_fg |= 0x41; // LINK_RDY | BUS_RST
                }
            }

            // 3. Deliver pending host transaction (SETUP / IN / OUT) directly against device SRAM/EPs
            let action = self.chips[link.host_chip]
                .bus
                .usbhs
                .pending_host_action
                .take();
            if let Some(act) = action {
                let dev_addr_target = self.chips[link.host_chip].bus.usbhs.u2h_dev_ad;
                let host_rx_dma =
                    (self.chips[link.host_chip].bus.usbhs.u2h_rx_dma & 0x1FFFF) as usize;

                let (pid_st, rx_payload): (u8, Option<Vec<u8>>) = if !dev_up
                    || self.chips[link.device_chip].bus.usbhs.dev_ad != dev_addr_target
                {
                    (0x00, None)
                } else {
                    let dev_bus = &mut self.chips[link.device_chip].bus;
                    let d = &mut dev_bus.usbhs;
                    match act {
                        UsbHostClusterAction::Setup(data) => {
                            let dma = (d.ep0_dma & 0x1FFFF) as usize;
                            if data.len() == 8
                                && dma + 8 <= dev_bus.sram.len()
                                && (d.ep_rx_en & 1) != 0
                            {
                                dev_bus.sram[dma..dma + 8].copy_from_slice(&data);
                                d.ep_rx_len[0] = 8;
                                d.ep_rx_ctrl[0] =
                                    (d.ep_rx_ctrl[0] & 0x07) | 0x80 | 0x10 | 0x08;
                                d.int_st = 0x00;
                                (0x02, None) // PID_ACK
                            } else {
                                (0x0A, None) // PID_NAK
                            }
                        }
                        UsbHostClusterAction::In { ep, max_len } => {
                            if ep >= 8 || (d.ep_tx_en & (1 << ep)) == 0 {
                                (0x00, None)
                            } else {
                                let tx_res = d.ep_tx_ctrl[ep] & 0x03;
                                if tx_res == 0x03 {
                                    (0x0E, None) // PID_STALL
                                } else if (d.ep_tx_ctrl[ep] & 0x80) == 0 && tx_res == 0x02 {
                                    let dma = if ep == 0 {
                                        (d.ep0_dma & 0x1FFFF) as usize
                                    } else {
                                        (d.ep_tx_dma[ep] & 0x1FFFF) as usize
                                    };
                                    let len = (d.ep_t_len[ep] as usize).min(max_len);
                                    let bytes = if dma + len <= dev_bus.sram.len() {
                                        dev_bus.sram[dma..dma + len].to_vec()
                                    } else {
                                        Vec::new()
                                    };
                                    d.ep_tx_ctrl[ep] |= 0x80; // DONE
                                    d.int_st = 0x40 | (ep as u8);
                                    (0x02, Some(bytes)) // PID_ACK
                                } else {
                                    (0x0A, None) // PID_NAK
                                }
                            }
                        }
                        UsbHostClusterAction::Out { ep, data } => {
                            if ep >= 8 || (d.ep_rx_en & (1 << ep)) == 0 {
                                (0x00, None)
                            } else {
                                let rx_res = d.ep_rx_ctrl[ep] & 0x03;
                                if rx_res == 0x03 {
                                    (0x0E, None) // PID_STALL
                                } else if (d.ep_rx_ctrl[ep] & 0x80) == 0 && rx_res == 0x02 {
                                    let dma = if ep == 0 {
                                        (d.ep0_dma & 0x1FFFF) as usize
                                    } else {
                                        (d.ep_rx_dma[ep] & 0x1FFFF) as usize
                                    };
                                    let len = data.len();
                                    if dma + len <= dev_bus.sram.len() {
                                        dev_bus.sram[dma..dma + len].copy_from_slice(&data);
                                    }
                                    d.ep_rx_len[ep] = len as u16;
                                    d.ep_rx_ctrl[ep] = (d.ep_rx_ctrl[ep] & 0x07) | 0x80 | 0x10;
                                    d.int_st = ep as u8;
                                    (0x02, None) // PID_ACK
                                } else {
                                    (0x0A, None) // PID_NAK
                                }
                            }
                        }
                    }
                };

                // Complete transfer on host side
                let host_bus = &mut self.chips[link.host_chip].bus;
                if let Some(bytes) = rx_payload {
                    if host_rx_dma + bytes.len() <= host_bus.sram.len() {
                        host_bus.sram[host_rx_dma..host_rx_dma + bytes.len()]
                            .copy_from_slice(&bytes);
                    }
                    host_bus.usbhs.u2h_rx_len = bytes.len() as u16;
                } else {
                    host_bus.usbhs.u2h_rx_len = 0;
                }
                host_bus.usbhs.u2h_int_st = pid_st;
                host_bus.usbhs.u2h_int_flag |= 0x10; // USBHS_UHIF_TRANSFER
            }

            // 4. Sync PFIC IRQs on both chips
            let h_bus = &mut self.chips[link.host_chip].bus;
            h_bus.usbhs.sync_host_irq(&mut h_bus.pfic);
            let d_bus = &mut self.chips[link.device_chip].bus;
            let dev_irq = d_bus.usbhs.device_enabled()
                && ((d_bus.usbhs.int_fg & d_bus.usbhs.int_en) != 0
                    || ((d_bus.usbhs.int_en & 0x10) != 0 && d_bus.usbhs.any_ep_done()));
            d_bus.pfic.sync_level_irq(irq::USB2_DEVICE, dev_irq);
        }
    }

    pub fn sync_nfc_links(&mut self) {
        for link in &self.nfc_links {
            if link.pcd_chip >= self.chips.len() || link.picc_chip >= self.chips.len() {
                continue;
            }
            let pcd_powered = self.chips[link.pcd_chip].bus.powered;
            let picc_powered = self.chips[link.picc_chip].bus.powered;
            let field_on = pcd_powered && self.chips[link.pcd_chip].bus.nfc.field_on;
            let energy_mv = if field_on { 1800 } else { 0 };
            self.chips[link.picc_chip].bus.nfc.external_field_mv = energy_mv;
            self.chips[link.picc_chip].bus.adc.nfc_energy_mv = energy_mv;

            let pending_tx = self.chips[link.pcd_chip].bus.nfc.pending_cluster_tx.take();
            if field_on && picc_powered {
                if let Some(tx) = pending_tx {
                    self.chips[link.pcd_chip].bus.nfc.tx_log.push(tx.clone());
                    self.chips[link.picc_chip].bus.nfc.rx_log.push(tx.clone());
                    let resp = self.chips[link.picc_chip].bus.nfc.local_tag.transceive(&tx);
                    if let Some(r) = &resp {
                        self.chips[link.picc_chip].bus.nfc.tx_log.push(r.clone());
                        self.chips[link.pcd_chip].bus.nfc.last_rx = r.clone();
                        self.chips[link.pcd_chip].bus.nfc.rx_log.push(r.clone());
                    } else {
                        self.chips[link.pcd_chip].bus.nfc.last_rx.clear();
                    }
                    self.chips[link.pcd_chip].bus.nfc.irq_flag = true;
                    self.chips[link.picc_chip].bus.nfc.irq_flag = true;
                }
            }
        }
    }

    fn read_chip_own_drive(mach: &Ch585Machine, pin: GpioPinRef) -> OwnDrive {
        if !mach.bus.powered {
            return OwnDrive::HighZ;
        }
        let g = &mach.bus.gpio;
        match pin.port {
            'A' if (pin.idx as usize) < 16 => {
                let bit = 1u16 << pin.idx;
                if (g.periph_out_pa_mask & bit) != 0 {
                    if (g.periph_out_pa_val & bit) != 0 {
                        OwnDrive::StrongHigh
                    } else {
                        OwnDrive::StrongLow
                    }
                } else if (g.pa_dir & bit) != 0 {
                    if (g.pa_out & bit) != 0 {
                        OwnDrive::StrongHigh
                    } else {
                        OwnDrive::StrongLow
                    }
                } else if (g.pa_pu & bit) != 0 {
                    OwnDrive::WeakPullUp
                } else if (g.pa_pd_drv & bit) != 0 {
                    OwnDrive::WeakPullDown
                } else {
                    OwnDrive::HighZ
                }
            }
            'B' if (pin.idx as usize) < 24 => {
                let bit = 1u32 << pin.idx;
                if (g.periph_out_pb_mask & bit) != 0 {
                    if (g.periph_out_pb_val & bit) != 0 {
                        OwnDrive::StrongHigh
                    } else {
                        OwnDrive::StrongLow
                    }
                } else if (g.pb_dir & bit) != 0 {
                    if (g.pb_out & bit) != 0 {
                        OwnDrive::StrongHigh
                    } else {
                        OwnDrive::StrongLow
                    }
                } else if (g.pb_pu & bit) != 0 {
                    OwnDrive::WeakPullUp
                } else if (g.pb_pd_drv & bit) != 0 {
                    OwnDrive::WeakPullDown
                } else {
                    OwnDrive::HighZ
                }
            }
            _ => OwnDrive::HighZ,
        }
    }

    /// Propagate inter-chip GPIO wires without feedback latching.
    pub fn sync_gpio_wires(&mut self) {
        if self.gpio_wires.is_empty() {
            return;
        }
        let mut net_inputs: BTreeMap<GpioPinRef, (bool, bool, ExtPull)> = BTreeMap::new();
        let mut accumulate = |dst: GpioPinRef, peer_drv: OwnDrive, wire_pull: ExtPull| {
            let entry = net_inputs.entry(dst).or_insert((false, false, ExtPull::None));
            match peer_drv {
                OwnDrive::StrongHigh => entry.0 = true,
                OwnDrive::StrongLow => entry.1 = true,
                OwnDrive::WeakPullUp => {
                    if entry.2 == ExtPull::None {
                        entry.2 = ExtPull::PullUp;
                    }
                }
                OwnDrive::WeakPullDown => {
                    if entry.2 == ExtPull::None {
                        entry.2 = ExtPull::PullDown;
                    }
                }
                OwnDrive::HighZ => {}
            }
            if wire_pull != ExtPull::None && entry.2 == ExtPull::None {
                entry.2 = wire_pull;
            }
        };

        for wire in &self.gpio_wires {
            if wire.a.chip >= self.chips.len() || wire.b.chip >= self.chips.len() {
                continue;
            }
            let drv_a = Self::read_chip_own_drive(&self.chips[wire.a.chip], wire.a);
            let drv_b = Self::read_chip_own_drive(&self.chips[wire.b.chip], wire.b);
            accumulate(wire.b, drv_a, wire.pull);
            accumulate(wire.a, drv_b, wire.pull);
        }

        for (pin, (seen_high, seen_low, pull)) in net_inputs {
            let mach = &mut self.chips[pin.chip];
            let drive = if seen_low && !seen_high {
                ExtPinDrive::Low
            } else if seen_high && !seen_low {
                ExtPinDrive::High
            } else if seen_low && seen_high {
                // Wired fight on external bus resolves low (dominant)
                ExtPinDrive::Low
            } else {
                ExtPinDrive::Floating
            };
            let prev_v = mach.bus.gpio.version;
            mach.set_pin_drive(pin.port, pin.idx, drive);
            mach.set_pin_pull(pin.port, pin.idx, pull);
            if mach.bus.gpio.version != prev_v {
                mach.bus.sync_after_ext();
            }
        }
    }

    /// Propagate bytes from each wired TX UART `tx_log` into the peer RX FIFO (with FIFO backpressure).
    pub fn sync_uart_wires(&mut self) {
        if self.uart_wires.is_empty() {
            return;
        }
        for wire in &mut self.uart_wires {
            if wire.src_chip >= self.chips.len()
                || wire.dst_chip >= self.chips.len()
                || wire.src_chip == wire.dst_chip
                || wire.src_uart >= 4
                || wire.dst_uart >= 4
            {
                continue;
            }
            if !self.chips[wire.src_chip].bus.powered {
                wire.tx_cursor = 0;
                continue;
            }
            let tx_len = self.chips[wire.src_chip].bus.uarts[wire.src_uart].tx_log.len();
            if tx_len < wire.tx_cursor {
                wire.tx_cursor = tx_len;
            }
            if wire.tx_cursor >= tx_len || !self.chips[wire.dst_chip].bus.powered {
                continue;
            }
            let rx_free = 8usize.saturating_sub(
                self.chips[wire.dst_chip].bus.uarts[wire.dst_uart]
                    .rx_fifo
                    .len(),
            );
            if rx_free == 0 {
                continue;
            }
            let take = (tx_len - wire.tx_cursor).min(rx_free);
            let bytes = self.chips[wire.src_chip].bus.uarts[wire.src_uart].tx_log
                [wire.tx_cursor..wire.tx_cursor + take]
                .to_vec();
            wire.tx_cursor += take;
            let dst = &mut self.chips[wire.dst_chip];
            dst.bus.uarts[wire.dst_uart].inject_rx(&bytes);
        }
    }

    /// Propagate SPI bytes from each wired `tx_log` into the peer `rx_feed`.
    pub fn sync_spi_wires(&mut self) {
        if self.spi_wires.is_empty() {
            return;
        }
        for wire in &mut self.spi_wires {
            if wire.src_chip >= self.chips.len()
                || wire.dst_chip >= self.chips.len()
                || wire.src_chip == wire.dst_chip
                || wire.src_spi >= 2
                || wire.dst_spi >= 2
            {
                continue;
            }
            if !self.chips[wire.src_chip].bus.powered {
                wire.tx_cursor = 0;
                continue;
            }
            let tx_len = self.chips[wire.src_chip].bus.spis[wire.src_spi].tx_log.len();
            if tx_len < wire.tx_cursor {
                wire.tx_cursor = tx_len;
            }
            if wire.tx_cursor >= tx_len || !self.chips[wire.dst_chip].bus.powered {
                continue;
            }
            let take = tx_len - wire.tx_cursor;
            let bytes = self.chips[wire.src_chip].bus.spis[wire.src_spi].tx_log
                [wire.tx_cursor..wire.tx_cursor + take]
                .to_vec();
            wire.tx_cursor += take;
            if self.chips[wire.dst_chip].bus.spis[wire.dst_spi].is_slave() {
                let mut miso = Vec::with_capacity(bytes.len());
                for b in bytes {
                    miso.push(
                        self.chips[wire.dst_chip].bus.spis[wire.dst_spi].slave_transfer_byte(b),
                    );
                }
                self.chips[wire.src_chip].bus.spis[wire.src_spi]
                    .rx_feed
                    .extend(miso);
            } else {
                self.chips[wire.dst_chip].bus.spis[wire.dst_spi]
                    .rx_feed
                    .extend(bytes);
            }
        }
    }

    /// Propagate I2C master/slave transactions across shared chip-to-chip `I2cBus` segments.
    pub fn sync_i2c_buses(&mut self) {
        if self.i2c_buses.is_empty() {
            return;
        }
        for bus in &mut self.i2c_buses {
            if bus.active_master.is_none() {
                bus.active_master = bus.chips.iter().copied().find(|&c| {
                    c < self.chips.len()
                        && self.chips[c].bus.powered
                        && self.chips[c].bus.i2c.pending_master_action.is_some()
                });
            }
            let Some(m) = bus.active_master else {
                continue;
            };
            if m >= self.chips.len() || !self.chips[m].bus.powered {
                bus.active_slaves.clear();
                bus.active_master = None;
                continue;
            }
            let Some(action) = self.chips[m].bus.i2c.pending_master_action else {
                continue;
            };
            match action {
                I2cMasterAction::Address {
                    addr,
                    is_10bit,
                    read,
                } => {
                    for s in bus.active_slaves.drain(..) {
                        if s < self.chips.len() && self.chips[s].bus.powered {
                            self.chips[s].bus.i2c.slave_on_stop();
                        }
                    }
                    for &c in &bus.chips {
                        if c != m && c < self.chips.len() && self.chips[c].bus.powered {
                            if self.chips[c].bus.i2c.slave_try_address(addr, is_10bit, read) {
                                bus.active_slaves.push(c);
                            }
                        }
                    }
                    let acked = !bus.active_slaves.is_empty();
                    self.chips[m].bus.i2c.complete_master_address(acked, read);
                    if !acked {
                        bus.active_master = None;
                    }
                }
                I2cMasterAction::WriteByte(byte) => {
                    if bus.active_slaves.is_empty() {
                        self.chips[m].bus.i2c.complete_master_write(false);
                        bus.active_master = None;
                    } else if bus.active_slaves.len() == 1 {
                        let s = bus.active_slaves[0];
                        match self.chips[s].bus.i2c.slave_try_write(byte) {
                            Ok(ack) => self.chips[m].bus.i2c.complete_master_write(ack),
                            Err(()) => {} // Slave clock-stretching until RXNE/ADDR cleared
                        }
                    } else {
                        let mut any_stretched = false;
                        for &s in &bus.active_slaves {
                            let i2c = &self.chips[s].bus.i2c;
                            if (i2c.ctrl1 & crate::peripherals::i2c::RB_I2C_NOSTRETCH) == 0
                                && ((i2c.star1 & crate::peripherals::i2c::RB_I2C_RXNE) != 0
                                    || (i2c.star1 & crate::peripherals::i2c::RB_I2C_ADDR) != 0)
                            {
                                any_stretched = true;
                                break;
                            }
                        }
                        if !any_stretched {
                            let mut any_ack = false;
                            for &s in &bus.active_slaves {
                                if let Ok(true) = self.chips[s].bus.i2c.slave_try_write(byte) {
                                    any_ack = true;
                                }
                            }
                            self.chips[m].bus.i2c.complete_master_write(any_ack);
                        }
                    }
                }
                I2cMasterAction::ReadByte { ack } => {
                    if let Some(&s) = bus.active_slaves.first() {
                        match self.chips[s].bus.i2c.slave_try_read() {
                            Ok(byte) => {
                                if !ack {
                                    self.chips[s].bus.i2c.slave_on_nack();
                                }
                                self.chips[m].bus.i2c.complete_master_read(byte);
                            }
                            Err(()) => {} // Slave clock-stretching until DATAR TX loaded
                        }
                    } else {
                        self.chips[m].bus.i2c.complete_master_read(0xFF);
                    }
                }
                I2cMasterAction::Stop => {
                    for s in bus.active_slaves.drain(..) {
                        if s < self.chips.len() && self.chips[s].bus.powered {
                            self.chips[s].bus.i2c.slave_on_stop();
                        }
                    }
                    self.chips[m].bus.i2c.clear_pending_master_action();
                    bus.active_master = None;
                }
            }
        }
    }

    /// Advance all chips synchronously for `total_us` microseconds on a shared quantum timeline.
    pub fn run_us(&mut self, total_us: u64) {
        if total_us == 0 || self.chips.is_empty() {
            return;
        }
        let end_ns = self.sim_time_ns.saturating_add(total_us.saturating_mul(1_000));
        let quantum_ns = self.quantum_us.max(1).saturating_mul(1_000);

        while self.sim_time_ns < end_ns {
            let next_ns = self.sim_time_ns.saturating_add(quantum_ns).min(end_ns);
            for chip in &mut self.chips {
                if chip.bus.total_time_ns < next_ns {
                    let delta_us = (next_ns - chip.bus.total_time_ns).div_ceil(1_000);
                    chip.run_us(delta_us);
                }
            }
            self.sim_time_ns = next_ns;
            self.sync_gpio_wires();
            self.sync_uart_wires();
            self.sync_spi_wires();
            self.sync_i2c_buses();
            self.sync_nfc_links();
            self.sync_usb_links();
            self.rf_medium.step(self.sim_time_ns, &mut self.chips);
            for chip in &mut self.chips {
                if chip.dispatch_pending_ble_callback() {
                    // Enter immediately so the next quantum starts executing inside the callback
                }
            }
        }
    }

    /// Advance all chips in parallel across host CPU threads per quantum, with deterministic bus sync barriers.
    pub fn run_us_parallel(&mut self, total_us: u64) {
        #[cfg(target_arch = "wasm32")]
        {
            self.run_us(total_us);
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            if total_us == 0 || self.chips.is_empty() {
                return;
            }
            if self.chips.len() == 1 {
                self.run_us(total_us);
                return;
            }
            let end_ns = self.sim_time_ns.saturating_add(total_us.saturating_mul(1_000));
            let quantum_ns = self.quantum_us.max(1).saturating_mul(1_000);
            let n_threads = std::thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(4)
                .min(self.chips.len())
                .max(1);
            let chunk_sz = self.chips.len().div_ceil(n_threads);

            while self.sim_time_ns < end_ns {
                let next_ns = self.sim_time_ns.saturating_add(quantum_ns).min(end_ns);
                std::thread::scope(|scope| {
                    for chunk in self.chips.chunks_mut(chunk_sz) {
                        scope.spawn(move || {
                            for chip in chunk {
                                if chip.bus.total_time_ns < next_ns {
                                    let delta_us = (next_ns - chip.bus.total_time_ns).div_ceil(1_000);
                                    chip.run_us(delta_us);
                                }
                            }
                        });
                    }
                });
                self.sim_time_ns = next_ns;
                self.sync_gpio_wires();
                self.sync_uart_wires();
                self.sync_spi_wires();
                self.sync_i2c_buses();
                self.sync_nfc_links();
                self.sync_usb_links();
                self.rf_medium.step(self.sim_time_ns, &mut self.chips);
                for chip in &mut self.chips {
                    let _ = chip.dispatch_pending_ble_callback();
                }
            }
        }
    }
}
