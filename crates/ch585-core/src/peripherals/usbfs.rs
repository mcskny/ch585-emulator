use std::collections::VecDeque;

use crate::peripherals::irq;
use crate::peripherals::usbhs::UsbPacketLog;
use crate::pfic::Pfic;

// R8_USB_CTRL (`0x00`) bits
pub const RB_UC_HOST_MODE: u8 = 0x80;
pub const RB_UC_LOW_SPEED: u8 = 0x40;
pub const RB_UC_DEV_PU_EN: u8 = 0x20;
pub const MASK_UC_SYS_CTRL: u8 = 0x30;
pub const RB_UC_INT_BUSY: u8 = 0x08;
pub const RB_UC_RESET_SIE: u8 = 0x04;
pub const RB_UC_CLR_ALL: u8 = 0x02;
pub const RB_UC_DMA_EN: u8 = 0x01;

// R8_UDEV_CTRL (`0x01`) bits
pub const RB_UD_PD_DIS: u8 = 0x80;
pub const RB_UD_DP_PIN: u8 = 0x20;
pub const RB_UD_DM_PIN: u8 = 0x10;
pub const RB_UD_LOW_SPEED: u8 = 0x04;
pub const RB_UD_PORT_EN: u8 = 0x01;

// R8_USB_INT_EN (`0x02`) & R8_USB_INT_FG (`0x06`) bits
pub const RB_U_IS_NAK: u8 = 0x80;
pub const RB_U_TOG_OK: u8 = 0x40;
pub const RB_U_SIE_FREE: u8 = 0x20;
pub const RB_UIF_FIFO_OV: u8 = 0x10;
pub const RB_UIF_HST_SOF: u8 = 0x08;
pub const RB_UIF_SUSPEND: u8 = 0x04;
pub const RB_UIF_TRANSFER: u8 = 0x02;
pub const RB_UIF_BUS_RST: u8 = 0x01;
const INT_FG_RW1C_MASK: u8 = 0x1F;

// R8_USB_MIS_ST (`0x05`) bits
pub const RB_UMS_SIE_FREE: u8 = 0x20;
pub const RB_UMS_R_FIFO_RDY: u8 = 0x10;
pub const RB_UMS_BUS_RESET: u8 = 0x08;
pub const RB_UMS_SUSPEND: u8 = 0x04;
pub const RB_UMS_DEV_ATTACH: u8 = 0x01;

// R8_USB_INT_ST (`0x07`) bits
pub const RB_UIS_SETUP_ACT: u8 = 0x80;
pub const RB_UIS_TOG_OK: u8 = 0x40;
pub const UIS_TOKEN_OUT: u8 = 0x00;
pub const UIS_TOKEN_IN: u8 = 0x20;
pub const UIS_TOKEN_FREE: u8 = 0x30;

// Endpoint control bits (`R8_UEPn_CTRL`)
pub const RB_UEP_R_TOG: u8 = 0x80;
pub const RB_UEP_T_TOG: u8 = 0x40;
pub const RB_UEP_AUTO_TOG: u8 = 0x10;
pub const MASK_UEP_R_RES: u8 = 0x0C;
pub const UEP_R_RES_ACK: u8 = 0x00;
pub const UEP_R_RES_TOUT: u8 = 0x04;
pub const UEP_R_RES_NAK: u8 = 0x08;
pub const UEP_R_RES_STALL: u8 = 0x0C;
pub const MASK_UEP_T_RES: u8 = 0x03;
pub const UEP_T_RES_ACK: u8 = 0x00;
pub const UEP_T_RES_TOUT: u8 = 0x01;
pub const UEP_T_RES_NAK: u8 = 0x02;
pub const UEP_T_RES_STALL: u8 = 0x03;

const FS_SOF_CYCLES: u32 = 62_400; // 1 ms @ 62.4 MHz

#[derive(Debug, Clone)]
enum FsControlReqStep {
    SendSetup,
    DataIn,
    DataOut,
    StatusIn,
    StatusOut,
    WaitAddrSet,
}

#[derive(Debug, Clone)]
struct FsControlRequest {
    setup: [u8; 8],
    data_out: Vec<u8>,
    data_in: Vec<u8>,
    out_offset: usize,
    expected_in: usize,
    tag: FsControlTag,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FsControlTag {
    GetDeviceDesc,
    SetAddress(u8),
    GetConfigHeader,
    GetConfigFull,
    GetString(u8),
    GetHidReportDesc(u16),
    SetIdle(u16),
    SetConfig(u8),
    CustomOut,
}

/// Hardware USB Full-Speed controller (`USB1`, `0x4000_8000..=0x4000_8073`, IRQ 22).
#[derive(Debug, Clone)]
pub struct UsbFs {
    // Core registers (`0x4000_8000..=0x4000_8073`)
    pub ctrl: u8,         // 0x00 R8_USB_CTRL
    pub udev_ctrl: u8,    // 0x01 R8_UDEV_CTRL / R8_UHOST_CTRL
    pub int_en: u8,       // 0x02 R8_USB_INT_EN
    pub dev_ad: u8,       // 0x03 R8_USB_DEV_AD
    pub mis_st: u8,       // 0x05 R8_USB_MIS_ST
    pub int_fg: u8,       // 0x06 R8_USB_INT_FG (bits 0..=4 RW1C)
    pub int_st: u8,       // 0x07 R8_USB_INT_ST
    pub rx_len: u8,       // 0x08 R8_USB_RX_LEN
    pub uep4_1_mod: u8,   // 0x0C R8_UEP4_1_MOD
    pub uep2_3_mod: u8,   // 0x0D R8_UEP2_3_MOD
    pub uep567_mod: u8,   // 0x0E R8_UEP567_MOD
    pub ep_dma: [u32; 8], // 0x10..0x1C (EP0..3), 0x54..0x5C (EP5..7); EP4 shares ep_dma[0]
    pub ep_t_len: [u8; 8],
    pub ep_ctrl: [u8; 8],
    pub epx_mode: u32,    // 0x70 R32_EPX_MODE

    // Virtual USB Full-Speed Host session
    pub host_attached: bool,
    pub enumerated: bool,
    pub suspended: bool,
    pub remote_wakeup_count: u32,
    pub bus_reset_sent: bool,
    attach_delay: u32,
    ctrl_cooldown: u32,
    req_queue: VecDeque<FsControlRequest>,
    active_req: Option<(FsControlRequest, FsControlReqStep)>,

    // Parsed descriptors & packet logs
    pub device_desc: Vec<u8>,
    pub config_desc: Vec<u8>,
    pub string_descs: Vec<(u8, Vec<u8>)>,
    pub hid_report_descs: Vec<(u16, Vec<u8>)>,
    pub in_packets: Vec<UsbPacketLog>,
    pub out_queues: [VecDeque<Vec<u8>>; 8],
    sof_acc: u32,
    iso_due_tx: u8,
    iso_due_rx: u8,
    pub frame_no: u16,
    pub dma_active_step: bool,
    pub last_xfer_ep: u8,
    last_irq_asserted: bool,
    irq_dirty: bool,
}

impl Default for UsbFs {
    fn default() -> Self {
        Self::new()
    }
}

impl UsbFs {
    pub fn new() -> Self {
        Self {
            ctrl: 0,
            udev_ctrl: 0,
            int_en: 0,
            dev_ad: 0,
            mis_st: RB_UMS_SIE_FREE,
            int_fg: RB_U_TOG_OK | RB_U_SIE_FREE,
            int_st: UIS_TOKEN_FREE,
            rx_len: 0,
            uep4_1_mod: 0,
            uep2_3_mod: 0,
            uep567_mod: 0,
            ep_dma: [0; 8],
            ep_t_len: [0; 8],
            ep_ctrl: [UEP_R_RES_NAK | UEP_T_RES_NAK; 8],
            epx_mode: 0,
            host_attached: true,
            enumerated: false,
            suspended: false,
            remote_wakeup_count: 0,
            bus_reset_sent: false,
            attach_delay: 2000,
            ctrl_cooldown: 0,
            req_queue: VecDeque::new(),
            active_req: None,
            device_desc: Vec::new(),
            config_desc: Vec::new(),
            string_descs: Vec::new(),
            hid_report_descs: Vec::new(),
            in_packets: Vec::new(),
            out_queues: std::array::from_fn(|_| VecDeque::new()),
            sof_acc: 0,
            iso_due_tx: 0,
            iso_due_rx: 0,
            frame_no: 0,
            dma_active_step: false,
            last_xfer_ep: 0,
            last_irq_asserted: false,
            irq_dirty: true,
        }
    }

    pub fn reset(&mut self) {
        let attached = self.host_attached;
        *self = Self::new();
        self.host_attached = attached;
    }

    fn reset_host_session(&mut self) {
        self.enumerated = false;
        self.suspended = false;
        self.bus_reset_sent = false;
        self.attach_delay = 2000;
        self.ctrl_cooldown = 0;
        self.iso_due_tx = 0;
        self.iso_due_rx = 0;
        self.req_queue.clear();
        self.active_req = None;
        self.device_desc.clear();
        self.config_desc.clear();
        self.string_descs.clear();
        self.hid_report_descs.clear();
        self.mis_st &= !(RB_UMS_DEV_ATTACH | RB_UMS_BUS_RESET | RB_UMS_SUSPEND);
        self.irq_dirty = true;
    }

    pub fn detach(&mut self) {
        self.host_attached = false;
        self.reset_host_session();
    }

    pub fn attach(&mut self) {
        self.host_attached = true;
        if !self.enumerated && !self.bus_reset_sent {
            self.attach_delay = 500;
        }
        self.irq_dirty = true;
    }

    pub fn suspend(&mut self) {
        if self.enumerated && !self.suspended {
            self.suspended = true;
            self.mis_st |= RB_UMS_SUSPEND;
            self.int_fg |= RB_UIF_SUSPEND;
            self.irq_dirty = true;
        }
    }

    pub fn resume(&mut self) {
        if self.suspended {
            self.suspended = false;
            self.mis_st &= !RB_UMS_SUSPEND;
            self.int_fg |= RB_UIF_SUSPEND;
            self.irq_dirty = true;
        }
    }

    pub fn trigger_enumerate(&mut self) {
        self.host_attached = true;
        self.reset_host_session();
        self.attach_delay = 100;
    }

    pub fn queue_out_packet(&mut self, ep: u8, data: Vec<u8>) {
        if (1..8).contains(&ep) {
            self.out_queues[ep as usize].push_back(data);
        }
    }

    pub fn queue_ep0_set_report(&mut self, report_type: u8, report_id: u8, iface: u16, data: Vec<u8>) {
        let len = data.len() as u16;
        let wval = ((report_type as u16) << 8) | (report_id as u16);
        let setup = [
            0x21,
            0x09,
            wval as u8,
            (wval >> 8) as u8,
            iface as u8,
            (iface >> 8) as u8,
            len as u8,
            (len >> 8) as u8,
        ];
        self.req_queue.push_back(FsControlRequest {
            setup,
            data_out: data,
            data_in: Vec::new(),
            out_offset: 0,
            expected_in: 0,
            tag: FsControlTag::CustomOut,
        });
    }

    #[inline]
    pub fn host_mode(&self) -> bool {
        (self.ctrl & RB_UC_HOST_MODE) != 0
    }

    #[inline]
    pub fn device_enabled(&self) -> bool {
        (self.ctrl & RB_UC_HOST_MODE) == 0
            && (self.ctrl & MASK_UC_SYS_CTRL) != 0
            && (self.ctrl & RB_UC_RESET_SIE) == 0
            && (self.ctrl & RB_UC_DMA_EN) != 0
            && (self.udev_ctrl & RB_UD_PORT_EN) != 0
    }

    #[inline]
    fn ep_rx_enabled(&self, ep: usize) -> bool {
        match ep {
            0 => true,
            1 => (self.uep4_1_mod & 0x80) != 0,
            2 => (self.uep2_3_mod & 0x08) != 0,
            3 => (self.uep2_3_mod & 0x80) != 0,
            4 => (self.uep4_1_mod & 0x08) != 0,
            5 => (self.uep567_mod & 0x02) != 0,
            6 => (self.uep567_mod & 0x08) != 0,
            7 => (self.uep567_mod & 0x20) != 0,
            _ => false,
        }
    }

    #[inline]
    fn ep_tx_enabled(&self, ep: usize) -> bool {
        match ep {
            0 => true,
            1 => (self.uep4_1_mod & 0x40) != 0,
            2 => (self.uep2_3_mod & 0x04) != 0,
            3 => (self.uep2_3_mod & 0x40) != 0,
            4 => (self.uep4_1_mod & 0x04) != 0,
            5 => (self.uep567_mod & 0x01) != 0,
            6 => (self.uep567_mod & 0x04) != 0,
            7 => (self.uep567_mod & 0x10) != 0,
            _ => false,
        }
    }

    #[inline]
    fn ep_buf_mod(&self, ep: usize) -> bool {
        match ep {
            1 => (self.uep4_1_mod & 0x10) != 0,
            2 => (self.uep2_3_mod & 0x01) != 0,
            3 => (self.uep2_3_mod & 0x10) != 0,
            _ => false,
        }
    }

    #[inline]
    fn ep_rx_dma_addr(&self, ep: usize) -> usize {
        if ep == 4 {
            let base = (self.ep_dma[0] & 0x1FFFF) as usize;
            return base + 64;
        }
        let base = (self.ep_dma[ep] & 0x1FFFF) as usize;
        let tog = usize::from((self.ep_ctrl[ep] & RB_UEP_R_TOG) != 0);
        if self.ep_buf_mod(ep) {
            base + 64 * tog
        } else {
            base
        }
    }

    #[inline]
    fn ep_tx_dma_addr(&self, ep: usize) -> usize {
        if ep == 0 {
            return (self.ep_dma[0] & 0x1FFFF) as usize;
        }
        if ep == 4 {
            let base = (self.ep_dma[0] & 0x1FFFF) as usize;
            let off = if self.ep_rx_enabled(4) { 128 } else { 64 };
            return base + off;
        }
        let base = (self.ep_dma[ep] & 0x1FFFF) as usize;
        let rx_en = self.ep_rx_enabled(ep);
        let buf_mod = self.ep_buf_mod(ep);
        let tog = usize::from((self.ep_ctrl[ep] & RB_UEP_T_TOG) != 0);
        match (rx_en, buf_mod) {
            (false, false) => base,
            (false, true) => base + 64 * tog,
            (true, false) => base + 64,
            (true, true) => base + 128 + 64 * tog,
        }
    }

    #[inline]
    fn transfer_blocked(&self) -> bool {
        (self.int_fg & RB_UIF_BUS_RST) != 0 || (self.int_fg & RB_UIF_TRANSFER) != 0
    }

    fn has_ready_transfer(&self) -> bool {
        const SRAM_LEN: usize = 128 * 1024;
        if self.active_req.is_none() {
            if !self.req_queue.is_empty() {
                let dma = (self.ep_dma[0] & 0x1FFFF) as usize;
                return dma + 8 <= SRAM_LEN;
            }
        } else if let Some((_, ref step)) = self.active_req {
            return match step {
                FsControlReqStep::SendSetup => {
                    let dma = (self.ep_dma[0] & 0x1FFFF) as usize;
                    dma + 8 <= SRAM_LEN
                }
                FsControlReqStep::DataIn | FsControlReqStep::StatusIn => {
                    matches!(self.ep_ctrl[0] & MASK_UEP_T_RES, UEP_T_RES_ACK | UEP_T_RES_STALL)
                }
                FsControlReqStep::DataOut | FsControlReqStep::StatusOut => {
                    matches!(self.ep_ctrl[0] & MASK_UEP_R_RES, UEP_R_RES_ACK | UEP_R_RES_STALL)
                }
                FsControlReqStep::WaitAddrSet => self.dev_ad != 0,
            };
        }

        if self.enumerated {
            for ep in 1..8usize {
                let t_res = self.ep_ctrl[ep] & MASK_UEP_T_RES;
                let t_iso = t_res == UEP_T_RES_TOUT && (self.iso_due_tx & (1 << ep)) != 0;
                if self.ep_tx_enabled(ep) && (t_res == UEP_T_RES_ACK || t_iso) {
                    return true;
                }
                let r_res = self.ep_ctrl[ep] & MASK_UEP_R_RES;
                let r_iso = r_res == UEP_R_RES_TOUT && (self.iso_due_rx & (1 << ep)) != 0;
                if self.ep_rx_enabled(ep)
                    && (r_res == UEP_R_RES_ACK || r_iso)
                    && !self.out_queues[ep].is_empty()
                {
                    return true;
                }
            }
        }
        false
    }

    fn has_armed_iso(&self) -> bool {
        if !self.enumerated {
            return false;
        }
        for ep in 1..8usize {
            let t_armed = self.ep_tx_enabled(ep)
                && (self.ep_ctrl[ep] & MASK_UEP_T_RES) == UEP_T_RES_TOUT;
            let r_armed = self.ep_rx_enabled(ep)
                && (self.ep_ctrl[ep] & MASK_UEP_R_RES) == UEP_R_RES_TOUT
                && !self.out_queues[ep].is_empty();
            if t_armed || r_armed {
                return true;
            }
        }
        false
    }

    pub fn next_event_cycles(&self, irq_deliverable: bool) -> Option<u32> {
        if self.host_mode() {
            if (self.ep_ctrl[1] & 0x40) != 0 && irq_deliverable && (self.int_en & RB_UIF_HST_SOF) != 0
                && (self.int_fg & RB_UIF_HST_SOF) == 0
            {
                return Some(FS_SOF_CYCLES.saturating_sub(self.sof_acc).max(1));
            }
            return None;
        }
        if !self.device_enabled() || !self.host_attached {
            return if self.bus_reset_sent
                || self.enumerated
                || self.suspended
                || self.active_req.is_some()
                || !self.req_queue.is_empty()
            {
                Some(1)
            } else {
                None
            };
        }
        if self.suspended {
            return None;
        }
        let mut best: Option<u32> = None;
        if !self.bus_reset_sent {
            best = Some(self.attach_delay.max(1));
        } else {
            if !self.transfer_blocked() && self.has_ready_transfer() {
                best = Some(self.ctrl_cooldown.max(1));
            }
            if !self.transfer_blocked() && self.has_armed_iso() {
                let sof_c = FS_SOF_CYCLES.saturating_sub(self.sof_acc).max(1);
                best = Some(best.map_or(sof_c, |b| b.min(sof_c)));
            }
        }
        best
    }

    pub fn advance_idle_cycles(&mut self, cycles: u64, pfic: &mut Pfic) {
        self.dma_active_step = false;
        if cycles == 0 {
            return;
        }
        if self.host_mode() {
            if (self.ep_ctrl[1] & 0x40) != 0 {
                let total = (self.sof_acc as u64).saturating_add(cycles);
                let wraps = total / (FS_SOF_CYCLES as u64);
                self.sof_acc = (total % (FS_SOF_CYCLES as u64)) as u32;
                if wraps > 0 {
                    self.frame_no = self.frame_no.wrapping_add(wraps as u16);
                    self.int_fg |= RB_UIF_HST_SOF;
                    self.irq_dirty = true;
                }
            }
            self.sync_irq(pfic);
            return;
        }
        if !self.device_enabled() || !self.host_attached || self.suspended {
            return;
        }
        let total = (self.sof_acc as u64).saturating_add(cycles);
        let wraps = total / (FS_SOF_CYCLES as u64);
        self.sof_acc = (total % (FS_SOF_CYCLES as u64)) as u32;
        if wraps > 0 {
            self.frame_no = self.frame_no.wrapping_add(wraps as u16);
        }
        let cyc_u32 = cycles.min(u32::MAX as u64) as u32;
        if !self.bus_reset_sent {
            self.attach_delay = self.attach_delay.saturating_sub(cyc_u32);
        } else if !self.transfer_blocked() {
            self.ctrl_cooldown = self.ctrl_cooldown.saturating_sub(cyc_u32);
        }
        self.sync_irq(pfic);
    }

    #[inline]
    pub fn irq_asserted(&self) -> bool {
        (self.int_fg & self.int_en & INT_FG_RW1C_MASK) != 0
    }

    #[inline]
    fn sync_irq(&mut self, pfic: &mut Pfic) {
        if self.irq_dirty {
            let asserted = self.irq_asserted();
            if asserted != self.last_irq_asserted {
                self.last_irq_asserted = asserted;
                pfic.sync_level_irq(irq::USB, asserted);
            }
            self.irq_dirty = false;
        }
    }

    fn queue_std_enumeration(&mut self) {
        self.req_queue.clear();
        self.req_queue.push_back(FsControlRequest {
            setup: [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0],
            data_out: Vec::new(),
            data_in: Vec::new(),
            out_offset: 0,
            expected_in: 18,
            tag: FsControlTag::GetDeviceDesc,
        });
        self.req_queue.push_back(FsControlRequest {
            setup: [0x00, 0x05, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00],
            data_out: Vec::new(),
            data_in: Vec::new(),
            out_offset: 0,
            expected_in: 0,
            tag: FsControlTag::SetAddress(1),
        });
        self.req_queue.push_back(FsControlRequest {
            setup: [0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 9, 0],
            data_out: Vec::new(),
            data_in: Vec::new(),
            out_offset: 0,
            expected_in: 9,
            tag: FsControlTag::GetConfigHeader,
        });
    }

    fn finish_control_request(&mut self, req: FsControlRequest) {
        match req.tag {
            FsControlTag::GetDeviceDesc => self.device_desc = req.data_in,
            FsControlTag::SetAddress(_) => {}
            FsControlTag::GetConfigHeader => {
                if req.data_in.len() >= 4 {
                    let total_len = u16::from_le_bytes([req.data_in[2], req.data_in[3]]);
                    self.req_queue.push_front(FsControlRequest {
                        setup: [
                            0x80,
                            0x06,
                            0x00,
                            0x02,
                            0x00,
                            0x00,
                            total_len as u8,
                            (total_len >> 8) as u8,
                        ],
                        data_out: Vec::new(),
                        data_in: Vec::new(),
                        out_offset: 0,
                        expected_in: total_len as usize,
                        tag: FsControlTag::GetConfigFull,
                    });
                }
            }
            FsControlTag::GetConfigFull => {
                self.config_desc = req.data_in.clone();
                let mut follow_ups = Vec::new();
                let mut idx = 0usize;
                let mut cur_iface: u16 = 0;
                while idx + 2 <= req.data_in.len() {
                    let b_len = req.data_in[idx] as usize;
                    if b_len < 2 || idx + b_len > req.data_in.len() {
                        break;
                    }
                    let b_type = req.data_in[idx + 1];
                    if b_type == 0x04 && b_len >= 9 {
                        cur_iface = req.data_in[idx + 2] as u16;
                    } else if b_type == 0x21 && b_len >= 9 {
                        let rep_len = u16::from_le_bytes([req.data_in[idx + 7], req.data_in[idx + 8]]);
                        follow_ups.push(FsControlRequest {
                            setup: [
                                0x81,
                                0x06,
                                0x00,
                                0x22,
                                cur_iface as u8,
                                (cur_iface >> 8) as u8,
                                rep_len as u8,
                                (rep_len >> 8) as u8,
                            ],
                            data_out: Vec::new(),
                            data_in: Vec::new(),
                            out_offset: 0,
                            expected_in: rep_len as usize,
                            tag: FsControlTag::GetHidReportDesc(cur_iface),
                        });
                        follow_ups.push(FsControlRequest {
                            setup: [0x21, 0x0A, 0x00, 0x00, cur_iface as u8, (cur_iface >> 8) as u8, 0, 0],
                            data_out: Vec::new(),
                            data_in: Vec::new(),
                            out_offset: 0,
                            expected_in: 0,
                            tag: FsControlTag::SetIdle(cur_iface),
                        });
                    }
                    idx += b_len;
                }
                for str_idx in 0u8..=3u8 {
                    follow_ups.push(FsControlRequest {
                        setup: [0x80, 0x06, str_idx, 0x03, 0x00, 0x00, 64, 0],
                        data_out: Vec::new(),
                        data_in: Vec::new(),
                        out_offset: 0,
                        expected_in: 64,
                        tag: FsControlTag::GetString(str_idx),
                    });
                }
                let cfg_val = req.data_in.get(5).copied().unwrap_or(1);
                follow_ups.push(FsControlRequest {
                    setup: [0x00, 0x09, cfg_val, 0x00, 0x00, 0x00, 0x00, 0x00],
                    data_out: Vec::new(),
                    data_in: Vec::new(),
                    out_offset: 0,
                    expected_in: 0,
                    tag: FsControlTag::SetConfig(cfg_val),
                });
                for r in follow_ups.into_iter().rev() {
                    self.req_queue.push_front(r);
                }
            }
            FsControlTag::GetString(idx) => self.string_descs.push((idx, req.data_in)),
            FsControlTag::GetHidReportDesc(iface) => self.hid_report_descs.push((iface, req.data_in)),
            FsControlTag::SetIdle(_) => {}
            FsControlTag::SetConfig(_) => self.enumerated = true,
            FsControlTag::CustomOut => {}
        }
    }

    pub fn step(&mut self, cycles: u32, pfic: &mut Pfic, sram: &mut [u8]) {
        self.dma_active_step = false;

        if self.host_mode() {
            if (self.ep_ctrl[1] & 0x40) != 0 {
                self.sof_acc += cycles;
                if self.sof_acc >= FS_SOF_CYCLES {
                    self.sof_acc -= FS_SOF_CYCLES;
                    self.frame_no = self.frame_no.wrapping_add(1);
                    self.int_fg |= RB_UIF_HST_SOF;
                    self.irq_dirty = true;
                }
            }
            self.sync_irq(pfic);
            return;
        }

        if !self.device_enabled() || !self.host_attached {
            if self.bus_reset_sent
                || self.enumerated
                || self.suspended
                || self.active_req.is_some()
                || !self.req_queue.is_empty()
            {
                self.reset_host_session();
            }
            self.sync_irq(pfic);
            return;
        }

        if self.suspended {
            self.sync_irq(pfic);
            return;
        }

        self.sof_acc += cycles;
        if self.sof_acc >= FS_SOF_CYCLES {
            self.sof_acc -= FS_SOF_CYCLES;
            self.frame_no = self.frame_no.wrapping_add(1);
            if self.enumerated {
                for ep in 1..8usize {
                    if self.ep_tx_enabled(ep)
                        && (self.ep_ctrl[ep] & MASK_UEP_T_RES) == UEP_T_RES_TOUT
                    {
                        self.iso_due_tx |= 1 << ep;
                    }
                    if self.ep_rx_enabled(ep)
                        && (self.ep_ctrl[ep] & MASK_UEP_R_RES) == UEP_R_RES_TOUT
                        && !self.out_queues[ep].is_empty()
                    {
                        self.iso_due_rx |= 1 << ep;
                    }
                }
            }
        }

        if !self.bus_reset_sent {
            if self.attach_delay > cycles {
                self.attach_delay -= cycles;
                self.sync_irq(pfic);
                return;
            }
            self.attach_delay = 0;
            self.bus_reset_sent = true;
            self.mis_st = RB_UMS_SIE_FREE | RB_UMS_BUS_RESET | RB_UMS_DEV_ATTACH;
            self.int_fg |= RB_UIF_BUS_RST;
            self.queue_std_enumeration();
            self.ctrl_cooldown = 800;
            self.irq_dirty = true;
            self.sync_irq(pfic);
            return;
        }

        if self.transfer_blocked() {
            self.sync_irq(pfic);
            return;
        }

        if self.ctrl_cooldown > cycles {
            self.ctrl_cooldown -= cycles;
            self.sync_irq(pfic);
            return;
        }
        self.ctrl_cooldown = 0;

        if self.active_req.is_none() {
            if let Some(req) = self.req_queue.pop_front() {
                self.active_req = Some((req, FsControlReqStep::SendSetup));
            }
        }

        if let Some((mut req, step)) = self.active_req.take() {
            let dma = (self.ep_dma[0] & 0x1FFFF) as usize;
            let tx_res = self.ep_ctrl[0] & MASK_UEP_T_RES;
            let rx_res = self.ep_ctrl[0] & MASK_UEP_R_RES;

            match step {
                FsControlReqStep::SendSetup => {
                    if dma + 8 <= sram.len() {
                        sram[dma..dma + 8].copy_from_slice(&req.setup);
                        self.dma_active_step = true;
                        self.last_xfer_ep = 0;
                        self.rx_len = 8;
                        self.int_st = RB_UIS_SETUP_ACT | RB_UIS_TOG_OK | UIS_TOKEN_OUT;
                        self.int_fg |= RB_UIF_TRANSFER | RB_U_TOG_OK;
                        self.irq_dirty = true;
                        let next_step = if (req.setup[0] & 0x80) != 0 && req.expected_in > 0 {
                            FsControlReqStep::DataIn
                        } else if !req.data_out.is_empty() {
                            FsControlReqStep::DataOut
                        } else {
                            FsControlReqStep::StatusIn
                        };
                        self.active_req = Some((req, next_step));
                        self.ctrl_cooldown = 150;
                    } else {
                        self.active_req = Some((req, FsControlReqStep::SendSetup));
                    }
                }
                FsControlReqStep::DataIn => {
                    if tx_res == UEP_T_RES_STALL {
                        self.ep_ctrl[0] = (self.ep_ctrl[0] & !MASK_UEP_T_RES) | UEP_T_RES_NAK;
                        self.int_st = UIS_TOKEN_IN;
                        self.int_fg |= RB_UIF_TRANSFER;
                        self.irq_dirty = true;
                    } else if tx_res == UEP_T_RES_ACK {
                        let len = (self.ep_t_len[0] as usize).min(64);
                        if dma + len <= sram.len() {
                            req.data_in.extend_from_slice(&sram[dma..dma + len]);
                        }
                        self.dma_active_step = true;
                        self.last_xfer_ep = 0;
                        if (self.ep_ctrl[0] & RB_UEP_AUTO_TOG) != 0 {
                            self.ep_ctrl[0] ^= RB_UEP_T_TOG;
                        }
                        self.int_st = UIS_TOKEN_IN | RB_UIS_TOG_OK;
                        self.int_fg |= RB_UIF_TRANSFER | RB_U_TOG_OK;
                        self.irq_dirty = true;
                        self.ctrl_cooldown = 150;
                        if len < 64 || req.data_in.len() >= req.expected_in {
                            self.active_req = Some((req, FsControlReqStep::StatusOut));
                        } else {
                            self.active_req = Some((req, FsControlReqStep::DataIn));
                        }
                    } else {
                        self.active_req = Some((req, FsControlReqStep::DataIn));
                    }
                }
                FsControlReqStep::DataOut => {
                    if rx_res == UEP_R_RES_STALL {
                        self.int_st = UIS_TOKEN_OUT;
                        self.int_fg |= RB_UIF_TRANSFER;
                        self.irq_dirty = true;
                    } else if rx_res == UEP_R_RES_ACK {
                        let rem = req.data_out.len() - req.out_offset;
                        let chunk = rem.min(64);
                        if dma + chunk <= sram.len() {
                            sram[dma..dma + chunk]
                                .copy_from_slice(&req.data_out[req.out_offset..req.out_offset + chunk]);
                        }
                        self.dma_active_step = true;
                        self.last_xfer_ep = 0;
                        req.out_offset += chunk;
                        self.rx_len = chunk as u8;
                        if (self.ep_ctrl[0] & RB_UEP_AUTO_TOG) != 0 {
                            self.ep_ctrl[0] ^= RB_UEP_R_TOG;
                        }
                        self.int_st = UIS_TOKEN_OUT | RB_UIS_TOG_OK;
                        self.int_fg |= RB_UIF_TRANSFER | RB_U_TOG_OK;
                        self.irq_dirty = true;
                        self.ctrl_cooldown = 150;
                        if req.out_offset >= req.data_out.len() {
                            self.active_req = Some((req, FsControlReqStep::StatusIn));
                        } else {
                            self.active_req = Some((req, FsControlReqStep::DataOut));
                        }
                    } else {
                        self.active_req = Some((req, FsControlReqStep::DataOut));
                    }
                }
                FsControlReqStep::StatusIn => {
                    if tx_res == UEP_T_RES_STALL {
                        self.int_st = UIS_TOKEN_IN;
                        self.int_fg |= RB_UIF_TRANSFER;
                        self.irq_dirty = true;
                    } else if tx_res == UEP_T_RES_ACK {
                        self.last_xfer_ep = 0;
                        self.int_st = UIS_TOKEN_IN | RB_UIS_TOG_OK;
                        self.int_fg |= RB_UIF_TRANSFER | RB_U_TOG_OK;
                        self.irq_dirty = true;
                        self.ctrl_cooldown = 150;
                        if let FsControlTag::SetAddress(_) = req.tag {
                            self.active_req = Some((req, FsControlReqStep::WaitAddrSet));
                        } else {
                            self.finish_control_request(req);
                        }
                    } else {
                        self.active_req = Some((req, FsControlReqStep::StatusIn));
                    }
                }
                FsControlReqStep::StatusOut => {
                    if rx_res == UEP_R_RES_STALL {
                        self.int_st = UIS_TOKEN_OUT;
                        self.int_fg |= RB_UIF_TRANSFER;
                        self.irq_dirty = true;
                    } else if rx_res == UEP_R_RES_ACK {
                        self.rx_len = 0;
                        self.last_xfer_ep = 0;
                        self.int_st = UIS_TOKEN_OUT | RB_UIS_TOG_OK;
                        self.int_fg |= RB_UIF_TRANSFER | RB_U_TOG_OK;
                        self.irq_dirty = true;
                        self.ctrl_cooldown = 150;
                        self.finish_control_request(req);
                    } else {
                        self.active_req = Some((req, FsControlReqStep::StatusOut));
                    }
                }
                FsControlReqStep::WaitAddrSet => {
                    if (self.dev_ad & 0x7F) != 0 {
                        self.finish_control_request(req);
                    } else {
                        self.active_req = Some((req, FsControlReqStep::WaitAddrSet));
                    }
                }
            }
            self.sync_irq(pfic);
            return;
        }

        if self.enumerated {
            for ep in 1..8usize {
                let t_res = self.ep_ctrl[ep] & MASK_UEP_T_RES;
                let t_iso = t_res == UEP_T_RES_TOUT && (self.iso_due_tx & (1 << ep)) != 0;
                if self.ep_tx_enabled(ep) && (t_res == UEP_T_RES_ACK || t_iso) {
                    if t_iso {
                        self.iso_due_tx &= !(1 << ep);
                    }
                    let len = (self.ep_t_len[ep] as usize).min(64);
                    let dma = self.ep_tx_dma_addr(ep);
                    let data = if dma + len <= sram.len() {
                        sram[dma..dma + len].to_vec()
                    } else {
                        Vec::new()
                    };
                    self.in_packets.push(UsbPacketLog {
                        ep: ep as u8,
                        is_in: true,
                        data,
                    });
                    self.dma_active_step = true;
                    self.last_xfer_ep = ep as u8;
                    if !t_iso && (self.ep_ctrl[ep] & RB_UEP_AUTO_TOG) != 0 {
                        self.ep_ctrl[ep] ^= RB_UEP_T_TOG;
                    }
                    self.int_st = UIS_TOKEN_IN | RB_UIS_TOG_OK | (ep as u8);
                    self.int_fg |= RB_UIF_TRANSFER | RB_U_TOG_OK;
                    self.ctrl_cooldown = if t_iso { 0 } else { 150 };
                    self.irq_dirty = true;
                    self.sync_irq(pfic);
                    return;
                }

                let r_res = self.ep_ctrl[ep] & MASK_UEP_R_RES;
                let r_iso = r_res == UEP_R_RES_TOUT && (self.iso_due_rx & (1 << ep)) != 0;
                if self.ep_rx_enabled(ep) && (r_res == UEP_R_RES_ACK || r_iso) {
                    if let Some(pkt) = self.out_queues[ep].pop_front() {
                        if r_iso {
                            self.iso_due_rx &= !(1 << ep);
                        }
                        let len = pkt.len().min(64);
                        let dma = self.ep_rx_dma_addr(ep);
                        if dma + len <= sram.len() {
                            sram[dma..dma + len].copy_from_slice(&pkt[..len]);
                        }
                        self.rx_len = len as u8;
                        self.in_packets.push(UsbPacketLog {
                            ep: ep as u8,
                            is_in: false,
                            data: pkt[..len].to_vec(),
                        });
                        self.dma_active_step = true;
                        self.last_xfer_ep = ep as u8;
                        if !r_iso && (self.ep_ctrl[ep] & RB_UEP_AUTO_TOG) != 0 {
                            self.ep_ctrl[ep] ^= RB_UEP_R_TOG;
                        }
                        self.int_st = UIS_TOKEN_OUT | RB_UIS_TOG_OK | (ep as u8);
                        self.int_fg |= RB_UIF_TRANSFER | RB_U_TOG_OK;
                        self.ctrl_cooldown = if r_iso { 0 } else { 150 };
                        self.irq_dirty = true;
                        self.sync_irq(pfic);
                        return;
                    }
                }
            }
        }

        self.sync_irq(pfic);
    }

    pub fn read_u8(&self, offset: u32) -> u8 {
        match offset {
            0x00 => self.ctrl,
            0x01 => self.udev_ctrl,
            0x02 => self.int_en,
            0x03 => self.dev_ad,
            0x05 => self.mis_st,
            0x06 => self.int_fg,
            0x07 => self.int_st,
            0x08 => self.rx_len,
            0x0C => self.uep4_1_mod,
            0x0D => self.uep2_3_mod,
            0x0E => self.uep567_mod,
            0x10..=0x1F => {
                let idx = ((offset - 0x10) / 4) as usize;
                (self.ep_dma[idx] >> (((offset - 0x10) % 4) * 8)) as u8
            }
            0x54..=0x5F => {
                let idx = 5 + ((offset - 0x54) / 4) as usize;
                (self.ep_dma[idx] >> (((offset - 0x54) % 4) * 8)) as u8
            }
            0x20 => self.ep_t_len[0],
            0x22 => self.ep_ctrl[0],
            0x24 => self.ep_t_len[1],
            0x26 => self.ep_ctrl[1],
            0x28 => self.ep_t_len[2],
            0x2A => self.ep_ctrl[2],
            0x2C => self.ep_t_len[3],
            0x2E => self.ep_ctrl[3],
            0x30 => self.ep_t_len[4],
            0x32 => self.ep_ctrl[4],
            0x64 => self.ep_t_len[5],
            0x66 => self.ep_ctrl[5],
            0x68 => self.ep_t_len[6],
            0x6A => self.ep_ctrl[6],
            0x6C => self.ep_t_len[7],
            0x6E => self.ep_ctrl[7],
            0x70..=0x73 => (self.epx_mode >> ((offset - 0x70) * 8)) as u8,
            _ => 0,
        }
    }

    pub fn write_u8(&mut self, offset: u32, val: u8) {
        match offset {
            0x00 => {
                if (val & RB_UC_CLR_ALL) != 0 {
                    self.rx_len = 0;
                    self.int_fg |= RB_UIF_FIFO_OV;
                }
                if (val & RB_UC_RESET_SIE) != 0 {
                    self.dev_ad = 0;
                    self.int_st = UIS_TOKEN_FREE;
                    self.reset_host_session();
                }
                self.ctrl = val;
                self.irq_dirty = true;
            }
            0x01 => {
                self.udev_ctrl = val;
                self.irq_dirty = true;
            }
            0x02 => {
                self.int_en = val;
                self.irq_dirty = true;
            }
            0x03 => self.dev_ad = val,
            0x06 => {
                // Bits 0..=4 are RW1C, bits 5..=7 remain RO
                self.int_fg &= !(val & INT_FG_RW1C_MASK);
                if (val & RB_UIF_BUS_RST) != 0 {
                    self.mis_st &= !RB_UMS_BUS_RESET;
                }
                if (val & RB_UIF_TRANSFER) != 0 {
                    self.int_st &= !RB_UIS_SETUP_ACT;
                }
                self.irq_dirty = true;
            }
            0x0C => self.uep4_1_mod = val,
            0x0D => self.uep2_3_mod = val,
            0x0E => self.uep567_mod = val,
            0x10..=0x1F => {
                let idx = ((offset - 0x10) / 4) as usize;
                let s = ((offset - 0x10) % 4) * 8;
                self.ep_dma[idx] = (self.ep_dma[idx] & !(0xFF << s)) | ((val as u32) << s);
            }
            0x54..=0x5F => {
                let idx = 5 + ((offset - 0x54) / 4) as usize;
                let s = ((offset - 0x54) % 4) * 8;
                self.ep_dma[idx] = (self.ep_dma[idx] & !(0xFF << s)) | ((val as u32) << s);
            }
            0x20 => self.ep_t_len[0] = val,
            0x22 => self.ep_ctrl[0] = val,
            0x24 => self.ep_t_len[1] = val,
            0x26 => self.ep_ctrl[1] = val,
            0x28 => self.ep_t_len[2] = val,
            0x2A => self.ep_ctrl[2] = val,
            0x2C => self.ep_t_len[3] = val,
            0x2E => self.ep_ctrl[3] = val,
            0x30 => self.ep_t_len[4] = val,
            0x32 => self.ep_ctrl[4] = val,
            0x64 => self.ep_t_len[5] = val,
            0x66 => self.ep_ctrl[5] = val,
            0x68 => self.ep_t_len[6] = val,
            0x6A => self.ep_ctrl[6] = val,
            0x6C => self.ep_t_len[7] = val,
            0x6E => self.ep_ctrl[7] = val,
            0x70..=0x73 => {
                let s = (offset - 0x70) * 8;
                self.epx_mode = (self.epx_mode & !(0xFF << s)) | ((val as u32) << s);
            }
            _ => {}
        }
    }

    pub fn read_u32(&self, offset: u32) -> u32 {
        match offset {
            0x10 => self.ep_dma[0],
            0x14 => self.ep_dma[1],
            0x18 => self.ep_dma[2],
            0x1C => self.ep_dma[3],
            0x54 => self.ep_dma[5],
            0x58 => self.ep_dma[6],
            0x5C => self.ep_dma[7],
            0x70 => self.epx_mode,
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
            0x10 => self.ep_dma[0] = val,
            0x14 => self.ep_dma[1] = val,
            0x18 => self.ep_dma[2] = val,
            0x1C => self.ep_dma[3] = val,
            0x54 => self.ep_dma[5] = val,
            0x58 => self.ep_dma[6] = val,
            0x5C => self.ep_dma[7] = val,
            0x70 => self.epx_mode = val,
            _ => {
                let b = val.to_le_bytes();
                for i in 0..4 {
                    self.write_u8(offset + i as u32, b[i]);
                }
            }
        }
    }
}
