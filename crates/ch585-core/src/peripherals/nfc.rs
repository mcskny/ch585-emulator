use crate::peripherals::irq;
use crate::pfic::Pfic;

/// Standard ISO/IEC 14443-3A CRC_A (init `0x6363`, polynomial `0x8408`, reflected LSB-first).
pub fn iso14443a_crc(data: &[u8]) -> [u8; 2] {
    let mut crc: u16 = 0x6363;
    for &b in data {
        let mut ch = b ^ (crc as u8);
        ch ^= ch << 4;
        let ch16 = ch as u16;
        crc = (crc >> 8) ^ (ch16 << 8) ^ (ch16 << 3) ^ (ch16 >> 4);
    }
    crc.to_le_bytes()
}

/// Virtual ISO/IEC 14443-3A Type 2 / MIFARE-style tag/PICC target.
#[derive(Debug, Clone)]
pub struct NfcTag {
    pub atqa: [u8; 2],
    pub uid: [u8; 4],
    pub sak: u8,
    pub memory: Vec<u8>,
    pub active: bool,
    pub halted: bool,
}

impl Default for NfcTag {
    fn default() -> Self {
        Self::new([0x04, 0x58, 0x50, 0x01])
    }
}

impl NfcTag {
    pub fn new(uid: [u8; 4]) -> Self {
        let mut memory = vec![0u8; 64]; // 16 pages x 4 bytes
        memory[0..4].copy_from_slice(&uid);
        Self {
            atqa: [0x44, 0x00],
            uid,
            sak: 0x00,
            memory,
            active: false,
            halted: false,
        }
    }

    pub fn transceive(&mut self, cmd: &[u8]) -> Option<Vec<u8>> {
        if cmd.is_empty() {
            return None;
        }
        match cmd[0] {
            // REQA (0x26)
            0x26 if cmd.len() == 1 => {
                if self.halted {
                    None
                } else {
                    self.active = true;
                    Some(self.atqa.to_vec())
                }
            }
            // WUPA (0x52)
            0x52 if cmd.len() == 1 => {
                self.halted = false;
                self.active = true;
                Some(self.atqa.to_vec())
            }
            _ if !self.active || self.halted => None,
            // ANTICOLLISION CL1 (0x93, 0x20)
            0x93 if cmd.len() >= 2 && cmd[1] == 0x20 => {
                let bcc = self.uid[0] ^ self.uid[1] ^ self.uid[2] ^ self.uid[3];
                Some(vec![self.uid[0], self.uid[1], self.uid[2], self.uid[3], bcc])
            }
            // SELECT CL1 (0x93, 0x70, u0, u1, u2, u3, bcc, ...)
            0x93 if cmd.len() >= 7 && cmd[1] == 0x70 => {
                let bcc = self.uid[0] ^ self.uid[1] ^ self.uid[2] ^ self.uid[3];
                if cmd[2..6] == self.uid && cmd[6] == bcc {
                    let crc = iso14443a_crc(&[self.sak]);
                    Some(vec![self.sak, crc[0], crc[1]])
                } else {
                    None
                }
            }
            // HLTA (0x50, 0x00, ...)
            0x50 if cmd.len() >= 2 && cmd[1] == 0x00 => {
                self.halted = true;
                self.active = false;
                None
            }
            // READ (0x30, page, ...) -> 16 bytes + CRC_A
            0x30 if cmd.len() >= 2 => {
                let start = (cmd[1] as usize) * 4;
                let mut out = vec![0u8; 18];
                for i in 0..16 {
                    if start + i < self.memory.len() {
                        out[i] = self.memory[start + i];
                    }
                }
                let crc = iso14443a_crc(&out[..16]);
                out[16] = crc[0];
                out[17] = crc[1];
                Some(out)
            }
            // WRITE (0xA2, page, b0, b1, b2, b3, ...) -> ACK (0x0A)
            0xA2 if cmd.len() >= 6 => {
                let start = (cmd[1] as usize) * 4;
                if start + 4 <= self.memory.len() {
                    self.memory[start..start + 4].copy_from_slice(&cmd[2..6]);
                    Some(vec![0x0A])
                } else {
                    None
                }
            }
            _ => None,
        }
    }
}

/// CH585 NFC-A peripheral (`0x4000_E000..=0x4000_E3FF`, IRQ 36).
#[derive(Debug, Clone)]
pub struct Nfc {
    pub regs: [u8; 0x100],
    pub field_on: bool,
    pub external_field_mv: i32,
    pub irq_en: bool,
    pub irq_flag: bool,
    pub attached_tag: Option<NfcTag>,
    pub local_tag: NfcTag,
    pub tx_log: Vec<Vec<u8>>,
    pub rx_log: Vec<Vec<u8>>,
    pub pending_cluster_tx: Option<Vec<u8>>,
    pub last_rx: Vec<u8>,

    // libCH58x_NFCA.a PCD symbol-bridge state
    pub pcd_end_cb: u32,
    pub pcd_send_buf: u32,
    pub pcd_recv_buf: u32,
    pub pcd_recv_buf_size: u16,
    pub pcd_status: u8,
    pub pcd_recv_bytes: u16,
    pub pcd_recv_bits: u16,
    pub pcd_out_drv: u16,
}

impl Default for Nfc {
    fn default() -> Self {
        Self::new()
    }
}

impl Nfc {
    pub fn new() -> Self {
        Self {
            regs: [0; 0x100],
            field_on: false,
            external_field_mv: 0,
            irq_en: false,
            irq_flag: false,
            attached_tag: None,
            local_tag: NfcTag::default(),
            tx_log: Vec::new(),
            rx_log: Vec::new(),
            pending_cluster_tx: None,
            last_rx: Vec::new(),
            pcd_end_cb: 0,
            pcd_send_buf: 0,
            pcd_recv_buf: 0,
            pcd_recv_buf_size: 0,
            pcd_status: 0,
            pcd_recv_bytes: 0,
            pcd_recv_bits: 0,
            pcd_out_drv: 1 << 13,
        }
    }

    pub fn set_field(&mut self, on: bool) {
        self.field_on = on;
    }

    pub fn attach_tag(&mut self, tag: NfcTag) {
        self.attached_tag = Some(tag);
    }

    pub fn detach_tag(&mut self) {
        self.attached_tag = None;
    }

    pub fn clear_irq(&mut self) {
        self.irq_flag = false;
    }

    /// Perform an ISO14443-3A PCD transceive against the locally attached `NfcTag`.
    pub fn pcd_transceive(&mut self, tx: &[u8]) -> Option<Vec<u8>> {
        if !self.field_on {
            return None;
        }
        self.tx_log.push(tx.to_vec());
        let resp = self.attached_tag.as_mut().and_then(|t| t.transceive(tx));
        if let Some(r) = &resp {
            self.last_rx = r.clone();
            self.rx_log.push(r.clone());
        } else {
            self.last_rx.clear();
        }
        self.irq_flag = true;
        resp
    }

    /// Queue a PCD frame for delivery to a peer chip's `local_tag` in `MultiChipCluster`.
    pub fn queue_cluster_tx(&mut self, tx: Vec<u8>) {
        self.pending_cluster_tx = Some(tx);
    }

    pub fn read_u8(&self, offset: u32) -> u8 {
        match offset {
            0x00 => (self.field_on as u8) | ((self.irq_en as u8) << 1),
            0x01 => {
                (self.irq_flag as u8)
                    | ((self.field_on as u8) << 1)
                    | (((!self.last_rx.is_empty()) as u8) << 2)
            }
            0x02..=0xFF => self.regs[offset as usize],
            _ => 0,
        }
    }

    pub fn write_u8(&mut self, offset: u32, val: u8) {
        match offset {
            0x00 => {
                self.field_on = (val & 0x01) != 0;
                self.irq_en = (val & 0x02) != 0;
            }
            0x01 => {
                if (val & 0x01) != 0 {
                    self.irq_flag = false;
                }
            }
            0x02..=0xFF => {
                self.regs[offset as usize] = val;
            }
            _ => {}
        }
    }

    #[inline]
    pub fn step(&mut self, _cycles: u32, pfic: &mut Pfic) {
        pfic.sync_level_irq(irq::NFC, self.irq_en && self.irq_flag);
    }
}
