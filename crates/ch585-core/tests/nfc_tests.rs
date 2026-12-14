use ch585_core::bus::Bus;
use ch585_core::cluster::MultiChipCluster;
use ch585_core::peripherals::irq;
use ch585_core::peripherals::nfc::{iso14443a_crc, Nfc, NfcTag};
use ch585_core::soc::Ch585Machine;

#[test]
fn test_nfc_iso14443a_tag_reqa_anticoll_select_read_write_halt() {
    let mut nfc = Nfc::new();
    let uid = [0x04, 0xA1, 0xB2, 0xC3];
    let mut tag = NfcTag::new(uid);
    tag.sak = 0x08;

    // Carrier off -> no response
    nfc.attach_tag(tag);
    assert!(nfc.pcd_transceive(&[0x26]).is_none());

    // Turn on 13.56 MHz carrier
    nfc.set_field(true);

    // REQA -> ATQA
    let atqa = nfc.pcd_transceive(&[0x26]).unwrap();
    assert_eq!(atqa, vec![0x44, 0x00]);

    // ANTICOLLISION CL1 -> UID + BCC
    let anticoll = nfc.pcd_transceive(&[0x93, 0x20]).unwrap();
    let bcc = uid[0] ^ uid[1] ^ uid[2] ^ uid[3];
    assert_eq!(anticoll, vec![uid[0], uid[1], uid[2], uid[3], bcc]);

    // SELECT CL1 -> SAK + CRC_A
    let sel = nfc
        .pcd_transceive(&[0x93, 0x70, uid[0], uid[1], uid[2], uid[3], bcc])
        .unwrap();
    let sel_crc = iso14443a_crc(&[0x08]);
    assert_eq!(sel, vec![0x08, sel_crc[0], sel_crc[1]]);

    // WRITE page 4
    let ack = nfc.pcd_transceive(&[0xA2, 4, 0x11, 0x22, 0x33, 0x44]).unwrap();
    assert_eq!(ack, vec![0x0A]);

    // READ page 4 -> 16 bytes + CRC_A
    let rd = nfc.pcd_transceive(&[0x30, 4]).unwrap();
    assert_eq!(rd.len(), 18);
    assert_eq!(&rd[0..4], &[0x11, 0x22, 0x33, 0x44]);
    let rd_crc = iso14443a_crc(&rd[..16]);
    assert_eq!(&rd[16..18], &rd_crc);

    // HLTA -> tag ignores REQA until WUPA
    assert!(nfc.pcd_transceive(&[0x50, 0x00]).is_none());
    assert!(nfc.pcd_transceive(&[0x26]).is_none());
    let wupa = nfc.pcd_transceive(&[0x52]).unwrap();
    assert_eq!(wupa, vec![0x44, 0x00]);
}

#[test]
fn test_nfc_mmio_clock_gate_and_irq36() {
    let mut mach = Ch585Machine::new();
    mach.bus.flash[0..4].copy_from_slice(&0x0000_006Fu32.to_le_bytes());

    // Enable NFC carrier + IRQ via 0x4000_E000
    mach.bus.write_u8(0x4000_E000, 0x03);
    assert!(mach.bus.nfc.field_on);
    assert!(mach.bus.nfc.irq_en);

    mach.bus.nfc.attach_tag(NfcTag::default());
    let atqa = mach.bus.nfc.pcd_transceive(&[0x26]).unwrap();
    assert_eq!(atqa, vec![0x44, 0x00]);

    mach.run_us(5);
    assert!(mach.bus.pfic.is_pending(irq::NFC));
    assert_eq!(mach.bus.read_u8(0x4000_E001) & 0x07, 0x07);

    // Clear IRQ via RW1C on 0x4000_E001
    mach.bus.write_u8(0x4000_E001, 0x01);
    mach.run_us(5);
    assert!(!mach.bus.pfic.is_pending(irq::NFC));

    // Gate NFC clock via RB_CLK_OFF_NFC (0x4000_1011 bit 0)
    mach.bus.nfc.irq_flag = true;
    mach.bus.sys.safe_clk_ctrl |= 0x01;
    mach.run_us(5);
    assert!(!mach.bus.pfic.is_pending(irq::NFC));
}

#[test]
fn test_multichip_cluster_nfc_pcd_to_picc_and_energy_adc() {
    let mut cluster = MultiChipCluster::new();
    cluster.quantum_us = 10;
    for i in 0..2 {
        let mut m = Ch585Machine::new();
        m.bus.flash[0..4].copy_from_slice(&0x0000_006Fu32.to_le_bytes());
        cluster.add_chip(format!("nfc-{i}"), m);
    }

    let picc_uid = [0x04, 0xDE, 0xAD, 0x42];
    cluster.chip_mut(1).bus.nfc.local_tag = NfcTag::new(picc_uid);
    cluster.connect_nfc(0, 1);

    // Chip 0 enables carrier and queues REQA
    cluster.chip_mut(0).bus.nfc.set_field(true);
    cluster.chip_mut(0).bus.nfc.queue_cluster_tx(vec![0x26]);
    cluster.run_us(20);

    assert_eq!(cluster.chip(1).bus.nfc.external_field_mv, 1800);
    assert_eq!(cluster.chip(1).bus.adc.nfc_energy_mv, 1800);
    assert_eq!(cluster.chip(0).bus.nfc.last_rx, vec![0x44, 0x00]);

    // Verify ADC channel 0x10 (NFC energy check channel) samples non-zero on chip 1
    cluster.chip_mut(1).bus.write_u8(0x4000_1059, 0x01); // RB_ADC_POWER_ON
    cluster.chip_mut(1).bus.write_u8(0x4000_1058, 0x10); // ch 16 = NFC energy
    cluster.chip_mut(1).bus.write_u8(0x4000_105A, 0x01); // RB_ADC_START
    cluster.run_us(20);
    assert!(cluster.chip(1).bus.adc.data > 0);

    // Anticollision over cluster link
    cluster.chip_mut(0).bus.nfc.queue_cluster_tx(vec![0x93, 0x20]);
    cluster.run_us(20);
    let bcc = picc_uid[0] ^ picc_uid[1] ^ picc_uid[2] ^ picc_uid[3];
    assert_eq!(
        cluster.chip(0).bus.nfc.last_rx,
        vec![picc_uid[0], picc_uid[1], picc_uid[2], picc_uid[3], bcc]
    );
}
