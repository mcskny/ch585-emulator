use ch585_core::bus::Bus;
use ch585_core::peripherals::usbfs::{
    RB_UC_DEV_PU_EN, RB_UC_DMA_EN, RB_UC_INT_BUSY, RB_UD_PD_DIS, RB_UD_PORT_EN, RB_UEP_AUTO_TOG,
    RB_UEP_R_TOG, RB_UEP_T_TOG, RB_UIF_BUS_RST, RB_UIF_TRANSFER, UEP_R_RES_TOUT, UEP_T_RES_TOUT,
    UIS_TOKEN_IN, UIS_TOKEN_OUT,
};
use ch585_core::soc::Ch585Machine;

#[test]
fn test_usbhs_isochronous_in_and_out_sof_paced() {
    let mut mach = Ch585Machine::new();
    // Enable USBHS device + PLL + enumerated session
    mach.bus.write_u8(0x4000_9200, 0x04); // USBHS_PLL_EN
    mach.bus.write_u8(0x4000_9000, 0x20); // USBHS_UD_DEV_EN
    mach.bus.write_u8(0x4000_9001, 0x01); // HS mode
    mach.bus.usbhs.bus_reset_sent = true;
    mach.bus.usbhs.enumerated = true;
    mach.bus.usbhs.mis_st = 0x89;
    mach.bus.usbhs.int_fg = 0;

    // Configure EP1 ISO IN (512 bytes) and EP2 ISO OUT (512 bytes)
    let tx_dma = 0x2000_3000u32;
    let rx_dma = 0x2000_3800u32;
    for i in 0..512usize {
        mach.bus.sram[0x3000 + i] = (i & 0xFF) as u8;
    }
    mach.bus.write_u32(0x4000_9040, tx_dma); // EP1 TX DMA
    mach.bus.write_u32(0x4000_9028, rx_dma); // EP2 RX DMA
    mach.bus.write_u32(0x4000_9060, 512); // EP1 max len
    mach.bus.write_u32(0x4000_9064, 512); // EP2 max len
    mach.bus.write_u8(0x4000_9010, 0x02); // ep_tx_en: EP1
    mach.bus.write_u8(0x4000_9012, 0x04); // ep_rx_en: EP2
    mach.bus.write_u8(0x4000_90BC, 0x02); // ep_t_iso: EP1
    mach.bus.write_u8(0x4000_90BE, 0x04); // ep_r_iso: EP2

    // Arm EP1 ISO IN (512 bytes, T_RES = 0x02 ACK)
    mach.bus.write_u8(0x4000_90A0, 0x00); // EP1 T_LEN lo
    mach.bus.write_u8(0x4000_90A1, 0x02); // EP1 T_LEN hi = 512
    mach.bus.write_u8(0x4000_90A2, 0x02); // EP1 TX_CTRL = ACK

    // Stepping 1000 cycles (< 7800 microframe SOF) must NOT transmit ISO packet yet
    let prev_toggle = mach.bus.usbhs.in_xfer_toggle;
    mach.bus.step_peripherals(1000);
    assert!(mach.bus.usbhs.in_packets.is_empty());

    // Crossing the 7800-cycle SOF microframe fires EP1 ISO IN without flipping data toggle
    assert!(mach.bus.usbhs.next_event_cycles(false).is_some());
    mach.bus.step_peripherals(7000);
    assert_eq!(mach.bus.usbhs.in_packets.len(), 1);
    assert_eq!(mach.bus.usbhs.in_packets[0].ep, 1);
    assert!(mach.bus.usbhs.in_packets[0].is_in);
    assert_eq!(mach.bus.usbhs.in_packets[0].data.len(), 512);
    assert_eq!(mach.bus.usbhs.in_xfer_toggle, prev_toggle);
    assert_ne!(mach.bus.read_u8(0x4000_90A2) & 0x80, 0);

    // Clear EP1 DONE and arm EP2 ISO OUT (512 bytes)
    mach.bus.write_u8(0x4000_90A2, 0x00); // EP1 TX NAK + DONE=0
    let out_payload: Vec<u8> = (0..512).map(|i| (i ^ 0x5A) as u8).collect();
    mach.bus.usbhs.queue_out_packet(2, out_payload.clone());
    mach.bus.write_u8(0x4000_90A7, 0x02); // EP2 RX_CTRL = ACK

    mach.bus.step_peripherals(1000);
    assert_eq!(mach.bus.usbhs.in_packets.len(), 1); // waits for next SOF microframe
    mach.bus.step_peripherals(7000);
    assert_eq!(mach.bus.usbhs.in_packets.len(), 2);
    assert_eq!(mach.bus.usbhs.in_packets[1].ep, 2);
    assert!(!mach.bus.usbhs.in_packets[1].is_in);
    assert_eq!(mach.bus.sram[0x3800..0x3800 + 512], out_payload[..]);
    assert_ne!(mach.bus.read_u8(0x4000_90A7) & 0x80, 0);
}

#[test]
fn test_usbfs_isochronous_in_and_out_sof_paced() {
    let mut mach = Ch585Machine::new();
    mach.bus.write_u8(0x4000_800C, 0xC0); // EP1 RX_EN | TX_EN
    mach.bus.write_u32(0x4000_8014, 0x2000_4000); // EP1 DMA
    mach.bus.write_u8(
        0x4000_8000,
        RB_UC_DEV_PU_EN | RB_UC_INT_BUSY | RB_UC_DMA_EN,
    );
    mach.bus.write_u8(0x4000_8001, RB_UD_PD_DIS | RB_UD_PORT_EN);
    mach.bus.write_u8(0x4000_8006, 0xFF);
    mach.bus.usbfs.bus_reset_sent = true;
    mach.bus.usbfs.enumerated = true;
    mach.bus.usbfs.write_u8(0x06, RB_UIF_BUS_RST);

    // EP1 ISO IN using UEP_T_RES_TOUT (`0x01`) + AUTO_TOG set (must NOT flip T_TOG on ISO)
    mach.bus.sram[0x4040..0x4048].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8]);
    mach.bus.write_u8(0x4000_8024, 8); // EP1 T_LEN
    mach.bus
        .write_u8(0x4000_8026, RB_UEP_AUTO_TOG | UEP_T_RES_TOUT | 0x08); // T_RES=TOUT, R_RES=NAK

    // Before 1 ms SOF (62_400 cycles): no packet sent
    mach.bus.step_peripherals(10_000);
    assert!(mach.bus.usbfs.in_packets.is_empty());
    assert!(mach.bus.usbfs.next_event_cycles(false).is_some());

    // Cross 1 ms FS SOF -> sends ISO IN without flipping T_TOG
    mach.bus.step_peripherals(55_000);
    assert_eq!(mach.bus.usbfs.in_packets.len(), 1);
    assert_eq!(mach.bus.read_u8(0x4000_8007) & 0x3F, UIS_TOKEN_IN | 1);
    assert_eq!(mach.bus.read_u8(0x4000_8026) & RB_UEP_T_TOG, 0);
    mach.bus.write_u8(0x4000_8006, RB_UIF_TRANSFER);

    // EP1 ISO OUT using UEP_R_RES_TOUT (`0x04`)
    mach.bus
        .usbfs
        .queue_out_packet(1, vec![0xAA, 0xBB, 0xCC, 0xDD]);
    mach.bus
        .write_u8(0x4000_8026, RB_UEP_AUTO_TOG | UEP_R_RES_TOUT | 0x02); // T_RES=NAK, R_RES=TOUT

    mach.bus.step_peripherals(65_000);
    assert_eq!(mach.bus.usbfs.in_packets.len(), 2);
    assert_eq!(mach.bus.read_u8(0x4000_8007) & 0x3F, UIS_TOKEN_OUT | 1);
    assert_eq!(mach.bus.read_u8(0x4000_8008), 4);
    assert_eq!(mach.bus.sram[0x4000..0x4004], [0xAA, 0xBB, 0xCC, 0xDD]);
    assert_eq!(mach.bus.read_u8(0x4000_8026) & RB_UEP_R_TOG, 0);
}
