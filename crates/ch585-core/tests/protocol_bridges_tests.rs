use std::collections::HashMap;

use ch585_core::bus::Bus;
use ch585_core::cluster::MultiChipCluster;
use ch585_core::peripherals::nfc::NfcTag;
use ch585_core::soc::Ch585Machine;

fn write_word(buf: &mut [u8], addr: usize, val: u32) {
    buf[addr..addr + 4].copy_from_slice(&val.to_le_bytes());
}

#[test]
fn test_nfca_elf_symbol_bridge_init_communicate_and_callback() {
    let mut mach = Ch585Machine::new();
    mach.bus.nfc.attach_tag(NfcTag::new([0x04, 0x11, 0x22, 0x33]));

    // Register synthetic NFCA ELF symbol addresses
    let mut syms = HashMap::new();
    syms.insert("nfca_pcd_lib_init".to_string(), 0x0000_0100);
    syms.insert("nfca_pcd_lib_start".to_string(), 0x0000_0110);
    syms.insert("nfca_pcd_communicate".to_string(), 0x0000_0120);
    syms.insert("nfca_pcd_get_communicate_status".to_string(), 0x0000_0130);
    syms.insert("nfca_pcd_get_recv_data_len".to_string(), 0x0000_0140);
    mach.bus.ble.resolve_symbols(&syms);

    // Prepare nfca_pcd_config_t in SRAM at 0x2000_0400:
    // +0: pcd_end_cb = 0x0000_0200
    // +8: send_buf   = 0x2000_0500
    // +12: recv_buf  = 0x2000_0600
    // +24: recv_buf_size = 64
    write_word(&mut mach.bus.sram, 0x0400, 0x0000_0200);
    write_word(&mut mach.bus.sram, 0x0408, 0x2000_0500);
    write_word(&mut mach.bus.sram, 0x040C, 0x2000_0600);
    mach.bus.sram[0x0418..0x041A].copy_from_slice(&64u16.to_le_bytes());

    // Put REQA (0x26) in send_buf
    mach.bus.sram[0x0500] = 0x26;

    // Callback at 0x0000_0200: `lui t0, 0x20000; addi t1, x0, 99; sw t1, 0x700(t0); ret`
    write_word(&mut mach.bus.flash, 0x0200, 0x2000_02B7); // lui t0(x5), 0x20000
    write_word(&mut mach.bus.flash, 0x0204, 0x0630_0313); // addi t1(x6), x0, 99
    write_word(&mut mach.bus.flash, 0x0208, 0x7062_A023); // sw t1(x6), 0x700(t0/x5)
    write_word(&mut mach.bus.flash, 0x020C, 0x0000_8067); // ret

    // Helper: invoke hooked symbol at `pc` with `a0` and `ra = 0x0000_0000` (`j .`)
    write_word(&mut mach.bus.flash, 0x0000, 0x0000_006F); // j .

    // 1. nfca_pcd_lib_init(0x2000_0400)
    mach.cpu.pc = 0x0000_0100;
    mach.cpu.regs[1] = 0x0000_0000;
    mach.cpu.regs[10] = 0x2000_0400;
    mach.step();
    assert_eq!(mach.cpu.regs[10], 0);
    assert_eq!(mach.bus.nfc.pcd_end_cb, 0x0000_0200);

    // 2. nfca_pcd_lib_start()
    mach.cpu.pc = 0x0000_0110;
    mach.cpu.regs[1] = 0x0000_0000;
    mach.step();
    assert!(mach.bus.nfc.field_on);

    // 3. nfca_pcd_communicate(7, 1, 0) -> REQA (7 bits -> 1 byte)
    mach.cpu.pc = 0x0000_0120;
    mach.cpu.regs[1] = 0x0000_0000;
    mach.cpu.regs[10] = 7;
    mach.step();
    assert_eq!(mach.bus.nfc.pcd_status, 5); // NFCA_PCD_CONTROLLER_STATE_DONE
    assert_eq!(mach.bus.nfc.pcd_recv_bytes, 2);
    assert_eq!(&mach.bus.sram[0x0600..0x0602], &[0x44, 0x00]);

    // 4. Dispatch queued pcd_end_cb trampoline and verify SRAM[0x0700] == 99
    assert!(mach.dispatch_pending_ble_callback());
    mach.run_cycles(20);
    assert_eq!(mach.bus.sram[0x0700], 99);
}

#[test]
fn test_multichip_usb_host_to_device_setup_in_out() {
    let mut cluster = MultiChipCluster::new();
    cluster.quantum_us = 10;
    for i in 0..2 {
        let mut m = Ch585Machine::new();
        m.bus.sys.clk_sys_cfg = 0x0105; // 62.4 MHz
        write_word(&mut m.bus.flash, 0, 0x0000_006F);
        cluster.add_chip(format!("usb-{i}"), m);
    }

    cluster.connect_usb(0, 1);

    // Enable Host on chip 0 and Device on chip 1
    cluster.chip_mut(0).bus.write_u8(0x4000_9130, 0x01); // R8_U2H_PORT_CFG = HOST_EN
    cluster.chip_mut(1).bus.write_u8(0x4000_9200, 0x04); // R8_USBHS_PLL_CTRL = USBHS_PLL_EN
    cluster.chip_mut(1).bus.write_u8(0x4000_9000, 0x28); // R8_USB_CTRL = DEV_PU_EN | PHY_SUSPENDM
    cluster.chip_mut(1).bus.write_u8(0x4000_9001, 0x05); // R8_USB_BASE_MODE = DEV_EN | HS

    // Arm EP0/EP1 DMA on Device (chip 1)
    cluster.chip_mut(1).bus.write_u32(0x4000_9020, 0x2000_0800); // EP0_DMA
    cluster.chip_mut(1).bus.write_u32(0x4000_9040, 0x2000_0900); // EP1_TX_DMA
    cluster.chip_mut(1).bus.write_u32(0x4000_9024, 0x2000_0A00); // EP1_RX_DMA
    cluster.chip_mut(1).bus.write_u16(0x4000_9010, 0x0003); // EP0+EP1 TX EN
    cluster.chip_mut(1).bus.write_u16(0x4000_9012, 0x0003); // EP0+EP1 RX EN

    cluster.run_us(20);
    assert_ne!(
        cluster.chip_mut(0).bus.read_u16(0x4000_9134) & 0x0001,
        0,
        "Host should see device connect"
    );

    // Issue port reset from host (chip 0) -> device (chip 1) sees BUS_RST
    cluster.chip_mut(0).bus.write_u32(0x4000_912C, 0x01); // SET_PORT_RESET
    cluster.run_us(30);
    assert_ne!(cluster.chip(1).bus.usbhs.int_fg & 0x01, 0, "Device should receive BUS_RST");
    cluster.chip_mut(1).bus.write_u8(0x4000_9008, 0x41); // clear BUS_RST | LINK_RDY

    // Host sends SETUP packet to Device EP0
    let setup = [0x80u8, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00];
    cluster.chip_mut(0).bus.sram[0x1000..0x1008].copy_from_slice(&setup);
    cluster.chip_mut(0).bus.write_u32(0x4000_9128, 0x2000_1000); // U2H_TX_DMA
    cluster.chip_mut(0).bus.write_u32(0x4000_9124, 0x2000_1100); // U2H_RX_DMA
    cluster.chip_mut(0).bus.write_u16(0x4000_9120, 64); // U2H_RX_MAX_LEN
    cluster.chip_mut(0).bus.write_u32(0x4000_9104, 0x01_0000 | 0x0D); // PID_SETUP EP0
    cluster.run_us(20);

    assert_eq!(cluster.chip_mut(0).bus.read_u8(0x4000_9109) & 0x0F, 0x02); // PID_ACK
    assert_eq!(&cluster.chip(1).bus.sram[0x0800..0x0808], &setup);

    // Device arms EP1 IN with b"HELLO" and Host reads it via PID_IN EP1
    cluster.chip_mut(1).bus.sram[0x0900..0x0905].copy_from_slice(b"HELLO");
    cluster.chip_mut(1).bus.usbhs.ep_t_len[1] = 5;
    cluster.chip_mut(1).bus.usbhs.ep_tx_ctrl[1] = 0x02; // ACK armed
    cluster.chip_mut(0).bus.write_u32(0x4000_9104, 0x01_0000 | (1 << 4) | 0x09); // PID_IN EP1
    cluster.run_us(20);

    assert_eq!(cluster.chip_mut(0).bus.read_u8(0x4000_9109) & 0x0F, 0x02);
    assert_eq!(cluster.chip_mut(0).bus.read_u16(0x4000_911C), 5);
    assert_eq!(&cluster.chip(0).bus.sram[0x1100..0x1105], b"HELLO");

    // Device arms EP1 OUT and Host sends b"WORLD" via PID_OUT EP1
    cluster.chip_mut(1).bus.usbhs.ep_rx_ctrl[1] = 0x02; // ACK armed
    cluster.chip_mut(0).bus.sram[0x1000..0x1005].copy_from_slice(b"WORLD");
    cluster.chip_mut(0).bus.write_u16(0x4000_9118, 5);
    cluster.chip_mut(0).bus.write_u32(0x4000_9104, 0x01_0000 | (1 << 4) | 0x01); // PID_OUT EP1
    cluster.run_us(20);

    assert_eq!(cluster.chip_mut(0).bus.read_u8(0x4000_9109) & 0x0F, 0x02);
    assert_eq!(cluster.chip(1).bus.usbhs.ep_rx_len[1], 5);
    assert_eq!(&cluster.chip(1).bus.sram[0x0A00..0x0A05], b"WORLD");
}

#[test]
fn test_multichip_spi_master_to_slave_full_duplex() {
    let mut cluster = MultiChipCluster::new();
    cluster.quantum_us = 10;
    for i in 0..2 {
        let mut m = Ch585Machine::new();
        write_word(&mut m.bus.flash, 0, 0x0000_006F);
        cluster.add_chip(format!("spi-{i}"), m);
    }

    // Configure chip 1 SPI0 as Slave (RB_SPI_MODE_SLAVE = 0x01) and preload MISO FIFO
    cluster.chip_mut(1).bus.write_u8(0x4000_4000, 0x01);
    cluster.chip_mut(1).bus.write_u8(0x4000_4010, 0x91);
    cluster.chip_mut(1).bus.write_u8(0x4000_4010, 0x92);

    // Single wire from Master (chip 0) to Slave (chip 1) provides full-duplex MOSI/MISO
    cluster.connect_spi(0, 0, 1, 0);

    cluster.chip_mut(0).bus.write_u8(0x4000_4004, 0xA1);
    cluster.chip_mut(0).bus.write_u8(0x4000_4004, 0xA2);

    cluster.run_us(20);

    let slave_rx: Vec<u8> = cluster.chip(1).bus.spis[0].rx_feed.iter().copied().collect();
    let master_rx: Vec<u8> = cluster.chip(0).bus.spis[0].rx_feed.iter().copied().collect();
    assert_eq!(slave_rx, vec![0xA1, 0xA2]);
    assert_eq!(master_rx, vec![0x91, 0x92]);
    assert_ne!(cluster.chip(1).bus.spis[0].int_flag & 0x02, 0);
}

#[test]
fn test_uart_rts_cts_auto_flow_control_and_msr_rz() {
    let mut mach = Ch585Machine::new();
    write_word(&mut mach.bus.flash, 0, 0x0000_006F);

    // Enable UART0 MCR: RB_MCR_RTS (0x02) | RB_MCR_AU_FLOW_EN (0x20)
    mach.bus.write_u8(0x4000_3000, 0x22);
    assert!(mach.bus.uarts[0].rts_asserted());

    // CTS is initially deasserted -> TX must pause
    mach.bus.write_u8(0x4000_3008, b'X');
    mach.run_us(50);
    assert!(mach.bus.uarts[0].tx_log.is_empty(), "TX should pause while CTS is low");

    // Assert CTS -> RB_MSR_CTS (0x10) | RB_MSR_CTS_CHG (0x01), TX drains
    mach.bus.uarts[0].set_cts(true);
    let msr1 = mach.bus.read_u8(0x4000_3006);
    assert_eq!(msr1 & 0x11, 0x11);
    let msr2 = mach.bus.read_u8(0x4000_3006);
    assert_eq!(msr2 & 0x11, 0x10, "RB_MSR_CTS_CHG must auto-clear (RZ) on read");

    mach.run_us(50);
    assert_eq!(mach.bus.uarts[0].tx_log, b"X");

    // Fill RX FIFO to 7 bytes -> RTS auto-deasserts under AU_FLOW_EN
    mach.bus.uarts[0].inject_rx(b"1234567");
    assert!(!mach.bus.uarts[0].rts_asserted());
}
