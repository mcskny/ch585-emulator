use ch585_core::bus::Bus;
use ch585_core::peripherals::irq;
use ch585_core::peripherals::usbhs::{UsbHostSpeed, UsbHostVirtualDev};
use ch585_core::soc::Ch585Machine;

const U2H_CFG: u32 = 0x4000_9100;
const U2H_INT_EN: u32 = 0x4000_9102;
const U2H_DEV_AD: u32 = 0x4000_9103;
const U2H_CONTROL: u32 = 0x4000_9104;
const U2H_INT_FLAG: u32 = 0x4000_9108;
const U2H_INT_ST: u32 = 0x4000_9109;
const U2H_FRAME: u32 = 0x4000_9114;
const U2H_TX_LEN: u32 = 0x4000_9118;
const U2H_RX_LEN: u32 = 0x4000_911C;
const U2H_RX_MAX_LEN: u32 = 0x4000_9120;
const U2H_RX_DMA: u32 = 0x4000_9124;
const U2H_TX_DMA: u32 = 0x4000_9128;
const U2H_PORT_CTRL: u32 = 0x4000_912C;
const U2H_PORT_CFG: u32 = 0x4000_9130;
const U2H_PORT_INT_EN: u32 = 0x4000_9132;
const U2H_PORT_ST: u32 = 0x4000_9134;
const U2H_PORT_CHG: u32 = 0x4000_9136;

fn init_idle_machine() -> Ch585Machine {
    let mut mach = Ch585Machine::new();
    // Configure 62.4 MHz PLL (312 MHz / 5) and `j .` at 0x0000_0000
    mach.bus.sys.clk_sys_cfg = 0x0105;
    mach.bus.flash[0..4].copy_from_slice(&0x0000_006Fu32.to_le_bytes());
    mach
}

#[test]
fn test_usbhs_host_port_connect_reset_and_irq38() {
    let mut mach = init_idle_machine();
    // Enable USB2 Host mode + port connect/reset interrupts
    mach.bus.write_u8(U2H_PORT_CFG, 0x01); // USBHS_UH_HOST_EN
    mach.bus.write_u8(U2H_PORT_INT_EN, 0x11); // PORT_RESET | PORT_CONNECT

    let dev = UsbHostVirtualDev::new_hs();
    mach.bus.usbhs.attach_host_device(dev);
    mach.run_us(5);

    let port_st = mach.bus.read_u16(U2H_PORT_ST);
    assert_ne!(port_st & 0x0001, 0, "PORT_CONNECT should be set");
    assert_eq!(
        port_st & 0x0600,
        UsbHostSpeed::High as u16,
        "Port speed should be High-Speed"
    );
    assert_ne!(
        mach.bus.read_u8(U2H_PORT_CHG) & 0x01,
        0,
        "PORT_CONNECT change flag should be set"
    );
    assert!(
        mach.bus.pfic.is_pending(irq::USB2_HOST),
        "IRQ 38 (USB2_HOST) should be asserted on port connect"
    );

    // Clear connect change and issue port reset
    mach.bus.write_u8(U2H_PORT_CHG, 0x01);
    mach.run_us(1);
    assert!(!mach.bus.pfic.is_pending(irq::USB2_HOST));

    mach.bus.write_u32(U2H_PORT_CTRL, 0x01); // USBHS_UH_SET_PORT_RESET
    mach.run_us(25); // > 1000 cycles at 62.4MHz

    let port_st_after = mach.bus.read_u16(U2H_PORT_ST);
    assert_eq!(port_st_after & 0x0010, 0, "PORT_RST should auto-clear");
    assert_ne!(port_st_after & 0x0002, 0, "PORT_EN should be set after reset");
    assert_ne!(
        mach.bus.read_u8(U2H_PORT_CHG) & 0x10,
        0,
        "PORT_RESET change flag should be set"
    );
    assert!(mach.bus.pfic.is_pending(irq::USB2_HOST));
}

#[test]
fn test_usbhs_host_control_enumeration_setup_in_and_set_address() {
    let mut mach = init_idle_machine();
    mach.bus.write_u8(U2H_PORT_CFG, 0x01);
    mach.bus.write_u8(U2H_CFG, 0x10); // USBHS_UH_DMA_EN
    mach.bus.write_u8(U2H_INT_EN, 0x10); // USBHS_UHIE_TRANSFER

    mach.bus.usbhs.attach_host_device(UsbHostVirtualDev::new_hs());
    mach.bus.write_u32(U2H_PORT_CTRL, 0x01);
    mach.run_us(25);
    mach.bus.write_u8(U2H_PORT_CHG, 0xFF);

    let tx_dma = 0x2000_1000u32;
    let rx_dma = 0x2000_1200u32;
    mach.bus.write_u32(U2H_TX_DMA, tx_dma);
    mach.bus.write_u32(U2H_RX_DMA, rx_dma);
    mach.bus.write_u16(U2H_RX_MAX_LEN, 64);

    // 1. GET_DESCRIPTOR (Device, 18 bytes) via PID_SETUP (0x0D)
    let get_dev_desc = [0x80u8, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0];
    mach.bus.sram[0x1000..0x1008].copy_from_slice(&get_dev_desc);
    mach.bus.write_u16(U2H_TX_LEN, 8);
    mach.bus.write_u8(U2H_DEV_AD, 0);
    mach.bus.write_u32(U2H_CONTROL, 0x01_0000 | 0x0D); // HOST_ACTION | PID_SETUP EP0
    mach.run_us(2);

    assert_ne!(mach.bus.read_u8(U2H_INT_FLAG) & 0x10, 0);
    assert_eq!(mach.bus.read_u8(U2H_INT_ST) & 0x0F, 0x02); // PID_ACK
    assert!(mach.bus.pfic.is_pending(irq::USB2_HOST));
    mach.bus.write_u8(U2H_INT_FLAG, 0x10);

    // 2. Read 18-byte descriptor via PID_IN (0x09)
    mach.bus.write_u32(U2H_CONTROL, 0x01_0000 | 0x09); // HOST_ACTION | PID_IN EP0
    mach.run_us(2);
    assert_eq!(mach.bus.read_u8(U2H_INT_ST) & 0x0F, 0x02);
    assert_eq!(mach.bus.read_u16(U2H_RX_LEN), 18);
    assert_eq!(mach.bus.sram[0x1200], 18);
    assert_eq!(mach.bus.sram[0x1201], 0x01); // Device Descriptor
    assert_eq!(&mach.bus.sram[0x1208..0x120C], &[0x86, 0x1A, 0x58, 0x58]);
    mach.bus.write_u8(U2H_INT_FLAG, 0x10);

    // 3. SET_ADDRESS = 5
    let set_addr = [0x00u8, 0x05, 5, 0x00, 0x00, 0x00, 0x00, 0x00];
    mach.bus.sram[0x1000..0x1008].copy_from_slice(&set_addr);
    mach.bus.write_u32(U2H_CONTROL, 0x01_0000 | 0x0D);
    mach.run_us(2);
    assert_eq!(mach.bus.read_u8(U2H_INT_ST) & 0x0F, 0x02);
    mach.bus.write_u8(U2H_INT_FLAG, 0x10);

    // Querying old address 0 should now time out (INT_ST == 0)
    mach.bus.write_u32(U2H_CONTROL, 0x01_0000 | 0x09);
    mach.run_us(2);
    assert_eq!(mach.bus.read_u8(U2H_INT_ST) & 0x0F, 0x00);
    mach.bus.write_u8(U2H_INT_FLAG, 0x10);

    // Querying new address 5 should ACK
    mach.bus.write_u8(U2H_DEV_AD, 5);
    mach.bus.write_u32(U2H_CONTROL, 0x01_0000 | 0x09);
    mach.run_us(2);
    assert_eq!(mach.bus.read_u8(U2H_INT_ST) & 0x0F, 0x02);
}

#[test]
fn test_usbhs_host_bulk_out_in_nak_stall_and_sof() {
    let mut mach = init_idle_machine();
    mach.bus.write_u8(U2H_PORT_CFG, 0x01);
    mach.bus.write_u8(U2H_CFG, 0x20 | 0x10); // SOF_EN | DMA_EN
    mach.bus.write_u32(U2H_FRAME, 0x0100_0000); // SOF_CNT_EN

    let mut dev = UsbHostVirtualDev::new_hs();
    dev.address = 3;
    dev.queue_in(1, vec![0xDE, 0xAD, 0xBE, 0xEF]);
    mach.bus.usbhs.attach_host_device(dev);
    mach.bus.usbhs.u2h_port_st |= 0x02; // PORT_EN
    mach.bus.write_u8(U2H_DEV_AD, 3);

    mach.bus.write_u32(U2H_TX_DMA, 0x2000_2000);
    mach.bus.write_u32(U2H_RX_DMA, 0x2000_2200);
    mach.bus.write_u16(U2H_RX_MAX_LEN, 512);

    // Bulk OUT to EP2
    mach.bus.sram[0x2000..0x2004].copy_from_slice(b"PING");
    mach.bus.write_u16(U2H_TX_LEN, 4);
    mach.bus.write_u32(U2H_CONTROL, 0x01_0000 | (2 << 4) | 0x01); // PID_OUT EP2
    mach.run_us(2);
    assert_eq!(mach.bus.read_u8(U2H_INT_ST) & 0x0F, 0x02);
    assert_eq!(
        mach.bus.usbhs.host_device.as_ref().unwrap().ep_out_log[2],
        vec![b"PING".to_vec()]
    );

    // Bulk IN from EP1 (queued packet)
    mach.bus.write_u32(U2H_CONTROL, 0x01_0000 | (1 << 4) | 0x09); // PID_IN EP1
    mach.run_us(2);
    assert_eq!(mach.bus.read_u8(U2H_INT_ST) & 0x0F, 0x02);
    assert_eq!(mach.bus.read_u16(U2H_RX_LEN), 4);
    assert_eq!(&mach.bus.sram[0x2200..0x2204], &[0xDE, 0xAD, 0xBE, 0xEF]);

    // Second IN from EP1 (queue empty -> NAK 0x0A)
    mach.bus.write_u32(U2H_CONTROL, 0x01_0000 | (1 << 4) | 0x09);
    mach.run_us(2);
    assert_eq!(mach.bus.read_u8(U2H_INT_ST) & 0x0F, 0x0A);

    // STALL on EP1 -> STALL 0x0E
    mach.bus.usbhs.host_device.as_mut().unwrap().stall_ep_mask = 1 << 1;
    mach.bus.write_u32(U2H_CONTROL, 0x01_0000 | (1 << 4) | 0x09);
    mach.run_us(2);
    assert_eq!(mach.bus.read_u8(U2H_INT_ST) & 0x0F, 0x0E);

    // Advance 1 ms (8 HS microframes @ 125us each) and verify frame counter + SOF_ACT
    mach.bus.write_u8(U2H_INT_FLAG, 0xFF);
    mach.run_us(1000);
    assert_ne!(mach.bus.read_u8(U2H_INT_FLAG) & 0x20, 0, "USBHS_UHIF_SOF_ACT should be set");
    let frame_reg = mach.bus.read_u32(U2H_FRAME);
    assert!((frame_reg & 0x07FF) >= 1, "Frame counter should advance after 1ms: {frame_reg:#x}");
}
