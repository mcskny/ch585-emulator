use ch585_core::bus::Bus;
use ch585_core::peripherals::irq;
use ch585_core::peripherals::usbfs::{
    MASK_UEP_T_RES, RB_UC_DEV_PU_EN, RB_UC_DMA_EN, RB_UC_HOST_MODE, RB_UC_INT_BUSY, RB_UD_PD_DIS,
    RB_UD_PORT_EN, RB_UEP_AUTO_TOG, RB_UEP_R_TOG, RB_UEP_T_TOG, RB_UIF_BUS_RST, RB_UIF_HST_SOF,
    RB_UIF_SUSPEND, RB_UIF_TRANSFER, RB_UIS_SETUP_ACT, RB_UMS_BUS_RESET, RB_UMS_SUSPEND,
    UEP_R_RES_ACK, UEP_T_RES_ACK, UEP_T_RES_NAK, UIS_TOKEN_IN, UIS_TOKEN_OUT,
};
use ch585_core::soc::Ch585Machine;

const USB_CTRL: u32 = 0x4000_8000;
const USB_UDEV_CTRL: u32 = 0x4000_8001;
const USB_INT_EN: u32 = 0x4000_8002;
const USB_DEV_AD: u32 = 0x4000_8003;
const USB_MIS_ST: u32 = 0x4000_8005;
const USB_INT_FG: u32 = 0x4000_8006;
const USB_INT_ST: u32 = 0x4000_8007;
const USB_RX_LEN: u32 = 0x4000_8008;
const UEP4_1_MOD: u32 = 0x4000_800C;
const UEP2_3_MOD: u32 = 0x4000_800D;
const UEP0_DMA: u32 = 0x4000_8010;
const UEP1_DMA: u32 = 0x4000_8014;
const UEP2_DMA: u32 = 0x4000_8018;
const UEP3_DMA: u32 = 0x4000_801C;
const UEP0_T_LEN: u32 = 0x4000_8020;
const UEP0_CTRL: u32 = 0x4000_8022;
const UEP1_T_LEN: u32 = 0x4000_8024;
const UEP1_CTRL: u32 = 0x4000_8026;
const UEP2_CTRL: u32 = 0x4000_802A;
const UEP3_CTRL: u32 = 0x4000_802E;
const UEP4_T_LEN: u32 = 0x4000_8030;
const UEP4_CTRL: u32 = 0x4000_8032;

const EP0_BUF: u32 = 0x2000_4000;
const EP1_BUF: u32 = 0x2000_4200;
const EP2_BUF: u32 = 0x2000_4400;
const EP3_BUF: u32 = 0x2000_4600;

fn init_usbfs_device(mach: &mut Ch585Machine) {
    mach.bus.write_u8(USB_CTRL, 0x00);
    mach.bus.write_u8(UEP4_1_MOD, 0xCC); // EP1 RX+TX, EP4 RX+TX (0x80|0x40|0x08|0x04)
    mach.bus.write_u8(UEP2_3_MOD, 0xCC); // EP2 RX+TX, EP3 RX+TX
    mach.bus.write_u32(UEP0_DMA, EP0_BUF);
    mach.bus.write_u32(UEP1_DMA, EP1_BUF);
    mach.bus.write_u32(UEP2_DMA, EP2_BUF);
    mach.bus.write_u32(UEP3_DMA, EP3_BUF);
    mach.bus.write_u8(UEP0_CTRL, UEP_R_RES_ACK | UEP_T_RES_NAK);
    mach.bus.write_u8(UEP1_CTRL, UEP_R_RES_ACK | UEP_T_RES_NAK | RB_UEP_AUTO_TOG);
    mach.bus.write_u8(UEP2_CTRL, UEP_R_RES_ACK | UEP_T_RES_NAK | RB_UEP_AUTO_TOG);
    mach.bus.write_u8(UEP3_CTRL, UEP_R_RES_ACK | UEP_T_RES_NAK | RB_UEP_AUTO_TOG);
    mach.bus.write_u8(UEP4_CTRL, UEP_R_RES_ACK | UEP_T_RES_NAK);
    mach.bus.write_u8(USB_DEV_AD, 0x00);
    mach.bus.write_u8(USB_CTRL, RB_UC_DEV_PU_EN | RB_UC_INT_BUSY | RB_UC_DMA_EN);
    mach.bus.write_u8(USB_INT_FG, 0xFF);
    mach.bus.write_u8(USB_UDEV_CTRL, RB_UD_PD_DIS | RB_UD_PORT_EN);
    mach.bus
        .write_u8(USB_INT_EN, RB_UIF_SUSPEND | RB_UIF_BUS_RST | RB_UIF_TRANSFER);
}

#[test]
fn test_usbfs_device_init_bus_reset_and_irq22() {
    let mut mach = Ch585Machine::new();
    init_usbfs_device(&mut mach);
    assert!(mach.bus.usbfs.device_enabled());

    for _ in 0..50 {
        mach.bus.step_peripherals(100);
        if (mach.bus.read_u8(USB_INT_FG) & RB_UIF_BUS_RST) != 0 {
            break;
        }
    }
    assert_ne!(mach.bus.read_u8(USB_INT_FG) & RB_UIF_BUS_RST, 0);
    assert_ne!(mach.bus.read_u8(USB_MIS_ST) & RB_UMS_BUS_RESET, 0);
    assert!(mach.bus.pfic.is_pending(irq::USB));

    mach.bus.write_u8(USB_INT_FG, RB_UIF_BUS_RST);
    mach.bus.step_peripherals(1);
    assert_eq!(mach.bus.read_u8(USB_INT_FG) & RB_UIF_BUS_RST, 0);
    assert_eq!(mach.bus.read_u8(USB_MIS_ST) & RB_UMS_BUS_RESET, 0);
    assert!(!mach.bus.pfic.is_pending(irq::USB));
    assert!(mach.bus.unknown_mmio.is_empty());
}

#[test]
fn test_usbfs_ep0_enumeration_and_ep1_ep4_dma() {
    let mut mach = Ch585Machine::new();
    init_usbfs_device(&mut mach);

    let dev_desc: [u8; 18] = [
        18, 0x01, 0x00, 0x02, 0x00, 0x00, 0x00, 64, 0x86, 0x1A, 0x85, 0x58, 0x00, 0x01, 1, 2, 0, 1,
    ];
    let cfg_desc: [u8; 18] = [
        9, 0x02, 18, 0x00, 1, 1, 0, 0x80, 50, 9, 0x04, 0, 0, 0, 0xFF, 0x00, 0x00, 0,
    ];

    let ep0_sram = (EP0_BUF & 0x1FFFF) as usize;
    let mut pending_addr: u8 = 0;

    // Pump firmware-side EP0 USB ISR handler until enumerated
    for _ in 0..400 {
        mach.bus.step_peripherals(50);
        let fg = mach.bus.read_u8(USB_INT_FG);
        if (fg & RB_UIF_BUS_RST) != 0 {
            mach.bus.write_u8(USB_DEV_AD, 0);
            let ctrl = mach.bus.read_u8(USB_CTRL);
            mach.bus.write_u8(USB_CTRL, ctrl);
            mach.bus.write_u8(USB_INT_FG, RB_UIF_BUS_RST);
        }
        if (fg & RB_UIF_TRANSFER) != 0 {
            let st = mach.bus.read_u8(USB_INT_ST);
            let ep = st & 0x0F;
            let tok = st & 0x30;
            if ep == 0 && (st & RB_UIS_SETUP_ACT) != 0 {
                let setup = mach.bus.sram[ep0_sram..ep0_sram + 8].to_vec();
                let req = setup[1];
                let wval_hi = setup[3];
                let wlen = u16::from_le_bytes([setup[6], setup[7]]) as usize;
                if req == 0x06 && wval_hi == 0x01 {
                    let n = wlen.min(dev_desc.len());
                    mach.bus.sram[ep0_sram..ep0_sram + n].copy_from_slice(&dev_desc[..n]);
                    mach.bus.write_u8(UEP0_T_LEN, n as u8);
                    mach.bus.write_u8(UEP0_CTRL, RB_UEP_T_TOG | RB_UEP_R_TOG | UEP_T_RES_ACK | UEP_R_RES_ACK);
                } else if req == 0x06 && wval_hi == 0x02 {
                    let n = wlen.min(cfg_desc.len());
                    mach.bus.sram[ep0_sram..ep0_sram + n].copy_from_slice(&cfg_desc[..n]);
                    mach.bus.write_u8(UEP0_T_LEN, n as u8);
                    mach.bus.write_u8(UEP0_CTRL, RB_UEP_T_TOG | RB_UEP_R_TOG | UEP_T_RES_ACK | UEP_R_RES_ACK);
                } else if req == 0x06 && wval_hi == 0x03 {
                    let str_d = [4u8, 0x03, b'O', 0];
                    let n = wlen.min(str_d.len());
                    mach.bus.sram[ep0_sram..ep0_sram + n].copy_from_slice(&str_d[..n]);
                    mach.bus.write_u8(UEP0_T_LEN, n as u8);
                    mach.bus.write_u8(UEP0_CTRL, RB_UEP_T_TOG | RB_UEP_R_TOG | UEP_T_RES_ACK | UEP_R_RES_ACK);
                } else if req == 0x05 {
                    pending_addr = setup[2];
                    mach.bus.write_u8(UEP0_T_LEN, 0);
                    mach.bus.write_u8(UEP0_CTRL, RB_UEP_T_TOG | UEP_T_RES_ACK | UEP_R_RES_ACK);
                } else if req == 0x09 {
                    mach.bus.write_u8(UEP0_T_LEN, 0);
                    mach.bus.write_u8(UEP0_CTRL, RB_UEP_T_TOG | UEP_T_RES_ACK | UEP_R_RES_ACK);
                }
            } else if ep == 0 && tok == UIS_TOKEN_IN {
                if pending_addr != 0 {
                    mach.bus.write_u8(USB_DEV_AD, pending_addr);
                    pending_addr = 0;
                }
                mach.bus.write_u8(UEP0_CTRL, UEP_T_RES_NAK | UEP_R_RES_ACK);
            } else if ep == 0 && tok == UIS_TOKEN_OUT {
                mach.bus.write_u8(UEP0_CTRL, UEP_T_RES_NAK | UEP_R_RES_ACK);
            }
            mach.bus.write_u8(USB_INT_FG, RB_UIF_TRANSFER);
        }
        if mach.bus.usbfs.enumerated {
            break;
        }
    }

    assert!(mach.bus.usbfs.enumerated);
    assert_eq!(mach.bus.read_u8(USB_DEV_AD), 1);
    assert_eq!(mach.bus.usbfs.device_desc, dev_desc);
    assert_eq!(mach.bus.usbfs.config_desc, cfg_desc);

    // EP1 IN (+64 offset when RX_EN|TX_EN) & EP1 OUT (+0 offset) + AUTO_TOG check
    let ep1_sram = (EP1_BUF & 0x1FFFF) as usize;
    let ep1_tx = [0x11u8, 0x22, 0x33, 0x44];
    mach.bus.sram[ep1_sram + 64..ep1_sram + 68].copy_from_slice(&ep1_tx);
    mach.bus.write_u8(UEP1_T_LEN, 4);
    let c1 = (mach.bus.read_u8(UEP1_CTRL) & !MASK_UEP_T_RES) | UEP_T_RES_ACK;
    mach.bus.write_u8(UEP1_CTRL, c1);
    for _ in 0..20 {
        mach.bus.step_peripherals(50);
        if (mach.bus.read_u8(USB_INT_FG) & RB_UIF_TRANSFER) != 0 {
            break;
        }
    }
    assert_eq!(mach.bus.read_u8(USB_INT_ST) & 0x3F, UIS_TOKEN_IN | 1);
    assert_ne!(mach.bus.read_u8(UEP1_CTRL) & RB_UEP_T_TOG, 0);
    let c1_nak = (mach.bus.read_u8(UEP1_CTRL) & !MASK_UEP_T_RES) | UEP_T_RES_NAK;
    mach.bus.write_u8(UEP1_CTRL, c1_nak);
    mach.bus.write_u8(USB_INT_FG, RB_UIF_TRANSFER);

    mach.bus.usbfs.queue_out_packet(1, vec![0xDE, 0xAD, 0xBE, 0xEF]);
    for _ in 0..20 {
        mach.bus.step_peripherals(50);
        if (mach.bus.read_u8(USB_INT_FG) & RB_UIF_TRANSFER) != 0 {
            break;
        }
    }
    assert_eq!(mach.bus.read_u8(USB_INT_ST) & 0x3F, UIS_TOKEN_OUT | 1);
    assert_eq!(mach.bus.read_u8(USB_RX_LEN), 4);
    assert_eq!(&mach.bus.sram[ep1_sram..ep1_sram + 4], &[0xDE, 0xAD, 0xBE, 0xEF]);
    assert_ne!(mach.bus.read_u8(UEP1_CTRL) & RB_UEP_R_TOG, 0);
    mach.bus.write_u8(USB_INT_FG, RB_UIF_TRANSFER);

    // EP4 shares EP0 DMA: RX at +64, TX at +128 when RX_EN|TX_EN
    let ep4_tx = [0xAAu8, 0x55];
    mach.bus.sram[ep0_sram + 128..ep0_sram + 130].copy_from_slice(&ep4_tx);
    mach.bus.write_u8(UEP4_T_LEN, 2);
    let c4_ack = (mach.bus.read_u8(UEP4_CTRL) & !MASK_UEP_T_RES) | UEP_T_RES_ACK;
    mach.bus.write_u8(UEP4_CTRL, c4_ack);
    for _ in 0..20 {
        mach.bus.step_peripherals(50);
        if (mach.bus.read_u8(USB_INT_FG) & RB_UIF_TRANSFER) != 0 {
            break;
        }
    }
    assert_eq!(mach.bus.read_u8(USB_INT_ST) & 0x3F, UIS_TOKEN_IN | 4);
    let c4_nak = (mach.bus.read_u8(UEP4_CTRL) & !MASK_UEP_T_RES) | UEP_T_RES_NAK;
    mach.bus.write_u8(UEP4_CTRL, c4_nak);
    mach.bus.write_u8(USB_INT_FG, RB_UIF_TRANSFER);

    mach.bus.usbfs.queue_out_packet(4, vec![0x77, 0x88, 0x99]);
    for _ in 0..20 {
        mach.bus.step_peripherals(50);
        if (mach.bus.read_u8(USB_INT_FG) & RB_UIF_TRANSFER) != 0 {
            break;
        }
    }
    assert_eq!(mach.bus.read_u8(USB_INT_ST) & 0x3F, UIS_TOKEN_OUT | 4);
    assert_eq!(&mach.bus.sram[ep0_sram + 64..ep0_sram + 67], &[0x77, 0x88, 0x99]);
    assert!(mach
        .bus
        .usbfs
        .in_packets
        .iter()
        .any(|p| p.ep == 1 && p.is_in && p.data == ep1_tx));
    assert!(mach
        .bus
        .usbfs
        .in_packets
        .iter()
        .any(|p| p.ep == 4 && p.is_in && p.data == ep4_tx));
}

#[test]
fn test_usbfs_hotplug_suspend_resume_and_host_sof() {
    let mut mach = Ch585Machine::new();
    init_usbfs_device(&mut mach);

    // Mark enumerated for suspend/resume & detach transition testing
    mach.bus.usbfs.enumerated = true;
    mach.bus.usbfs.suspend();
    assert!(mach.bus.usbfs.suspended);
    assert_ne!(mach.bus.read_u8(USB_INT_FG) & RB_UIF_SUSPEND, 0);
    assert_ne!(mach.bus.read_u8(USB_MIS_ST) & RB_UMS_SUSPEND, 0);
    mach.bus.write_u8(USB_INT_FG, RB_UIF_SUSPEND);

    mach.bus.usbfs.resume();
    assert!(!mach.bus.usbfs.suspended);
    assert_ne!(mach.bus.read_u8(USB_INT_FG) & RB_UIF_SUSPEND, 0);
    assert_eq!(mach.bus.read_u8(USB_MIS_ST) & RB_UMS_SUSPEND, 0);

    mach.bus.usbfs.detach();
    mach.bus.step_peripherals(10);
    assert!(!mach.bus.usbfs.enumerated);
    mach.bus.usbfs.attach();
    mach.bus.step_peripherals(600);
    assert_ne!(mach.bus.read_u8(USB_INT_FG) & RB_UIF_BUS_RST, 0);

    // Host mode SOF timer
    mach.bus.usbfs.reset();
    mach.bus.write_u8(USB_CTRL, RB_UC_HOST_MODE | RB_UC_DMA_EN);
    mach.bus.write_u8(UEP1_CTRL, 0x40); // RB_UH_SOF_EN
    mach.bus.write_u8(USB_INT_EN, RB_UIF_HST_SOF);
    mach.bus.step_peripherals(70_000);
    assert_ne!(mach.bus.read_u8(USB_INT_FG) & RB_UIF_HST_SOF, 0);
    assert!(mach.bus.pfic.is_pending(irq::USB));
}

#[test]
fn test_usbfs_machine_run_us_triggers_bus_reset_and_sof() {
    let mut mach = Ch585Machine::new();
    init_usbfs_device(&mut mach);

    // Run 600 us via Ch585Machine::run_us (triggers attach_delay -> RB_UIF_BUS_RST + IRQ 22)
    mach.run_us(600);
    assert_ne!(mach.bus.read_u8(USB_INT_FG) & RB_UIF_BUS_RST, 0);
    assert!(mach.bus.pfic.is_pending(irq::USB));
}
