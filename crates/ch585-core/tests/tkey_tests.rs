use ch585_core::bus::Bus;
use ch585_core::peripherals::irq;
use ch585_core::soc::Ch585Machine;

const R8_TKEY_COUNT: u32 = 0x4000_1054;
const R8_TKEY_CONVERT: u32 = 0x4000_1056;
const R8_TKEY_CFG: u32 = 0x4000_1057;
const R8_ADC_CHANNEL: u32 = 0x4000_1058;
const R8_ADC_CFG: u32 = 0x4000_1059;
const R16_ADC_DATA: u32 = 0x4000_105C;
const R8_ADC_INT_FLAG: u32 = 0x4000_105E;
const R8_ADC_CTRL_DMA: u32 = 0x4000_1061;
const R8_ADC_DMA_IF: u32 = 0x4000_1062;
const R32_ADC_DMA_BEG: u32 = 0x4000_1068;
const R32_ADC_DMA_END: u32 = 0x4000_106C;
const R32_ADC_SCAN_CFG1: u32 = 0x4000_1070;
const R32_ADC_SCAN_CFG2: u32 = 0x4000_1074;
const R32_TKEY_SEL: u32 = 0x4000_107C;

fn measure_tkey(mach: &mut Ch585Machine, ch: u8, charg: u8, disch: u8) -> u16 {
    mach.bus.write_u8(R8_ADC_CHANNEL, ch);
    mach.bus.write_u8(R8_TKEY_COUNT, (disch << 5) | (charg & 0x1F));
    mach.bus.write_u8(R8_TKEY_CONVERT, 0x01);
    for _ in 0..20 {
        mach.bus.step_peripherals(32);
        if (mach.bus.read_u8(R8_TKEY_CONVERT) & 0x01) == 0 {
            break;
        }
    }
    assert_eq!(mach.bus.read_u8(R8_TKEY_CONVERT) & 0x01, 0);
    mach.bus.read_u16(R16_ADC_DATA) & 0x0FFF
}

#[test]
fn test_tkey_baseline_vs_touch_current_charge_and_shielding() {
    let mut mach = Ch585Machine::new();
    // Same setup as TouchKey_ChSampInit(): 0 dB PGA (ga=2), RB_ADC_POWER_ON | BUF_EN
    mach.bus.write_u8(R8_ADC_CFG, 0x01 | 0x02 | (2 << 4));
    // PWR_ON=1, normal 100% current
    mach.bus.write_u8(R8_TKEY_CFG, 0x01);

    let baseline = measure_tkey(&mut mach, 2, 10, 2);
    assert!(baseline > 1500, "unexpected low baseline: {baseline}");
    assert_ne!(mach.bus.read_u8(R8_ADC_INT_FLAG) & 0x80, 0);
    assert!(mach.bus.pfic.is_pending(irq::ADC));

    // Finger touch (+10 pF) increases capacitance -> lower voltage after fixed charge time -> lower ADC count
    mach.set_touch_pressed(2, true);
    let touched = measure_tkey(&mut mach, 2, 10, 2);
    assert!(
        touched + 400 < baseline,
        "expected touch ({touched}) well below baseline ({baseline})"
    );

    // 60% current (RB_TKEY_CURRENT = 0x02) reduces voltage further
    mach.set_touch_pressed(2, false);
    mach.bus.write_u8(R8_TKEY_CFG, 0x01 | 0x02);
    let cur60 = measure_tkey(&mut mach, 2, 10, 2);
    assert!(cur60 + 400 < baseline, "60% current ({cur60}) should be < 100% ({baseline})");

    // Active shield (RB_TKEY_DRV_EN = 0x04 + RB_TKEY_DRV_OUTEN bit 18+2) lowers parasitic base_pf -> higher reading
    mach.bus.write_u8(R8_TKEY_CFG, 0x01 | 0x04);
    mach.bus.write_u32(R32_TKEY_SEL, 1u32 << (18 + 2));
    let shielded = measure_tkey(&mut mach, 2, 6, 2);
    mach.bus.write_u8(R8_TKEY_CFG, 0x01);
    let unshielded = measure_tkey(&mut mach, 2, 6, 2);
    assert!(
        shielded > unshielded,
        "active shield ({shielded}) should raise reading vs unshielded ({unshielded})"
    );

    // Power-off TouchKey returns 0
    mach.bus.write_u8(R8_TKEY_CFG, 0x00);
    assert_eq!(measure_tkey(&mut mach, 2, 10, 2), 0);
    assert!(mach.bus.unknown_mmio.is_empty());
}

#[test]
fn test_tkey_dma_and_multichannel_scan() {
    let mut mach = Ch585Machine::new();
    mach.bus.write_u8(R8_ADC_CFG, 0x01 | 0x02 | (2 << 4));
    // RB_TKEY_DMA_EN (0x40) | RB_TKEY_PWR_ON (0x01)
    mach.bus.write_u8(R8_TKEY_CFG, 0x40 | 0x01);
    mach.bus.write_u8(R8_TKEY_COUNT, (2 << 5) | 8);

    // Configure 3-channel TouchKey scan: CH0, CH1, CH2 (`RB_ADC_SCAN_SEL == 0`)
    mach.set_touch_pf(0, 0.0);
    mach.set_touch_pf(1, 5.0);
    mach.set_touch_pf(2, 15.0);

    let dma_beg = 0x2000_2000u32;
    mach.bus.write_u32(R32_ADC_DMA_BEG, dma_beg);
    mach.bus.write_u32(R32_ADC_DMA_END, dma_beg + 6);
    mach.bus.write_u8(R8_ADC_CTRL_DMA, 0x08); // IE_DMA_END (DMA itself enabled by RB_TKEY_DMA_EN)
    mach.bus.write_u8(R8_ADC_CHANNEL, 0);
    mach.bus.write_u32(R32_ADC_SCAN_CFG1, 0x0000_0021); // step 1 = CH1, step 2 = CH2
    // SCAN_NUM = 2 (3 channels), RB_ADC_SCAN_SEL = 0 (TKEY), IE_SCAN_END = 1<<29
    mach.bus.write_u32(R32_ADC_SCAN_CFG2, (2 << 24) | (1 << 29));

    mach.bus.write_u8(R8_TKEY_CONVERT, 0x01);
    for _ in 0..40 {
        mach.bus.step_peripherals(32);
        if (mach.bus.read_u8(R8_TKEY_CONVERT) & 0x01) == 0 {
            break;
        }
    }

    assert_eq!(mach.bus.read_u8(R8_TKEY_CONVERT) & 0x01, 0);
    assert_ne!(mach.bus.read_u8(R8_ADC_DMA_IF) & 0x08, 0);
    assert_ne!(mach.bus.read_u32(R32_ADC_SCAN_CFG2) & (1 << 31), 0);
    assert!(mach.bus.pfic.is_pending(irq::ADC));

    let s0 = u16::from_le_bytes([mach.bus.sram[0x2000], mach.bus.sram[0x2001]]);
    let s1 = u16::from_le_bytes([mach.bus.sram[0x2002], mach.bus.sram[0x2003]]);
    let s2 = u16::from_le_bytes([mach.bus.sram[0x2004], mach.bus.sram[0x2005]]);
    assert!(s0 > s1 && s1 > s2, "expected decreasing capacitive samples: {s0}, {s1}, {s2}");
}
