use ch585_core::bus::Bus;
use ch585_core::peripherals::irq;
use ch585_core::peripherals::lcd::{RB_LCD_BIAS, RB_LCD_ON, RB_LCD_SYS_EN, RB_LCD_VLCD_SEL};
use ch585_core::peripherals::led::{
    RB_IE_SEND_END, RB_LED_ALL_CLEAR, RB_LED_DMA_EN, RB_LED_DMA_LOOP, RB_LED_FIFO_COUNT,
    RB_LED_IE_FIFO, RB_LED_IF_DMA_END, RB_LED_IF_DMA_INT, RB_LED_IF_FIFO, RB_LED_OUT_EN,
    RB_LED_OUT_POLAR,
};
use ch585_core::soc::Ch585Machine;

const LED_CTRL_MOD: u32 = 0x4000_F000;
const LED_CLOCK_DIV: u32 = 0x4000_F001;
const LED_CTRL_MOD1: u32 = 0x4000_F002;
const LED_STATUS: u32 = 0x4000_F004;
const LED_FIFO: u32 = 0x4000_F008;
const LED_DMA_LEN: u32 = 0x4000_F010;
const LED_DMA_CNT: u32 = 0x4000_F014;
const LED_DMA_BEG: u32 = 0x4000_F018;
const LED_DMA_CUR: u32 = 0x4000_F01C;

const LCD_CMD: u32 = 0x4000_6000;
const LCD_RAM0: u32 = 0x4000_6004;
const LCD_RAM1: u32 = 0x4000_6008;
const LCD_RAM2: u32 = 0x4000_600C;
const LCD_RAM3: u32 = 0x4000_6010;
const LCD_SEG_EN: u32 = 0x4000_6014;

#[test]
fn test_led_fifo_channels_polar_and_clear() {
    let mut mach = Ch585Machine::new();

    mach.bus.write_u8(LED_CLOCK_DIV, 2);
    // 4-channel mode (0b10 << 6 = 0x80), OUT_POLAR inverted, FIFO IRQ enabled
    mach.bus
        .write_u8(LED_CTRL_MOD, 0x80 | RB_LED_OUT_POLAR | RB_LED_IE_FIFO);
    assert_eq!(mach.bus.led.channels(), 4);

    for w in [0x1122_3344u32, 0x5566_7788, 0x99AA_BBCC, 0xDEAD_BEEF] {
        mach.bus.write_u32(LED_FIFO, w);
    }
    assert_eq!(mach.bus.read_u16(LED_STATUS) & RB_LED_FIFO_COUNT, 4);
    assert_eq!(mach.bus.read_u16(LED_STATUS) & RB_LED_IF_FIFO, 0);

    // Enable output: 4 channels * word_cycles = (32/4)*2 = 16 cycles/word
    mach.bus
        .write_u8(LED_CTRL_MOD, 0x80 | RB_LED_OUT_POLAR | RB_LED_IE_FIFO | RB_LED_OUT_EN);
    mach.bus.step_peripherals(40); // pops 3 words -> 1 word left <= 2 -> IF_FIFO fires

    assert_ne!(mach.bus.read_u16(LED_STATUS) & RB_LED_IF_FIFO, 0);
    assert!(mach.bus.pfic.is_pending(irq::LED));

    mach.bus.step_peripherals(40); // finishes 4th word
    assert_eq!(
        mach.bus.led.tx_words,
        vec![!0x1122_3344u32, !0x5566_7788, !0x99AA_BBCC, !0xDEAD_BEEF]
    );

    // ALL_CLEAR resets FIFO and interrupt status
    mach.bus.write_u8(LED_CTRL_MOD, RB_LED_ALL_CLEAR);
    mach.bus.step_peripherals(1);
    assert_eq!(mach.bus.read_u16(LED_STATUS) & RB_LED_IF_FIFO, 0);
    assert!(!mach.bus.pfic.is_pending(irq::LED));
    assert!(mach.bus.unknown_mmio.is_empty());
}

#[test]
fn test_led_dma_single_and_loop_with_irq39() {
    let mut mach = Ch585Machine::new();

    // Write 3 words in SRAM at 0x2000_1000
    let sram_addr = 0x2000_1000u32;
    let words = [0x0102_0408u32, 0x1020_4080, 0xCAFE_BABE];
    for (i, w) in words.iter().enumerate() {
        mach.bus.write_u32(sram_addr + (i as u32) * 4, *w);
    }

    mach.bus.write_u8(LED_CLOCK_DIV, 1); // 1-channel mode -> 32 cycles/word
    mach.bus.write_u32(LED_DMA_BEG, sram_addr & 0x01_FFFC);
    mach.bus.write_u16(LED_DMA_LEN, 3);
    assert_eq!(mach.bus.read_u16(LED_DMA_CNT), 3);

    mach.bus.write_u8(LED_CTRL_MOD1, RB_IE_SEND_END);
    mach.bus.write_u8(LED_CTRL_MOD, RB_LED_DMA_EN | RB_LED_OUT_EN);

    mach.bus.step_peripherals(120);
    assert_eq!(mach.bus.read_u16(LED_DMA_CNT), 0);
    assert_eq!(mach.bus.read_u32(LED_DMA_CUR), 0x100C);
    assert_eq!(mach.bus.led.tx_words, words);
    let st = mach.bus.read_u16(LED_STATUS);
    assert_ne!(st & RB_LED_IF_DMA_END, 0);
    assert_ne!(st & RB_LED_IF_DMA_INT, 0);
    assert!(mach.bus.pfic.is_pending(irq::LED));

    // RW1C clear
    mach.bus
        .write_u16(LED_STATUS, RB_LED_IF_DMA_END | RB_LED_IF_DMA_INT);
    mach.bus.step_peripherals(1);
    assert!(!mach.bus.pfic.is_pending(irq::LED));

    // Loop mode repeats cleanly
    mach.bus.led.tx_words.clear();
    mach.bus
        .write_u8(LED_CTRL_MOD1, RB_LED_DMA_LOOP | RB_IE_SEND_END);
    mach.bus.write_u16(LED_DMA_LEN, 2);
    mach.bus.step_peripherals(140);
    assert!(mach.bus.led.tx_words.len() >= 4);
    assert_eq!(mach.bus.led.tx_words[0..4], [words[0], words[1], words[0], words[1]]);
}

#[test]
fn test_lcd_segment_driver_config_and_ram() {
    let mut mach = Ch585Machine::new();

    mach.bus.write_u32(LCD_SEG_EN, 0x0FFF_FFFF);
    // 1/4 duty (2 << 3), 1/3 bias, 512Hz (1 << 5), 2.5V VLCD
    let cmd = RB_LCD_SYS_EN | RB_LCD_ON | RB_LCD_BIAS | (2 << 3) | (1 << 5) | RB_LCD_VLCD_SEL;
    mach.bus.write_u8(LCD_CMD, cmd);

    assert!(mach.bus.lcd.is_enabled());
    assert_eq!(mach.bus.lcd.duty_coms(), 4);
    assert!(mach.bus.lcd.bias_third());
    assert_eq!(mach.bus.lcd.scan_clk_hz(), 512);
    assert!(mach.bus.lcd.vlcd_2v5());

    // Drive SEG0 COM0+COM2 (low nibble 0b0101) and SEG1 COM1+COM3 (high nibble 0b1010)
    mach.bus.write_u32(LCD_RAM0, 0x0000_00A5);
    mach.bus.write_u32(LCD_RAM1, 0x1234_5678);
    mach.bus.write_u32(LCD_RAM2, 0x9ABC_DEF0);
    mach.bus.write_u32(LCD_RAM3, 0x0000_000F);

    assert_eq!(mach.bus.read_u32(LCD_RAM0), 0x0000_00A5);
    assert_eq!(mach.bus.read_u32(LCD_RAM1), 0x1234_5678);
    assert_eq!(mach.bus.read_u32(LCD_RAM2), 0x9ABC_DEF0);
    assert_eq!(mach.bus.read_u32(LCD_RAM3), 0x0000_000F);

    assert!(mach.bus.lcd.segment_on(0, 0));
    assert!(!mach.bus.lcd.segment_on(0, 1));
    assert!(mach.bus.lcd.segment_on(0, 2));
    assert!(mach.bus.lcd.segment_on(1, 1));
    assert!(mach.bus.lcd.segment_on(1, 3));
    assert!(mach.bus.lcd.segment_on(24, 0));
    assert!(mach.bus.unknown_mmio.is_empty());
}
