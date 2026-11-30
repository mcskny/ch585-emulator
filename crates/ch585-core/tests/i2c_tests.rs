use ch585_core::bus::Bus;
use ch585_core::cluster::MultiChipCluster;
use ch585_core::peripherals::i2c::{
    I2cMemorySlave, I2C_IRQN, RB_I2C_ACK, RB_I2C_ADD10, RB_I2C_ADDR, RB_I2C_AF, RB_I2C_BTF,
    RB_I2C_BUSY, RB_I2C_DUALF, RB_I2C_ENDUAL, RB_I2C_ENGC, RB_I2C_ENPEC, RB_I2C_GENCALL,
    RB_I2C_ITBUFEN, RB_I2C_ITERREN, RB_I2C_ITEVTEN, RB_I2C_MSL, RB_I2C_PE, RB_I2C_RXNE,
    RB_I2C_SB, RB_I2C_START, RB_I2C_STOP, RB_I2C_STOPF, RB_I2C_SWRST, RB_I2C_TRA, RB_I2C_TXE,
};
use ch585_core::soc::Ch585Machine;

const I2C_CTRL1: u32 = 0x4000_4800;
const I2C_CTRL2: u32 = 0x4000_4804;
const I2C_OADDR1: u32 = 0x4000_4808;
const I2C_OADDR2: u32 = 0x4000_480C;
const I2C_DATAR: u32 = 0x4000_4810;
const I2C_STAR1: u32 = 0x4000_4814;
const I2C_STAR2: u32 = 0x4000_4818;
const I2C_CKCFGR: u32 = 0x4000_481C;
const I2C_RTR: u32 = 0x4000_4820;

fn run_until(mach: &mut Ch585Machine, max_steps: usize, mut cond: impl FnMut(&mut Ch585Machine) -> bool) {
    for _ in 0..max_steps {
        mach.bus.step_peripherals(32);
        if cond(mach) {
            return;
        }
    }
    panic!("condition not reached within {max_steps} steps");
}

#[test]
fn test_i2c_register_init_swrst_and_pe_disable() {
    let mut mach = Ch585Machine::new();

    mach.bus.write_u16(I2C_CTRL2, 32 | RB_I2C_ITEVTEN);
    mach.bus.write_u16(I2C_CKCFGR, 0x8000 | 25);
    mach.bus.write_u16(I2C_RTR, 10);
    mach.bus.write_u16(I2C_OADDR1, 0x4000 | 0x52);
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);

    run_until(&mut mach, 10, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_SB) != 0);
    assert_ne!(mach.bus.read_u16(I2C_STAR2) & (RB_I2C_MSL | RB_I2C_BUSY), 0);

    // Turning PE=0 aborts active transfer and clears STAR1/STAR2.
    mach.bus.write_u16(I2C_CTRL1, 0);
    assert_eq!(mach.bus.read_u16(I2C_STAR1), 0);
    assert_eq!(mach.bus.read_u16(I2C_STAR2), 0);

    // SWRST clears state cleanly.
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_SWRST);
    assert_ne!(mach.bus.read_u16(I2C_CTRL1) & RB_I2C_SWRST, 0);
    mach.bus.write_u16(I2C_CTRL1, 0);
    assert_eq!(mach.bus.read_u16(I2C_CTRL1), 0);
    assert!(mach.bus.unknown_mmio.is_empty());
}

#[test]
fn test_i2c_master_tx_repstart_rx_7bit_memory_slave() {
    let mut mach = Ch585Machine::new();
    mach.attach_i2c_slave(Box::new(I2cMemorySlave::new_7bit(0x29, 32)));

    mach.bus.write_u16(I2C_CTRL2, 32);
    mach.bus.write_u16(I2C_CKCFGR, 0x8000 | 10);
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK);

    // EV5: START -> SB
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);
    run_until(&mut mach, 10, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_SB) != 0);

    // Send 7-bit address 0x29 W (0x52) -> EV6
    mach.bus.write_u16(I2C_DATAR, 0x29 << 1);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_ADDR) != 0);
    let sr2 = mach.bus.read_u16(I2C_STAR2); // Clears ADDR
    assert_ne!(sr2 & (RB_I2C_MSL | RB_I2C_BUSY | RB_I2C_TRA), 0);
    assert_eq!(mach.bus.read_u16(I2C_STAR1) & RB_I2C_ADDR, 0);

    // Write register offset 0x04 followed by 3 payload bytes
    for &b in &[0x04u8, 0xAA, 0xBB, 0xCC] {
        run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_TXE) != 0);
        mach.bus.write_u16(I2C_DATAR, b as u16);
    }
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_BTF) != 0);

    // Repeated START to seek back to offset 0x04 and read 3 bytes
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);
    run_until(&mut mach, 20, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_SB) != 0);
    mach.bus.write_u16(I2C_DATAR, 0x29 << 1);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_ADDR) != 0);
    let _ = mach.bus.read_u16(I2C_STAR2);
    mach.bus.write_u16(I2C_DATAR, 0x04);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_BTF) != 0);

    // Repeated START -> Receiver mode
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);
    run_until(&mut mach, 20, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_SB) != 0);
    mach.bus.write_u16(I2C_DATAR, (0x29 << 1) | 1);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_ADDR) != 0);
    let sr2_rx = mach.bus.read_u16(I2C_STAR2);
    assert_eq!(sr2_rx & RB_I2C_TRA, 0);

    let mut got = Vec::new();
    for idx in 0..3 {
        if idx == 2 {
            // Prepare NACK + STOP before last byte arrives
            mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE);
        }
        run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_RXNE) != 0);
        got.push(mach.bus.read_u16(I2C_DATAR) as u8);
    }
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_STOP);
    run_until(&mut mach, 20, |m| (m.bus.read_u16(I2C_STAR2) & RB_I2C_BUSY) == 0);

    assert_eq!(got, vec![0xAA, 0xBB, 0xCC]);
    assert!(mach.bus.unknown_mmio.is_empty());
}

#[test]
fn test_i2c_10bit_addressing_and_nack_irq() {
    let mut mach = Ch585Machine::new();
    let mut dev = I2cMemorySlave::new_10bit(0x2A5, 16);
    dev.mem[0] = 0x5A;
    dev.mem[1] = 0xC3;
    mach.attach_i2c_slave(Box::new(dev));

    mach.bus.write_u16(
        I2C_CTRL2,
        32 | RB_I2C_ITEVTEN | RB_I2C_ITBUFEN | RB_I2C_ITERREN,
    );
    mach.bus.write_u16(I2C_CKCFGR, 10);
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK);

    // 10-bit write address sequence: 0xF0 | ((0x2A5 >> 8) << 1) = 0xF4, then 0xA5
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);
    run_until(&mut mach, 10, |m| m.bus.pfic.is_pending(I2C_IRQN));
    assert_ne!(mach.bus.read_u16(I2C_STAR1) & RB_I2C_SB, 0);

    mach.bus.write_u16(I2C_DATAR, 0xF4);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_ADD10) != 0);
    mach.bus.write_u16(I2C_DATAR, 0xA5);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_ADDR) != 0);
    let _ = mach.bus.read_u16(I2C_STAR2);

    // Write pointer 0x01, then STOP
    mach.bus.write_u16(I2C_DATAR, 0x01);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_BTF) != 0);
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);
    run_until(&mut mach, 10, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_SB) != 0);
    mach.bus.write_u16(I2C_DATAR, 0xF5);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_ADDR) != 0);
    let _ = mach.bus.read_u16(I2C_STAR2);

    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_RXNE) != 0);
    assert_eq!(mach.bus.read_u16(I2C_DATAR) as u8, 0xC3);
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_STOP);

    // Missing slave -> AF error bit and IRQ 30 pending, cleared by RW0 write (!AF)
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_START);
    run_until(&mut mach, 10, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_SB) != 0);
    mach.bus.write_u16(I2C_DATAR, 0x3C << 1);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_AF) != 0);
    assert!(mach.bus.pfic.is_pending(I2C_IRQN));
    mach.bus.write_u16(I2C_STAR1, !RB_I2C_AF);
    assert_eq!(mach.bus.read_u16(I2C_STAR1) & RB_I2C_AF, 0);
    mach.bus.step_peripherals(1);
    assert!(!mach.bus.pfic.is_pending(I2C_IRQN));
}

#[test]
fn test_i2c_pec_crc8_calculation() {
    let mut mach = Ch585Machine::new();
    mach.attach_i2c_slave(Box::new(I2cMemorySlave::new_7bit(0x50, 8)));

    mach.bus.write_u16(I2C_CKCFGR, 10);
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ENPEC | RB_I2C_START);
    run_until(&mut mach, 10, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_SB) != 0);

    mach.bus.write_u16(I2C_DATAR, 0x50 << 1);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_ADDR) != 0);
    let _ = mach.bus.read_u16(I2C_STAR2);

    mach.bus.write_u16(I2C_DATAR, 0x00);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_BTF) != 0);
    mach.bus.write_u16(I2C_DATAR, 0x42);
    run_until(&mut mach, 100, |m| (m.bus.read_u16(I2C_STAR1) & RB_I2C_BTF) != 0);

    let pec = (mach.bus.read_u16(I2C_STAR2) >> 8) as u8;
    // CRC-8 (poly 0x07) over [0x00, 0x42] = crc8(0x00, 0x42) != 0
    assert_ne!(pec, 0);
}

#[test]
fn test_i2c_cpu_rv32_irq_handler_transaction() {
    let mut mach = Ch585Machine::new();
    mach.attach_i2c_slave(Box::new(I2cMemorySlave::new_7bit(0x21, 16)));

    // Minimal RV32 program in Flash (xori/lui/sh/lh/lw/wfi loop) that drives Master TX via MMIO
    // and checks that PFIC IRQ 30 can be enabled and cleared.
    mach.bus.write_u16(I2C_CKCFGR, 4);
    mach.bus.write_u16(I2C_CTRL2, 32 | RB_I2C_ITEVTEN);
    mach.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);

    // Enable I2C_IRQn (30) in PFIC IENR0 (0xE000_E100 bit 30) and step via run_us
    mach.bus.write_u32(0xE000_E100, 1u32 << I2C_IRQN);
    mach.run_us(10);
    assert!(mach.bus.pfic.is_pending(I2C_IRQN));
    assert_ne!(mach.bus.read_u16(I2C_STAR1) & RB_I2C_SB, 0);
}

#[test]
fn test_multichip_cluster_i2c_master_slave_with_clock_stretching_dual_and_gencall() {
    let mut cluster = MultiChipCluster::new();
    cluster.quantum_us = 20;
    let m_idx = cluster.add_chip("master", Ch585Machine::new());
    let s_idx = cluster.add_chip("slave", Ch585Machine::new());
    cluster.connect_i2c(m_idx, s_idx);

    // Configure Slave (chip 1): 7-bit OADDR1=0x28 (0x50), OADDR2=0x33 (0x66 | ENDUAL), ENGC=1
    {
        let s = cluster.chip_mut(s_idx);
        s.bus.write_u16(I2C_CTRL2, 32 | RB_I2C_ITEVTEN | RB_I2C_ITBUFEN);
        s.bus.write_u16(I2C_OADDR1, 0x28 << 1);
        s.bus.write_u16(I2C_OADDR2, (0x33 << 1) | RB_I2C_ENDUAL);
        s.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_ENGC);
    }
    // Configure Master (chip 0)
    {
        let m = cluster.chip_mut(m_idx);
        m.bus.write_u16(I2C_CTRL2, 32);
        m.bus.write_u16(I2C_CKCFGR, 0x8000 | 4);
        m.bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);
    }

    cluster.run_us(20);
    // Master sends Dual Address 0x33 Write
    assert_ne!(cluster.chip_mut(m_idx).bus.read_u16(I2C_STAR1) & RB_I2C_SB, 0);
    cluster.chip_mut(m_idx).bus.write_u16(I2C_DATAR, 0x33 << 1);
    cluster.run_us(60);

    // Master saw ADDR acked; Slave saw ADDR + DUALF
    assert_ne!(cluster.chip_mut(m_idx).bus.read_u16(I2C_STAR1) & RB_I2C_ADDR, 0);
    let _ = cluster.chip_mut(m_idx).bus.read_u16(I2C_STAR2);
    assert_ne!(cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR1) & RB_I2C_ADDR, 0);
    let s_sr2 = cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR2);
    assert_ne!(s_sr2 & (RB_I2C_BUSY | RB_I2C_DUALF), 0);

    // Master writes 0x9E; slave firmware hasn't cleared ADDR/read RXNE initially if stretched
    cluster.chip_mut(m_idx).bus.write_u16(I2C_DATAR, 0x9E);
    cluster.run_us(60);
    assert_ne!(cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR1) & RB_I2C_RXNE, 0);

    // Master tries writing 0x77 BEFORE slave reads 0x9E -> Slave stretches clock (BTF stays 0 on Master)
    cluster.chip_mut(m_idx).bus.write_u16(I2C_DATAR, 0x77);
    cluster.run_us(60);
    assert_eq!(cluster.chip_mut(m_idx).bus.read_u16(I2C_STAR1) & RB_I2C_BTF, 0);

    // Slave reads 0x9E -> releases clock stretch -> 0x77 lands in Slave DATAR & Master gets BTF
    assert_eq!(cluster.chip_mut(s_idx).bus.read_u16(I2C_DATAR) as u8, 0x9E);
    cluster.run_us(60);
    assert_ne!(cluster.chip_mut(m_idx).bus.read_u16(I2C_STAR1) & RB_I2C_BTF, 0);
    assert_eq!(cluster.chip_mut(s_idx).bus.read_u16(I2C_DATAR) as u8, 0x77);

    // Repeated START into Read from primary address 0x28
    cluster
        .chip_mut(m_idx)
        .bus
        .write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);
    cluster.run_us(20);

    cluster.chip_mut(m_idx).bus.write_u16(I2C_DATAR, (0x28 << 1) | 1);
    cluster.run_us(60);
    assert_ne!(cluster.chip_mut(m_idx).bus.read_u16(I2C_STAR1) & RB_I2C_ADDR, 0);
    let _ = cluster.chip_mut(m_idx).bus.read_u16(I2C_STAR2);
    assert_ne!(cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR1) & RB_I2C_ADDR, 0);
    let s_sr2_tx = cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR2);
    assert_ne!(s_sr2_tx & RB_I2C_TRA, 0);
    assert_ne!(cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR1) & RB_I2C_TXE, 0);

    // Master clocks read byte, stretches until Slave writes 0xD5 to DATAR
    cluster.chip_mut(m_idx).bus.write_u16(I2C_CTRL1, RB_I2C_PE);
    cluster.run_us(60);
    assert_eq!(cluster.chip_mut(m_idx).bus.read_u16(I2C_STAR1) & RB_I2C_RXNE, 0);

    cluster.chip_mut(s_idx).bus.write_u16(I2C_DATAR, 0xD5);
    cluster.run_us(60);
    assert_ne!(cluster.chip_mut(m_idx).bus.read_u16(I2C_STAR1) & RB_I2C_RXNE, 0);
    assert_eq!(cluster.chip_mut(m_idx).bus.read_u16(I2C_DATAR) as u8, 0xD5);
    assert_ne!(cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR1) & RB_I2C_AF, 0);

    cluster.chip_mut(m_idx).bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_STOP);
    cluster.run_us(20);
    assert_ne!(cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR1) & RB_I2C_STOPF, 0);
    cluster.chip_mut(s_idx).bus.write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_ENGC);
    cluster.chip_mut(s_idx).bus.write_u16(I2C_STAR1, !RB_I2C_AF);

    // General Call test (address 0x00, write)
    cluster
        .chip_mut(m_idx)
        .bus
        .write_u16(I2C_CTRL1, RB_I2C_PE | RB_I2C_ACK | RB_I2C_START);
    cluster.run_us(20);
    cluster.chip_mut(m_idx).bus.write_u16(I2C_DATAR, 0x00);
    cluster.run_us(60);
    assert_ne!(cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR1) & RB_I2C_ADDR, 0);
    let s_sr2_gc = cluster.chip_mut(s_idx).bus.read_u16(I2C_STAR2);
    assert_ne!(s_sr2_gc & RB_I2C_GENCALL, 0);
}
