use ch585_core::bus::Bus;
use ch585_core::cluster::{GpioPinRef, MultiChipCluster};
use ch585_core::soc::Ch585Machine;

fn assert_send<T: Send>() {}

fn init_idle_flash(mach: &mut Ch585Machine) {
    // `j .` (RISC-V jal x0, 0) at 0x0000_0000
    mach.bus.flash[0..4].copy_from_slice(&0x0000_006Fu32.to_le_bytes());
}

fn new_cluster_with_chips(count: usize, quantum_us: u64) -> MultiChipCluster {
    let mut cluster = MultiChipCluster::new();
    cluster.quantum_us = quantum_us;
    for i in 0..count {
        let mut m = Ch585Machine::new();
        init_idle_flash(&mut m);
        cluster.add_chip(format!("chip-{i}"), m);
    }
    cluster
}

#[test]
fn ch585_machine_is_send() {
    assert_send::<Ch585Machine>();
}

#[test]
fn spi_duplex_transfers_between_two_chips() {
    let mut cluster = new_cluster_with_chips(2, 5);
    cluster.connect_spi_duplex(0, 0, 1, 0);

    // Chip 0 transmits [0xA1, 0xB2, 0xC3] on SPI0
    for &b in &[0xA1u8, 0xB2, 0xC3] {
        cluster.chip_mut(0).bus.write_u8(0x4000_4004, b);
    }
    // Chip 1 transmits [0x11, 0x22] on SPI0
    for &b in &[0x11u8, 0x22] {
        cluster.chip_mut(1).bus.write_u8(0x4000_4004, b);
    }

    cluster.run_us(20);

    let rx_on_1: Vec<u8> = cluster.chip(1).bus.spis[0].rx_feed.iter().copied().collect();
    let rx_on_0: Vec<u8> = cluster.chip(0).bus.spis[0].rx_feed.iter().copied().collect();

    assert_eq!(rx_on_1, vec![0xA1, 0xB2, 0xC3]);
    assert_eq!(rx_on_0, vec![0x11, 0x22]);
}

fn build_mixed_bus_cluster() -> MultiChipCluster {
    let mut cluster = new_cluster_with_chips(4, 10);

    // GPIO wire: chip 0 PA0 -> chip 1 PA1
    cluster.connect_gpio(GpioPinRef::new(0, 'A', 0), GpioPinRef::new(1, 'A', 1));
    // UART wire: chip 1 UART0 -> chip 2 UART1
    cluster.connect_uart(1, 0, 2, 1);
    // SPI duplex: chip 2 SPI0 <-> chip 3 SPI0
    cluster.connect_spi_duplex(2, 0, 3, 0);
    // I2C bus: chips 0 and 3
    cluster.connect_i2c(0, 3);

    // Drive PA0 HIGH on chip 0
    cluster.chip_mut(0).bus.gpio.pa_dir |= 1 << 0;
    cluster.chip_mut(0).bus.gpio.pa_out |= 1 << 0;

    // Send UART0 bytes on chip 1
    cluster.chip_mut(1).bus.uarts[0].tx_log.extend_from_slice(b"SYNC");

    // Send SPI0 bytes on chip 2 and chip 3
    cluster.chip_mut(2).bus.write_u8(0x4000_4004, 0xDE);
    cluster.chip_mut(2).bus.write_u8(0x4000_4004, 0xAD);
    cluster.chip_mut(3).bus.write_u8(0x4000_4004, 0xBE);
    cluster.chip_mut(3).bus.write_u8(0x4000_4004, 0xEF);

    cluster
}

#[test]
fn run_us_parallel_matches_sequential() {
    let mut seq = build_mixed_bus_cluster();
    let mut par = build_mixed_bus_cluster();

    seq.run_us(200);
    par.run_us_parallel(200);

    assert_eq!(seq.sim_time_ns, par.sim_time_ns);
    assert_eq!(par.sim_time_ns, 200_000);

    for i in 0..4 {
        assert_eq!(
            seq.chip(i).bus.total_time_ns,
            par.chip(i).bus.total_time_ns,
            "chip {i} total_time_ns mismatch"
        );
        assert_eq!(
            seq.chip(i).bus.gpio.effective_pa_pin(),
            par.chip(i).bus.gpio.effective_pa_pin(),
            "chip {i} PA pin mismatch"
        );
        assert_eq!(
            seq.chip(i).bus.gpio.effective_pb_pin(),
            par.chip(i).bus.gpio.effective_pb_pin(),
            "chip {i} PB pin mismatch"
        );
        assert_eq!(
            seq.chip(i).bus.uarts[1].rx_fifo,
            par.chip(i).bus.uarts[1].rx_fifo,
            "chip {i} UART1 rx_fifo mismatch"
        );
        assert_eq!(
            seq.chip(i).bus.spis[0].rx_feed,
            par.chip(i).bus.spis[0].rx_feed,
            "chip {i} SPI0 rx_feed mismatch"
        );
    }

    assert_ne!(par.chip(1).bus.gpio.effective_pa_pin() & (1 << 1), 0);
    assert_eq!(
        par.chip(2).bus.uarts[1].rx_fifo.iter().copied().collect::<Vec<u8>>(),
        b"SYNC"
    );
    assert_eq!(
        par.chip(3).bus.spis[0].rx_feed.iter().copied().collect::<Vec<u8>>(),
        vec![0xDE, 0xAD]
    );
    assert_eq!(
        par.chip(2).bus.spis[0].rx_feed.iter().copied().collect::<Vec<u8>>(),
        vec![0xBE, 0xEF]
    );
}

#[test]
fn parallel_sixteen_chip_cluster_smoke() {
    let mut cluster = new_cluster_with_chips(16, 10);
    for i in 0..16 {
        let next = (i + 1) % 16;
        cluster.connect_gpio(GpioPinRef::new(i, 'A', 0), GpioPinRef::new(next, 'A', 1));
        cluster.connect_spi(i, 0, next, 0);
    }

    cluster.chip_mut(0).bus.gpio.pa_dir |= 1 << 0;
    cluster.chip_mut(0).bus.gpio.pa_out |= 1 << 0;
    cluster.chip_mut(0).bus.write_u8(0x4000_4004, 0x5A);

    cluster.run_us_parallel(100);

    assert_eq!(cluster.sim_time_ns, 100_000);
    let expected_chip_ns = cluster.chip(0).bus.total_time_ns;
    assert!(expected_chip_ns >= 100_000 && expected_chip_ns < 101_000);
    for i in 0..16 {
        assert_eq!(cluster.chip(i).bus.total_time_ns, expected_chip_ns);
    }
    assert_ne!(cluster.chip(1).bus.gpio.effective_pa_pin() & (1 << 1), 0);
    assert_eq!(
        cluster.chip(1).bus.spis[0].rx_feed.iter().copied().collect::<Vec<u8>>(),
        vec![0x5A]
    );
}
