use ch585_core::fuzz::{FaultFuzzer, FuzzConfig};
use ch585_core::soc::Ch585Machine;

fn make_idle_machine() -> Ch585Machine {
    let mut m = Ch585Machine::new();
    // `j .` at 0x0000_0000
    m.bus.flash[0..4].copy_from_slice(&0x0000_006Fu32.to_le_bytes());
    m
}

#[test]
fn test_fault_fuzzer_is_deterministic_for_same_seed() {
    let cfg = FuzzConfig {
        base_seed: 0xDEAD_BEEF_1234,
        runs: 6,
        duration_us: 10_000,
        step_us: 1_000,
        ..FuzzConfig::default()
    };
    let r1 = FaultFuzzer::run_factory(make_idle_machine, &cfg);
    let r2 = FaultFuzzer::run_factory(make_idle_machine, &cfg);

    assert_eq!(r1.runs, 6);
    assert_eq!(r1.outcomes, r2.outcomes);
    assert_eq!(r1.summary(), r2.summary());
    assert!(r1.to_json().to_json_string(true).contains("\"runs\": 6"));
}

#[test]
fn test_fault_fuzzer_injects_vdd_bor_and_reports_outcomes() {
    let cfg = FuzzConfig {
        base_seed: 0x1234_5678,
        runs: 8,
        duration_us: 20_000,
        step_us: 1_000,
        inject_vdd_brownout: true,
        inject_flash_power_cut: false,
        inject_gpio_glitches: true,
        inject_adc_tkey_noise: true,
        inject_usb_hotplug: true,
    };
    let rep = FaultFuzzer::run_factory(make_idle_machine, &cfg);
    assert_eq!(rep.runs, 8);
    assert!(
        rep.outcomes.iter().any(|o| !o.fault_events.is_empty()),
        "Expected fault events to be injected across seeded runs"
    );
    assert_eq!(rep.total_unknown_mmio, 0);
}
