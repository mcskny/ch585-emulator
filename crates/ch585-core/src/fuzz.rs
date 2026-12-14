use std::collections::BTreeSet;

use crate::elf::ElfError;
use crate::json::JsonValue;
use crate::peripherals::adc::AdcWaveform;
use crate::peripherals::gpio::ExtPinDrive;
use crate::soc::Ch585Machine;

/// Configuration for deterministic seeded fault-injection fuzzing.
#[derive(Debug, Clone)]
pub struct FuzzConfig {
    pub base_seed: u64,
    pub runs: usize,
    pub duration_us: u64,
    pub step_us: u64,
    pub inject_vdd_brownout: bool,
    pub inject_flash_power_cut: bool,
    pub inject_gpio_glitches: bool,
    pub inject_adc_tkey_noise: bool,
    pub inject_usb_hotplug: bool,
}

impl Default for FuzzConfig {
    fn default() -> Self {
        Self {
            base_seed: 0x5850_1234,
            runs: 16,
            duration_us: 20_000,
            step_us: 2_000,
            inject_vdd_brownout: true,
            inject_flash_power_cut: true,
            inject_gpio_glitches: true,
            inject_adc_tkey_noise: true,
            inject_usb_hotplug: true,
        }
    }
}

/// Outcome of one seeded fault-injection run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FuzzRunOutcome {
    pub seed: u64,
    pub final_pc: u32,
    pub cycles: u64,
    pub unknown_mmio_count: usize,
    pub contention_count: usize,
    pub flash_interrupted_ops: u64,
    pub bor_events: u32,
    pub resets: u32,
    pub fault_events: Vec<String>,
}

/// Aggregated report across all seeded fault-injection runs.
#[derive(Debug, Clone)]
pub struct FuzzReport {
    pub runs: usize,
    pub unique_final_pcs: usize,
    pub total_unknown_mmio: usize,
    pub total_contentions: usize,
    pub total_flash_cuts: u64,
    pub outcomes: Vec<FuzzRunOutcome>,
}

impl FuzzReport {
    pub fn summary(&self) -> String {
        format!(
            "FuzzReport: runs={} unique_final_pcs={} unknown_mmio={} contentions={} flash_cuts={}",
            self.runs,
            self.unique_final_pcs,
            self.total_unknown_mmio,
            self.total_contentions,
            self.total_flash_cuts
        )
    }

    pub fn to_json(&self) -> JsonValue {
        let outcomes = self
            .outcomes
            .iter()
            .map(|o| {
                JsonValue::Object(vec![
                    ("seed".into(), JsonValue::Str(format!("0x{:016x}", o.seed))),
                    (
                        "final_pc".into(),
                        JsonValue::Str(format!("0x{:08x}", o.final_pc)),
                    ),
                    ("cycles".into(), JsonValue::Number(o.cycles as f64)),
                    (
                        "unknown_mmio".into(),
                        JsonValue::Number(o.unknown_mmio_count as f64),
                    ),
                    (
                        "contentions".into(),
                        JsonValue::Number(o.contention_count as f64),
                    ),
                    (
                        "flash_interrupted_ops".into(),
                        JsonValue::Number(o.flash_interrupted_ops as f64),
                    ),
                    ("bor_events".into(), JsonValue::Number(o.bor_events as f64)),
                    ("resets".into(), JsonValue::Number(o.resets as f64)),
                    (
                        "fault_events".into(),
                        JsonValue::Array(
                            o.fault_events
                                .iter()
                                .cloned()
                                .map(JsonValue::Str)
                                .collect(),
                        ),
                    ),
                ])
            })
            .collect();

        JsonValue::Object(vec![
            ("runs".into(), JsonValue::Number(self.runs as f64)),
            (
                "unique_final_pcs".into(),
                JsonValue::Number(self.unique_final_pcs as f64),
            ),
            (
                "total_unknown_mmio".into(),
                JsonValue::Number(self.total_unknown_mmio as f64),
            ),
            (
                "total_contentions".into(),
                JsonValue::Number(self.total_contentions as f64),
            ),
            (
                "total_flash_cuts".into(),
                JsonValue::Number(self.total_flash_cuts as f64),
            ),
            ("outcomes".into(), JsonValue::Array(outcomes)),
        ])
    }
}

struct Xorshift64(u64);

impl Xorshift64 {
    fn new(seed: u64) -> Self {
        Self(if seed == 0 { 0x9E37_79B9_7F4A_7C15 } else { seed })
    }

    #[inline]
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
}

/// Zero-dependency deterministic fault-injection & fuzzing engine for CH585M firmware.
pub struct FaultFuzzer;

impl FaultFuzzer {
    pub fn run_elf(elf_bytes: &[u8], cfg: &FuzzConfig) -> Result<FuzzReport, ElfError> {
        // Validate ELF upfront
        let mut probe = Ch585Machine::new();
        probe.load_elf(elf_bytes)?;
        Ok(Self::run_factory(
            || {
                let mut m = Ch585Machine::new();
                let _ = m.load_elf(elf_bytes);
                m
            },
            cfg,
        ))
    }

    pub fn run_factory<F>(mut factory: F, cfg: &FuzzConfig) -> FuzzReport
    where
        F: FnMut() -> Ch585Machine,
    {
        let runs = cfg.runs.max(1);
        let step_us = cfg.step_us.max(100);
        let mut outcomes = Vec::with_capacity(runs);
        let mut unique_pcs = BTreeSet::new();
        let mut total_unknown_mmio = 0usize;
        let mut total_contentions = 0usize;
        let mut total_flash_cuts = 0u64;

        for i in 0..runs {
            let seed = cfg
                .base_seed
                .wrapping_add((i as u64 + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let mut rng = Xorshift64::new(seed);
            let mut mach = factory();
            let mut elapsed_us = 0u64;
            let mut bor_events = 0u32;
            let mut resets = 0u32;
            let mut prev_bor = mach.bus.bor_active;
            let mut prev_rst = mach.bus.sys.reset_flag;
            let mut fault_events = Vec::new();
            let mut vdd_dropped = false;

            while elapsed_us < cfg.duration_us {
                let slice = (cfg.duration_us - elapsed_us).min(step_us);
                let roll = (rng.next_u64() % 100) as u8;

                if vdd_dropped {
                    mach.set_vdd_mv(3300);
                    vdd_dropped = false;
                } else if cfg.inject_vdd_brownout && roll < 15 {
                    let dip = 1600 + (rng.next_u64() % 600) as i32;
                    mach.set_vdd_mv(dip);
                    vdd_dropped = true;
                    fault_events.push(format!("{elapsed_us}us:vdd={dip}mV"));
                } else if cfg.inject_flash_power_cut && roll < 25 {
                    let pct = 10 + (rng.next_u64() % 80) as u8;
                    mach.bus.flash_ctrl.power_cut_next_op_pct = Some(pct);
                    fault_events.push(format!("{elapsed_us}us:flash_cut={pct}%"));
                } else if cfg.inject_gpio_glitches && roll < 50 {
                    let is_b = (rng.next_u64() & 1) != 0;
                    let (port, idx) = if is_b {
                        ('B', (rng.next_u64() % 24) as u8)
                    } else {
                        ('A', (rng.next_u64() % 16) as u8)
                    };
                    let drv = match rng.next_u64() % 3 {
                        0 => ExtPinDrive::Low,
                        1 => ExtPinDrive::High,
                        _ => ExtPinDrive::Floating,
                    };
                    mach.set_pin_drive(port, idx, drv);
                } else if cfg.inject_adc_tkey_noise && roll < 75 {
                    let ch = (rng.next_u64() % 14) as usize;
                    let mv = (rng.next_u64() % 3300) as i32;
                    mach.bus.adc.channels[ch] = AdcWaveform::Dc(mv);
                    let pf = ((rng.next_u64() % 150) as f32) * 0.1;
                    mach.bus.adc.set_touch_pf(ch, pf);
                } else if cfg.inject_usb_hotplug && roll < 85 {
                    if mach.bus.usbhs.host_attached {
                        mach.bus.usbhs.detach();
                        fault_events.push(format!("{elapsed_us}us:usb_detach"));
                    } else {
                        mach.bus.usbhs.attach();
                        fault_events.push(format!("{elapsed_us}us:usb_attach"));
                    }
                }

                mach.run_us(slice);
                elapsed_us += slice;

                if mach.bus.bor_active && !prev_bor {
                    bor_events += 1;
                }
                prev_bor = mach.bus.bor_active;
                if mach.bus.sys.reset_flag != prev_rst {
                    resets += 1;
                    prev_rst = mach.bus.sys.reset_flag;
                }
            }

            if vdd_dropped {
                mach.set_vdd_mv(3300);
            }

            unique_pcs.insert(mach.cpu.pc);
            let unk = mach.bus.unknown_mmio.len();
            let cont = mach.bus.gpio.contention_log.len();
            let fcuts = mach.bus.flash_ctrl.interrupted_ops as u64;
            total_unknown_mmio += unk;
            total_contentions += cont;
            total_flash_cuts += fcuts;

            outcomes.push(FuzzRunOutcome {
                seed,
                final_pc: mach.cpu.pc,
                cycles: mach.bus.total_cycles,
                unknown_mmio_count: unk,
                contention_count: cont,
                flash_interrupted_ops: fcuts,
                bor_events,
                resets,
                fault_events,
            });
        }

        FuzzReport {
            runs,
            unique_final_pcs: unique_pcs.len(),
            total_unknown_mmio,
            total_contentions,
            total_flash_cuts,
            outcomes,
        }
    }
}
