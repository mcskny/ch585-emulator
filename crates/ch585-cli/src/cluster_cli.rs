use std::fs;
use std::time::Instant;

use ch585_core::cluster::{GpioPinRef, MultiChipCluster};
use ch585_core::json::{parse_json, JsonValue};
use ch585_core::rf::RfMediumConfig;
use ch585_core::soc::Ch585Machine;

use crate::scenario::{parse_pin_drive_val, parse_pin_name};

#[derive(Debug, Clone)]
pub struct ChipRunSummary {
    pub name: String,
    pub pc: u32,
    pub cycles: u64,
    pub uart_tx_bytes: usize,
    pub pa_pin: u16,
    pub pb_pin: u32,
    pub unknown_mmio: usize,
    pub nfc_rx_frames: usize,
}

#[derive(Debug, Clone)]
pub struct ClusterRunSummary {
    pub sim_time_ns: u64,
    pub wall_ms: f64,
    pub parallel: bool,
    pub chips: Vec<ChipRunSummary>,
}

impl ClusterRunSummary {
    pub fn to_json(&self) -> JsonValue {
        let chips = self
            .chips
            .iter()
            .map(|c| {
                JsonValue::Object(vec![
                    ("name".into(), JsonValue::Str(c.name.clone())),
                    ("pc".into(), JsonValue::Str(format!("0x{:08x}", c.pc))),
                    ("cycles".into(), JsonValue::Number(c.cycles as f64)),
                    (
                        "uart_tx_bytes".into(),
                        JsonValue::Number(c.uart_tx_bytes as f64),
                    ),
                    ("pa_pin".into(), JsonValue::Number(c.pa_pin as f64)),
                    ("pb_pin".into(), JsonValue::Number(c.pb_pin as f64)),
                    (
                        "unknown_mmio".into(),
                        JsonValue::Number(c.unknown_mmio as f64),
                    ),
                    (
                        "nfc_rx_frames".into(),
                        JsonValue::Number(c.nfc_rx_frames as f64),
                    ),
                ])
            })
            .collect();

        JsonValue::Object(vec![
            ("sim_time_ns".into(), JsonValue::Number(self.sim_time_ns as f64)),
            ("wall_ms".into(), JsonValue::Number(self.wall_ms)),
            ("parallel".into(), JsonValue::Bool(self.parallel)),
            ("chips".into(), JsonValue::Array(chips)),
        ])
    }

    pub fn print_text(&self) {
        println!(
            "=== MultiChipCluster ({} chips, {}us, parallel={}, wall={:.2}ms) ===",
            self.chips.len(),
            self.sim_time_ns / 1_000,
            self.parallel,
            self.wall_ms
        );
        for (i, c) in self.chips.iter().enumerate() {
            println!(
                "  [{i}] {} | PC=0x{:08X} Cycles={} PA=0x{:04X} PB=0x{:06X} UartTX={}B NfcRX={} UnkMMIO={}",
                c.name, c.pc, c.cycles, c.pa_pin, c.pb_pin, c.uart_tx_bytes, c.nfc_rx_frames, c.unknown_mmio
            );
        }
    }
}

fn parse_chip_pin(s: &str) -> Result<GpioPinRef, String> {
    let (c_s, p_s) = s
        .split_once(':')
        .ok_or_else(|| format!("Invalid chip:pin '{s}'"))?;
    let chip = c_s
        .trim()
        .parse::<usize>()
        .map_err(|_| format!("Bad chip index '{c_s}'"))?;
    let (port, idx) = parse_pin_name(p_s).ok_or_else(|| format!("Bad pin '{p_s}'"))?;
    Ok(GpioPinRef::new(chip, port, idx))
}

fn parse_chip_idx(s: &str) -> Result<(usize, usize), String> {
    let (c_s, i_s) = s
        .split_once(':')
        .ok_or_else(|| format!("Invalid chip:idx '{s}'"))?;
    let chip = c_s
        .trim()
        .parse::<usize>()
        .map_err(|_| format!("Bad chip index '{c_s}'"))?;
    let idx = i_s
        .trim()
        .parse::<usize>()
        .map_err(|_| format!("Bad peripheral index '{i_s}'"))?;
    Ok((chip, idx))
}

pub fn load_and_run_cluster_json(
    json_src: &str,
    ms_override: Option<u64>,
    force_parallel: bool,
) -> Result<ClusterRunSummary, String> {
    let root = parse_json(json_src).map_err(|e| format!("Invalid cluster JSON: {e}"))?;
    let mut rf_cfg = RfMediumConfig::default();
    if let Some(rf) = root.get("rf") {
        if let Some(loss) = rf.get("loss_pct").and_then(|v| v.as_f64()) {
            rf_cfg.packet_loss_pct = loss.clamp(0.0, 100.0) as f32;
        }
        if let Some(delay) = rf.get("delay_us").and_then(|v| v.as_u64()) {
            rf_cfg.delay_us = delay;
        }
        if let Some(jitter) = rf.get("jitter_us").and_then(|v| v.as_u64()) {
            rf_cfg.jitter_us = jitter;
        }
    }

    let mut cluster = MultiChipCluster::with_rf_config(rf_cfg);
    cluster.quantum_us = root
        .get("quantum_us")
        .and_then(|v| v.as_u64())
        .unwrap_or(50)
        .max(1);
    let ms = ms_override.unwrap_or_else(|| root.get("ms").and_then(|v| v.as_u64()).unwrap_or(50));
    let parallel = force_parallel
        || root
            .get("parallel")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

    let chips_arr = root
        .get("chips")
        .and_then(|v| v.as_array())
        .ok_or_else(|| "Cluster JSON missing 'chips' array".to_string())?;
    if chips_arr.is_empty() {
        return Err("Cluster JSON 'chips' array cannot be empty".to_string());
    }

    for (idx, item) in chips_arr.iter().enumerate() {
        let name = item
            .get("name")
            .and_then(|v| v.as_str())
            .map(|s| s.to_string())
            .unwrap_or_else(|| format!("chip-{idx}"));
        let mut mach = Ch585Machine::new();
        if let Some(elf_path) = item.get("elf").and_then(|v| v.as_str()) {
            let bytes = fs::read(elf_path)
                .map_err(|e| format!("Failed to read ELF '{elf_path}' for {name}: {e}"))?;
            mach.load_elf(&bytes)
                .map_err(|e| format!("Failed to load ELF '{elf_path}' for {name}: {e}"))?;
        } else {
            // Idle `j .` loop for synthetic/test topologies without external ELF
            mach.bus.flash[0..4].copy_from_slice(&0x0000_006Fu32.to_le_bytes());
        }
        if let Some(vdd) = item.get("vdd_mv").and_then(|v| v.as_u64()) {
            mach.set_vdd_mv(vdd as i32);
        }
        if let Some(pins) = item.get("pins").and_then(|v| v.as_array()) {
            for p in pins {
                if let Some(spec) = p.as_str() {
                    let (p_s, v_s) = spec
                        .split_once(':')
                        .or_else(|| spec.split_once('='))
                        .ok_or_else(|| format!("Bad pin spec '{spec}'"))?;
                    let (port, pidx) =
                        parse_pin_name(p_s).ok_or_else(|| format!("Bad pin '{p_s}'"))?;
                    let drv =
                        parse_pin_drive_val(v_s).ok_or_else(|| format!("Bad drive '{v_s}'"))?;
                    mach.set_pin_drive(port, pidx, drv);
                }
            }
        }
        cluster.add_chip(name, mach);
    }

    if let Some(wires) = root.get("gpio_wires").and_then(|v| v.as_array()) {
        for w in wires {
            let a = parse_chip_pin(
                w.get("a")
                    .and_then(|v| v.as_str())
                    .ok_or("gpio_wire missing 'a'")?,
            )?;
            let b = parse_chip_pin(
                w.get("b")
                    .and_then(|v| v.as_str())
                    .ok_or("gpio_wire missing 'b'")?,
            )?;
            cluster.connect_gpio(a, b);
        }
    }
    if let Some(wires) = root.get("uart_wires").and_then(|v| v.as_array()) {
        for w in wires {
            let (sc, su) = parse_chip_idx(
                w.get("src")
                    .and_then(|v| v.as_str())
                    .ok_or("uart_wire missing 'src'")?,
            )?;
            let (dc, du) = parse_chip_idx(
                w.get("dst")
                    .and_then(|v| v.as_str())
                    .ok_or("uart_wire missing 'dst'")?,
            )?;
            if w.get("duplex").and_then(|v| v.as_bool()).unwrap_or(true) {
                cluster.connect_uart_duplex(sc, su, dc, du);
            } else {
                cluster.connect_uart(sc, su, dc, du);
            }
        }
    }
    if let Some(wires) = root.get("spi_wires").and_then(|v| v.as_array()) {
        for w in wires {
            let (sc, ss) = parse_chip_idx(
                w.get("src")
                    .and_then(|v| v.as_str())
                    .ok_or("spi_wire missing 'src'")?,
            )?;
            let (dc, ds) = parse_chip_idx(
                w.get("dst")
                    .and_then(|v| v.as_str())
                    .ok_or("spi_wire missing 'dst'")?,
            )?;
            if w.get("duplex").and_then(|v| v.as_bool()).unwrap_or(false) {
                cluster.connect_spi_duplex(sc, ss, dc, ds);
            } else {
                cluster.connect_spi(sc, ss, dc, ds);
            }
        }
    }
    if let Some(buses) = root.get("i2c_buses").and_then(|v| v.as_array()) {
        for b in buses {
            if let Some(arr) = b.as_array() {
                let ids: Vec<usize> = arr
                    .iter()
                    .filter_map(|v| v.as_u64().map(|n| n as usize))
                    .collect();
                cluster.connect_i2c_bus(&ids);
            }
        }
    }
    if let Some(links) = root.get("nfc_links").and_then(|v| v.as_array()) {
        for l in links {
            let pcd = l.get("pcd").and_then(|v| v.as_u64()).ok_or("nfc_link missing 'pcd'")? as usize;
            let picc = l.get("picc").and_then(|v| v.as_u64()).ok_or("nfc_link missing 'picc'")? as usize;
            cluster.connect_nfc(pcd, picc);
        }
    }
    if let Some(links) = root.get("usb_links").and_then(|v| v.as_array()) {
        for l in links {
            let host = l.get("host").and_then(|v| v.as_u64()).ok_or("usb_link missing 'host'")? as usize;
            let dev = l.get("device").and_then(|v| v.as_u64()).ok_or("usb_link missing 'device'")? as usize;
            cluster.connect_usb(host, dev);
        }
    }

    let t0 = Instant::now();
    let total_us = ms.saturating_mul(1_000);
    if parallel {
        cluster.run_us_parallel(total_us);
    } else {
        cluster.run_us(total_us);
    }
    let wall_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let mut chips = Vec::with_capacity(cluster.chips.len());
    for (i, mach) in cluster.chips.iter().enumerate() {
        let uart_tx_bytes: usize = mach.bus.uarts.iter().map(|u| u.tx_log.len()).sum();
        chips.push(ChipRunSummary {
            name: cluster.names[i].clone(),
            pc: mach.cpu.pc,
            cycles: mach.bus.total_cycles,
            uart_tx_bytes,
            pa_pin: mach.bus.gpio.effective_pa_pin(),
            pb_pin: mach.bus.gpio.effective_pb_pin(),
            unknown_mmio: mach.bus.unknown_mmio.len(),
            nfc_rx_frames: mach.bus.nfc.rx_log.len(),
        });
    }

    Ok(ClusterRunSummary {
        sim_time_ns: cluster.sim_time_ns,
        wall_ms,
        parallel,
        chips,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_and_run_two_chip_cluster_topology_json() {
        let json = r#"{
            "quantum_us": 10,
            "ms": 1,
            "parallel": true,
            "chips": [
                { "name": "master", "pins": ["PA0:high"] },
                { "name": "slave" }
            ],
            "gpio_wires": [{ "a": "0:PA0", "b": "1:PA1" }],
            "spi_wires": [{ "src": "0:0", "dst": "1:0", "duplex": true }],
            "i2c_buses": [[0, 1]],
            "nfc_links": [{ "pcd": 0, "picc": 1 }]
        }"#;
        let summary = load_and_run_cluster_json(json, None, false).unwrap();
        assert_eq!(summary.chips.len(), 2);
        assert_eq!(summary.sim_time_ns, 1_000_000);
        assert!(summary.parallel);
        assert_eq!(summary.chips[0].name, "master");
        assert_eq!(summary.chips[1].name, "slave");
    }
}
