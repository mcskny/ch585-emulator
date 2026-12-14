# Changelog

All notable changes to `ch585-emulator` are documented in this file.

## [0.3.0] — 2026-12-14

### Added
- **Web Workbench Upgrade (`ch585-wasm/src/lib.rs`, `web/`)**: Added `ch585_mmio_read32`/`ch585_mmio_write32` and `ch585_set_profiler_enabled` exports (ABI v2 compatible), interactive MMIO Register Inspector, live Function & ISR Profiler panel, and visual 4×28 LCD segment + 32-bit LED matrix display.
- **Hardware I2C & `MultiChipCluster` I2C Bus (`peripherals/i2c.rs`, `cluster.rs`)**: Added I2C peripheral (`0x4000_4800`, IRQ 30) supporting Master/Slave, 7/10-bit addressing, dual-address + general call, PEC CRC-8, `I2cSlave`/`I2cMemorySlave` traits, and multi-chip `I2cBus` with clock stretching.
- **USB Full-Speed (`USB1`) & SOF-Paced Isochronous Endpoints (`peripherals/usbfs.rs`, `peripherals/usbhs.rs`)**: Added `USB1` (`0x4000_8000`, IRQ 22) with EP0–EP7, virtual FS host FSM, hot-plug/suspend/resume, and SOF-paced ISO IN/OUT support on both `USB2` (125 µs microframe) and `USB1` (1 ms frame).
- **Hardware LED Dot-Matrix & LCD Segment Drivers (`peripherals/led.rs`, `peripherals/lcd.rs`)**: Added LED controller (`0x4000_F000`, IRQ 39, FIFO + single/loop DMA, 1/2/4/8 channels) and LCD segment controller (`0x4000_6000`, 1/2–1/4 duty, SEG0..27 × COM0..3).
- **Physical TouchKey Capacitive Sensing (`peripherals/adc.rs`)**: Replaced the TouchKey stub with a charge-transfer capacitance model (`touch_base_pf`, `touch_delta_pf`, `nfc_energy_mv`, active shielding, and TKEY DMA).
- **RISC-V Debug Module & GDB RSP Server (`debug.rs`, `ch585-cli`)**: Added `DebugModule`, `DebugSession`, GDB Remote Serial Protocol (`serve_gdb_tcp` / `serve_gdb_listener`), hardware data watchpoints (`Z2`/`Z3`/`Z4`), and `--gdb <host:port>` CLI flag.
- **USB 2.0 High-Speed Host Mode (`peripherals/usbhs.rs`)**: Added `U2H_*` (`0x4000_9100..=0x4000_913F`, IRQ 38) root port connect/reset/SOF state machine and DMA `PID_SETUP`/`PID_IN`/`PID_OUT` transfers via `UsbHostVirtualDev`.
- **NFC-A ISO14443-3A Peripheral & `MultiChipCluster` NFC Link (`peripherals/nfc.rs`, `cluster.rs`)**: Added `Nfc` (`0x4000_E000..=0x4000_E3FF`, IRQ 36, gated by `RB_CLK_OFF_NFC`), `NfcTag` (`REQA`/`WUPA`/`ANTICOLLISION`/`SELECT`/`READ`/`WRITE`/`HLTA` + `iso14443a_crc`), `NfcLink` cluster energy coupling into ADC channel `0x10`, and frame exchange.
- **Deterministic Fault-Injection Fuzzer & CLI Cluster Runner (`fuzz.rs`, `ch585-cli/src/cluster_cli.rs`)**: Added `FaultFuzzer` (`--fuzz <seed> --fuzz-runs <N>`) and JSON topology multi-chip CLI runner (`--cluster <topology.json>`).
- **Advanced GDB Monitor & Multi-Chip Debugging (`debug.rs`, `docs/vscode-launch.json`)**: Added `monitor pin|adc|tkey|nfc|periph` commands, `ClusterDebugSession` mapping chips to GDB threads (`1..=N`), and a VS Code debug template.
- **Protocol Bridges Deepening (`ble_stub.rs`, `nfc.rs`, `usbhs.rs`, `spi.rs`, `uart.rs`, `cluster.rs`)**: Added `libCH58x_NFCA.a` ELF symbol bridge (`nfca_pcd_*` + `pcd_end_cb` trampoline), `MultiChipCluster::connect_usb()` Host↔Device SRAM DMA bridge (`UsbLink`), SPI Slave mode (`RB_SPI_MODE_SLAVE`) with full-duplex cluster exchange, and UART RTS/CTS hardware auto-flow control (`RB_MCR_AU_FLOW_EN`, `RB_MSR_CTS_CHG` RZ).
- **`ch585-wasm`, Web UI & CLI Stimuli (`ch585-wasm/src/lib.rs`, `web/`, `ch585-cli/src/scenario.rs`)**: Added `ch585_set_touch_pf` and `ch585_nfc_set_field_mv` WASM exports, extended `ch585_build_snapshot` JSON and browser workbench UI with live `I2C`/`USB1`/`U2H`/`LED`/`LCD`/`TouchKey`/`NFC-A` telemetry and controls, and added `tkey` and `nfc` timed stimuli (`--at` / `--scenario`) in `ch585-cli`.
- **`MultiChipCluster` SPI Bridge & Parallel Execution (`cluster.rs`, `ext.rs`)**: Added `SpiWire` (`connect_spi` / `connect_spi_duplex`), `Send` bounds on `ExternalDevice` and callbacks, and `MultiChipCluster::run_us_parallel()` using `std::thread::scope` per quantum.

## [0.2.1] — 2026-11-29

### Changed
- **Standalone Repository Polish**: Clarified `ch585-boards` as a reference `ExternalDevice` external-board plugin in `README.md`.
- **CLI & Test Cleanup**: Removed the legacy `--senaryo` alias from `ch585-cli` (leaving `--scenario`) and renamed the optional external-firmware acceptance test to `test_phase5_external_firmware_parity_and_speed` with `CH585_EXTERNAL_ELF`.
- Added `CHANGELOG.md`.

## [0.2.0] — 2026-11-27

### Added
- **Exact BLE/RF Hook Dispatch (`ble_stub.rs`, `cpu/mod.rs`, `soc.rs`)**: Replaced coarse `min_pc..=max_pc` span checks (`in_hook_range`) with a 4096-bit Bloom filter + sorted `(pc, BleHookKind)` table (`has_hook_at` / `lookup_hook`). Prevents basic-block collapse to 1-instruction execution when hooks span Flash and `.highcode` SRAM.
- **Timer & ADC Level-IRQ Fast Paths (`peripherals/tmr.rs`, `peripherals/adc.rs`)**: Added `irq_dirty` tracking so stopped timers and idle ADC instances skip redundant `PFIC::sync_level_irq()` work on peripheral ticks.
- **Native `u64` Peripheral & Batch Timing (`soc.rs`)**: Replaced `u128` cycle-to-nanosecond division in `SysBus::step_peripherals()` and `< 200 s` `run_batch_inner()` windows with exact native `u64` arithmetic.
- **2.4 GHz Medium Event Horizon & Zero-Allocation Fast Path (`rf.rs`, `cluster.rs`)**: Added `RfState::has_pending_tx()`, `RfMedium::next_event_ns()`, and `MultiChipCluster::next_rf_event_ns()` so external schedulers can clamp idle intervals without missing DMA TX, in-flight deliveries, or timeouts.
- **MCU Regression Tests (`phase7_hook_dispatch_and_rf_horizon_tests.rs`)**: Verified Flash+SRAM hook dispatch parity, `RfMedium::next_event_ns()` accuracy, and `Timer`/`Adc` `irq_dirty` IRQ preservation.

## [0.1.0] — 2026-11-25

### Added
- Initial public baseline of the CH585M (`QingKe V3C`) RISC-V MCU emulator (`ch585-core`), reference board plugin (`ch585-boards`), CLI runner (`ch585-cli`), WebAssembly bindings (`ch585-wasm`), and interactive browser workbench (`web/`).
- Cycle-exact batch IRQ clamping, USB-active `Idle` fast-forward, QingKe V3C HPE unstack bypass (`INTSYSCR` bit 5), nested trap CSR stacking, and `SysTick->CTLR` bit-31 SWI support.
