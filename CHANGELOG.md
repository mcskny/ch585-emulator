# Changelog

All notable changes to `ch585-emulator` are documented in this file.

## [0.2.1] — 2026-11-29

### Changed
- **Standalone Repository Polish**: Documented current project status (paused in low-maintenance mode pending physical CH585M silicon validation) and clarified `ch585-boards` as a reference `ExternalDevice` external-board plugin in `README.md`.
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
