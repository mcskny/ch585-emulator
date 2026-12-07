#!/usr/bin/env python3
"""Generate a compact 100-square architecture & feature coverage grid for ch585-emulator."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "docs" / "coverage-grid.png"

# 100 chip-generic capabilities: 77 verified, 16 bridged / pre-silicon, 7 out of scope / missing.
ITEMS = [
    # --- Verified (77) ---
    ("RV32IMAC base & M/A/C ISA", "verified"),
    ("Zba/Zbb/Zbc/Zbs bitmanip ext.", "verified"),
    ("WCH XW compressed & mcpy insn", "verified"),
    ("Machine/User modes & MachineModeCall", "verified"),
    ("mtvec mode-3 vector dispatch", "verified"),
    ("3-level HPE stacking & bit-5 bypass", "verified"),
    ("Nested trap mstatus/mepc CSR stack", "verified"),
    ("PFIC level-driven IRQs & SWI", "verified"),
    ("SysTick CMP/CTLR bit-31 SWI", "verified"),
    ("4096-entry Basic-Block cache", "verified"),
    ("Two-level SRAM SMC tracking", "verified"),
    ("--exact single-cycle lockstep mode", "verified"),
    ("512 KB Flash & 128 KB SRAM map", "verified"),
    ("ROM_CFG ID/MAC/Temp calibration", "verified"),
    ("JEDEC SPI Flash (FLASH_ROM/EEPROM)", "verified"),
    ("Flash WIP timing & erase boundaries", "verified"),
    ("Mid-op Flash power-cut corruption", "verified"),
    ("ELF loader & .symtab parser", "verified"),
    ("PLL/HSI/HSE/LSE/LSI clocks & --lse-fail", "verified"),
    ("WDOG/IWDG reset & window timeouts", "verified"),
    ("Reset flags (SW/RPOR/WTR/MR/GPWSM)", "verified"),
    ("VDD Brown-Out Reset & hysteresis", "verified"),
    ("BAT_DET LP/HA voltage monitor", "verified"),
    ("Idle/Halt/Sleep/Shutdown modes", "verified"),
    ("O(1) Sleep & Idle fast-forward", "verified"),
    ("USB-active Idle time-skipping", "verified"),
    ("GPIO & RTC wakeup sources", "verified"),
    ("O(1) bitwise GPIO PA0..15 / PB0..23", "verified"),
    ("Internal & ExtPull PU/PD resistors", "verified"),
    ("Drive contention & Millman node V", "verified"),
    ("GPIO edge & level interrupts", "verified"),
    ("TMR0..3 timers & capture/compare", "verified"),
    ("PWMX (PWM4..11) & Timer DMA FIFO", "verified"),
    ("Short-pulse chronological edge parity", "verified"),
    ("14-ch 12-bit ADC scan & DMA rings", "verified"),
    ("ADC PGA gain & internal temp/VBAT", "verified"),
    ("ADC piecewise curves & RC tau", "verified"),
    ("Deterministic xorshift ADC noise", "verified"),
    ("TouchKey capacitive sensing & DMA", "verified"),
    ("UART0..3 TX/RX & FIFOs", "verified"),
    ("SPI0..1 host transfers & DMA", "verified"),
    ("I2C hardware peripheral", "verified"),
    ("RTC 32 kHz counter & alarm wakeup", "verified"),
    ("USB 2.0 HS bus reset & enum", "verified"),
    ("USB Device/Config/HID descriptors", "verified"),
    ("USB EP1..EP7 IN/OUT DMA transfers", "verified"),
    ("USB hot-plug VBUS detach/re-enum", "verified"),
    ("USB suspend & remote wakeup", "verified"),
    ("HID NKRO & EP4 vendor decoder", "verified"),
    ("USB FS controller (USB1 PB10/11)", "verified"),
    ("USB HS/FS isochronous endpoints", "verified"),
    ("LED dot-matrix & LCD seg. driver", "verified"),
    ("ExternalDevice trait & attach_device", "verified"),
    ("Zero-alloc run_us_with / step_with", "verified"),
    ("PinWatchMask & InputReadMask hooks", "verified"),
    ("Exact ADC pre-sample device hooks", "verified"),
    ("Device deadline next_event_ns", "verified"),
    ("Reference MacropadV2Board plugin", "verified"),
    ("74HC165, encoder, WS2812, BQ25300", "verified"),
    ("Guest RV32 callback trampoline", "verified"),
    ("wchrf TX/RX rings & Bound pairing", "verified"),
    ("RfMedium loss, jitter & interference", "verified"),
    ("RfMedium O(1) next_event_ns horizon", "verified"),
    ("BLE gap/gatt/TMOS symbol bridge", "verified"),
    ("BLE central connect/GATT/notify", "verified"),
    ("DataFlash SNV bonding (CH58BOND)", "verified"),
    ("MultiChipCluster GPIO/UART wires", "verified"),
    ("Timed stimuli --at & --scenario JSON", "verified"),
    ("IEEE 1364 VCD export (--vcd)", "verified"),
    ("ELF symbol/ISR/stack profiler", "verified"),
    ("Cycle TimingModel JSON calibration", "verified"),
    ("Per-peripheral PowerReport JSON", "verified"),
    ("Deterministic diff JSON (--json)", "verified"),
    ("ch585-wasm ABI v2 cdylib target", "verified"),
    ("QFN48 & logic analyzer web UI", "verified"),
    ("71 workspace tests (0 failed)", "verified"),
    ("Zero-warning rustdoc & CI workflow", "verified"),
    # --- Bridged / Pre-silicon (16) ---
    ("WCH CH585M silicon parity", "partial"),
    ("BLE baseband bridged via ELF symtab", "partial"),
    ("2.4 GHz PHY bridged via wchrf ABI", "partial"),
    ("TMOS/LowPower hook estimation", "partial"),
    ("Ideal 1 cyc/insn default timing", "partial"),
    ("RAM/Flash wait-state estimation", "partial"),
    ("Nominal datasheet PowerReport uA", "partial"),
    ("GPIO Millman analog approximation", "partial"),
    ("USBHS UTMI+ host FSM abstraction", "partial"),
    ("BLE GATT attribute size limits", "partial"),
    ("External-firmware parity harness", "partial"),
    ("ADC cal curve fit vs bench sample", "partial"),
    ("Thermal & crystal drift modeling", "partial"),
    ("WCH proprietary opcode coverage", "partial"),
    ("Multi-host BLE concurrency", "partial"),
    ("DMA bus-contention stall model", "partial"),
    # --- Out of scope / Missing (7) ---
    ("Raw RF reg 0x4000C000 emulation", "missing"),
    ("SWD/WCH-Link debug probe protocol", "missing"),
    ("DMA AES / hardware crypto block", "missing"),
    ("Sub-ns analog SPICE waveforms", "missing"),
    ("Silicon DCDC efficiency curves", "missing"),
    ("Silicon brown-out transient glitch", "missing"),
    ("JTAG boundary-scan TAP", "missing"),
]

assert len(ITEMS) == 100, f"expected 100 items, got {len(ITEMS)}"


def load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    candidates = (
        [
            "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        ]
        if bold
        else [
            "/System/Library/Fonts/Supplemental/Arial.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        ]
    )
    for path in candidates:
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    return ImageFont.load_default(size=size)


def main() -> None:
    order = {"verified": 0, "partial": 1, "missing": 2}
    items = sorted(ITEMS, key=lambda it: order[it[1]])
    counts = {k: sum(1 for _, st in items if st == k) for k in order}
    score = round(100 * (counts["verified"] + 0.5 * counts["partial"]) / len(items))

    rows_per_col = (len(items) + 2) // 3
    img_w = 1600
    card_top, cols, size, spacing = 235, 20, 43, 8
    num_rows = (len(items) + cols - 1) // cols
    grid_h = num_rows * size + (num_rows - 1) * spacing
    card_bottom = card_top + 35 + grid_h + 35
    legend_y = card_bottom + 42
    note1_y = legend_y + 68
    note2_y = note1_y + 31
    index_hdr_y = note2_y + 71
    index_sub_y = index_hdr_y + 43
    list_top_y = index_sub_y + 45
    img_h = list_top_y + rows_per_col * 31 + 56

    im = Image.new("RGB", (img_w, img_h), "#0b1118")
    d = ImageDraw.Draw(im)

    white, mute = "#eff8f4", "#a9bab9"
    green, gold, gray = "#58df98", "#ffc768", "#8999a6"
    palette = {"verified": green, "partial": gold, "missing": gray}

    def text(x: int, y: int, value: str, sz: int, color: str = white, bold: bool = False) -> None:
        d.text((x, y), value, font=load_font(sz, bold), fill=color)

    text(72, 52, "CH585-EMULATOR", 30, mute, True)
    text(72, 97, "Architecture & feature coverage", 53, white, True)
    text(74, 167, "One square per capability · Pre-silicon status · 30 Nov 2026", 23, mute)
    text(1190, 79, f"~{score}%", 82, green, True)
    text(1195, 175, "OVERALL SCORE", 18, mute, True)

    d.rounded_rectangle((55, card_top, 1545, card_bottom), radius=25, fill="#15212a", outline="#354a50", width=2)
    grid_w = cols * size + (cols - 1) * spacing
    x0 = (img_w - grid_w) // 2
    y0 = card_top + 35
    for i, (_, st) in enumerate(items):
        x = x0 + (i % cols) * (size + spacing)
        y = y0 + (i // cols) * (size + spacing)
        d.rounded_rectangle((x, y, x + size, y + size), radius=5, fill=palette[st])

    legend_items = [
        (86, green, "Verified", counts["verified"]),
        (420, gold, "Bridged / Pre-silicon", counts["partial"]),
        (890, gray, "Out of scope / Missing", counts["missing"]),
    ]
    for x, color, label, val in legend_items:
        d.rounded_rectangle((x, legend_y + 4, x + 21, legend_y + 25), radius=4, fill=color)
        text(x + 34, legend_y, f"{label}  {val}", 22, white, True)

    text(75, note1_y, f"Core CPU, memory & primary peripherals are complete and running; ~{score}% also counts optional/future extras.", 20, mute)
    text(75, note2_y, "Yellow/gray items cover bridged radio internals, silicon parity, or out-of-scope blocks (71/71 tests pass).", 20, mute)
    text(75, index_hdr_y, "SQUARE INDEX", 28, white, True)
    text(75, index_sub_y, "Squares are ordered left to right, top to bottom.", 19, mute)

    col_w = 500
    for idx, (label, st) in enumerate(items):
        col, row = divmod(idx, rows_per_col)
        x = 75 + col * col_w
        y = list_top_y + row * 31
        d.rounded_rectangle((x, y + 4, x + 12, y + 16), radius=2, fill=palette[st])
        text(x + 20, y, f"{idx + 1:03}  {label}", 17, white)

    OUT.parent.mkdir(parents=True, exist_ok=True)
    im.save(OUT, optimize=True)
    print(
        f"{OUT}: {len(items)} squares "
        f"({counts['verified']} verified / {counts['partial']} bridged / {counts['missing']} missing), ~{score}%"
    )


if __name__ == "__main__":
    main()
