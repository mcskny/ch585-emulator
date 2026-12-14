use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};

use ch585_core::debug::{
    format_rsp_packet, parse_rsp_packet, serve_gdb_listener, DebugModule, DebugSession,
    GdbAction, StopReason, DMI_ABSTRACTCS, DMI_COMMAND, DMI_DATA0, DMI_DMCONTROL, DMI_DMSTATUS,
};
use ch585_core::soc::Ch585Machine;

fn write_flash_u32(mach: &mut Ch585Machine, addr: u32, insn: u32) {
    let p = addr as usize;
    mach.bus.flash[p..p + 4].copy_from_slice(&insn.to_le_bytes());
    mach.bus.flash_version = mach.bus.flash_version.wrapping_add(1);
}

#[test]
fn test_riscv_dm_swd_dmi_halt_abstract_regs_and_reset() {
    let mut mach = Ch585Machine::new();
    let mut dm = DebugModule::new();

    // Must reject abstract command while hart is running
    dm.dmi_write(&mut mach, DMI_COMMAND, (1 << 17) | 0x1005);
    assert_ne!((dm.dmi_read(DMI_ABSTRACTCS) >> 8) & 0x07, 0);
    dm.dmi_write(&mut mach, DMI_ABSTRACTCS, 0x07 << 8); // RW1C cmderr
    assert_eq!((dm.dmi_read(DMI_ABSTRACTCS) >> 8) & 0x07, 0);

    // Halt via DMCONTROL bit 31
    dm.dmi_write(&mut mach, DMI_DMCONTROL, (1 << 31) | 1);
    assert_ne!(dm.dmi_read(DMI_DMSTATUS) & (1 << 8), 0); // anyhalted

    // Write x5 = 0x1234_5678 and read back via abstract command
    dm.dmi_write(&mut mach, DMI_DATA0, 0x1234_5678);
    dm.dmi_write(&mut mach, DMI_COMMAND, (1 << 17) | (1 << 16) | 0x1005);
    assert_eq!(mach.cpu.regs[5], 0x1234_5678);

    dm.dmi_write(&mut mach, DMI_DATA0, 0);
    dm.dmi_write(&mut mach, DMI_COMMAND, (1 << 17) | 0x1005);
    assert_eq!(dm.dmi_read(DMI_DATA0), 0x1234_5678);

    // Write/read dpc (0x07B1)
    dm.dmi_write(&mut mach, DMI_DATA0, 0x0000_0100);
    dm.dmi_write(&mut mach, DMI_COMMAND, (1 << 17) | (1 << 16) | 0x07B1);
    assert_eq!(mach.cpu.pc, 0x0000_0100);

    // Resume via DMCONTROL bit 30, then ndmreset
    dm.dmi_write(&mut mach, DMI_DMCONTROL, (1 << 30) | 1);
    assert_eq!(dm.dmi_read(DMI_DMSTATUS) & (1 << 8), 0);
    assert_ne!(dm.dmi_read(DMI_DMSTATUS) & (1 << 16), 0); // resumeack

    dm.dmi_write(&mut mach, DMI_DMCONTROL, (1 << 1) | 1);
    assert_eq!(mach.cpu.pc, 0);
}

#[test]
fn test_gdb_rsp_registers_memory_breakpoints_and_monitor() {
    let mut mach = Ch585Machine::new();
    // 0x00: addi x1, x0, 1 (0x00100093)
    // 0x04: addi x1, x1, 2 (0x00208093)
    // 0x08: addi x1, x1, 3 (0x00308093)
    // 0x0C: jal  x0, 0     (0x0000006f)
    write_flash_u32(&mut mach, 0x00, 0x0010_0093);
    write_flash_u32(&mut mach, 0x04, 0x0020_8093);
    write_flash_u32(&mut mach, 0x08, 0x0030_8093);
    write_flash_u32(&mut mach, 0x0C, 0x0000_006f);

    let mut dbg = DebugSession::new();
    assert_eq!(dbg.handle_packet(&mut mach, "?"), GdbAction::Reply("T05".into()));
    assert!(matches!(dbg.handle_packet(&mut mach, "qSupported"), GdbAction::Reply(s) if s.contains("hwbreak+")));
    assert!(matches!(dbg.handle_packet(&mut mach, "qXfer:features:read:target.xml:0,fff"), GdbAction::Reply(s) if s.contains("riscv:rv32")));

    // Single step -> executes 0x00 -> x1 == 1, pc == 0x04
    assert_eq!(dbg.handle_packet(&mut mach, "s"), GdbAction::Reply("T05".into()));
    assert_eq!(mach.cpu.regs[1], 1);
    assert_eq!(mach.cpu.pc, 0x04);

    // Insert breakpoint at 0x08 and continue
    assert_eq!(dbg.handle_packet(&mut mach, "Z0,8,4"), GdbAction::Reply("OK".into()));
    assert_eq!(dbg.handle_packet(&mut mach, "c"), GdbAction::Reply("T05".into()));
    assert_eq!(dbg.last_stop, StopReason::Breakpoint(0x08));
    assert_eq!(mach.cpu.regs[1], 3);
    assert_eq!(mach.cpu.pc, 0x08);

    // Write & read SRAM memory via M / m
    assert_eq!(dbg.handle_packet(&mut mach, "M20000100,4:deadbeef"), GdbAction::Reply("OK".into()));
    assert_eq!(dbg.handle_packet(&mut mach, "m20000100,4"), GdbAction::Reply("deadbeef".into()));

    // Read PC via p20 (reg 32 = 0x20)
    assert_eq!(dbg.handle_packet(&mut mach, "p20"), GdbAction::Reply("08000000".into()));

    // Monitor reset ("reset" -> 7265736574)
    assert!(matches!(dbg.handle_packet(&mut mach, "qRcmd,7265736574"), GdbAction::Reply(s) if !s.is_empty()));
    assert_eq!(mach.cpu.pc, 0);
}

#[test]
fn test_gdb_rsp_tcp_loopback_session() {
    let mut mach = Ch585Machine::new();
    write_flash_u32(&mut mach, 0x00, 0x0070_0093); // addi x1, x0, 7
    write_flash_u32(&mut mach, 0x04, 0x0000_006f); // jal x0, 0

    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();

    let client_handle = std::thread::spawn(move || {
        let mut client = TcpStream::connect(addr).unwrap();
        let read_reply = |c: &mut TcpStream| -> String {
            let mut buf = [0u8; 512];
            let mut acc = String::new();
            loop {
                let n = c.read(&mut buf).unwrap();
                assert!(n > 0);
                acc.push_str(&String::from_utf8_lossy(&buf[..n]));
                if let Some(p) = parse_rsp_packet(&acc) {
                    return p.to_string();
                }
            }
        };

        client.write_all(format_rsp_packet("s").as_bytes()).unwrap();
        assert_eq!(read_reply(&mut client), "T05");

        client.write_all(format_rsp_packet("p1").as_bytes()).unwrap();
        assert_eq!(read_reply(&mut client), "07000000");

        client.write_all(format_rsp_packet("D").as_bytes()).unwrap();
        assert_eq!(read_reply(&mut client), "OK");
    });

    serve_gdb_listener(&mut mach, listener).unwrap();
    client_handle.join().unwrap();
    assert_eq!(mach.cpu.regs[1], 7);
}

#[test]
fn test_gdb_rsp_data_watchpoints_write_read_access() {
    let mut mach = Ch585Machine::new();
    // Pre-seed 0x2000_0204 with 0x12345678
    mach.bus.sram[0x204..0x208].copy_from_slice(&0x1234_5678u32.to_le_bytes());

    let prog = [
        0x2000_00B7u32, // lui x1, 0x20000
        0x02A0_0113u32, // addi x2, x0, 42
        0x2020_A023u32, // sw x2, 0x200(x1)
        0x2040_A183u32, // lw x3, 0x204(x1)
        0x0000_006Fu32, // j .
    ];
    for (i, w) in prog.iter().enumerate() {
        mach.bus.flash[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
    }

    let mut sess = DebugSession::new();
    // Set write watchpoint at 0x2000_0200 (4 bytes) and read watchpoint at 0x2000_0204 (4 bytes)
    assert_eq!(
        sess.handle_packet(&mut mach, "Z2,20000200,4"),
        GdbAction::Reply("OK".to_string())
    );
    assert_eq!(
        sess.handle_packet(&mut mach, "Z3,20000204,4"),
        GdbAction::Reply("OK".to_string())
    );

    // Continue should stop on write to 0x2000_0200
    assert_eq!(
        sess.handle_packet(&mut mach, "c"),
        GdbAction::Reply("T05watch:20000200;".to_string())
    );
    assert_eq!(
        u32::from_le_bytes(mach.bus.sram[0x200..0x204].try_into().unwrap()),
        42
    );

    // Continue again should stop on read from 0x2000_0204
    assert_eq!(
        sess.handle_packet(&mut mach, "c"),
        GdbAction::Reply("T05rwatch:20000204;".to_string())
    );
    assert_eq!(mach.cpu.regs[3], 0x1234_5678);

    // Clear watchpoints and verify watch_active is disabled
    assert_eq!(
        sess.handle_packet(&mut mach, "z2,20000200,4"),
        GdbAction::Reply("OK".to_string())
    );
    assert_eq!(
        sess.handle_packet(&mut mach, "z3,20000204,4"),
        GdbAction::Reply("OK".to_string())
    );
    assert!(!mach.bus.watch_active);
}

fn encode_hex(s: &str) -> String {
    let mut out = String::with_capacity(s.len() * 2);
    for b in s.as_bytes() {
        out.push_str(&format!("{b:02x}"));
    }
    out
}

#[test]
fn test_gdb_monitor_pin_adc_tkey_nfc_and_periph_commands() {
    let mut mach = Ch585Machine::new();
    let mut sess = DebugSession::new();

    for cmd in [
        "pin PB9 high",
        "adc 2 2450",
        "tkey 4 11.5",
        "nfc 1900",
        "periph",
    ] {
        let pkt = format!("qRcmd,{}", encode_hex(cmd));
        let GdbAction::Reply(hex_reply) = sess.handle_packet(&mut mach, &pkt) else {
            panic!("Expected Reply for monitor {cmd}");
        };
        assert!(!hex_reply.is_empty());
    }

    assert_ne!(mach.bus.gpio.effective_pb_pin() & (1 << 9), 0);
    assert!((mach.bus.adc.touch_delta_pf[4] - 11.5).abs() < 1e-4);
    assert_eq!(mach.bus.nfc.external_field_mv, 1900);
    assert_eq!(mach.bus.adc.nfc_energy_mv, 1900);
}

#[test]
fn test_cluster_debug_session_multichip_thread_switching() {
    use ch585_core::cluster::MultiChipCluster;
    use ch585_core::debug::ClusterDebugSession;

    let mut cluster = MultiChipCluster::new();
    for i in 0..2 {
        let mut m = Ch585Machine::new();
        // `addi x1, x0, (10 + i)`
        let insn = 0x0000_0093u32 | (((10 + i as u32) & 0xFFF) << 20);
        m.bus.flash[0..4].copy_from_slice(&insn.to_le_bytes());
        cluster.add_chip(format!("c{i}"), m);
    }

    let mut csess = ClusterDebugSession::new(2);
    assert_eq!(
        csess.handle_packet(&mut cluster, "qfThreadInfo"),
        GdbAction::Reply("m1,2".to_string())
    );
    assert_eq!(
        csess.handle_packet(&mut cluster, "qsThreadInfo"),
        GdbAction::Reply("l".to_string())
    );

    // Step thread 1 (chip 0)
    assert_eq!(
        csess.handle_packet(&mut cluster, "Hc1"),
        GdbAction::Reply("OK".to_string())
    );
    assert_eq!(
        csess.handle_packet(&mut cluster, "s"),
        GdbAction::Reply("T05".to_string())
    );
    assert_eq!(cluster.chip(0).cpu.regs[1], 10);
    assert_eq!(cluster.chip(1).cpu.regs[1], 0);

    // Switch to thread 2 (chip 1) and step
    assert_eq!(
        csess.handle_packet(&mut cluster, "Hg2"),
        GdbAction::Reply("OK".to_string())
    );
    assert_eq!(
        csess.handle_packet(&mut cluster, "Hc2"),
        GdbAction::Reply("OK".to_string())
    );
    assert_eq!(
        csess.handle_packet(&mut cluster, "qC"),
        GdbAction::Reply("QC2".to_string())
    );
    assert_eq!(
        csess.handle_packet(&mut cluster, "s"),
        GdbAction::Reply("T05".to_string())
    );
    assert_eq!(cluster.chip(1).cpu.regs[1], 11);
    assert_eq!(
        csess.handle_packet(&mut cluster, "p1"),
        GdbAction::Reply("0b000000".to_string())
    );
}
