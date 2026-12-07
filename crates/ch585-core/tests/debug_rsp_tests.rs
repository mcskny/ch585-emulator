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
