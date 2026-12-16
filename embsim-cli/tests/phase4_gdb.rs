//! Phase 4: GDB remote serial protocol server. Breakpoints, memory and
//! register reads, single step, reverse step/continue, watchpoints, the
//! `monitor` commands, and a full session over TCP.

use embsim_cli::load_elf;
use embsim_core::Machine;
use embsim_debug::rsp::{encode, hex, Decoder, Incoming};
use embsim_debug::{server, Debugger, Stop};
use embsim_peripherals::{Board, BoardConfig, Uart};
use object::{Object, ObjectSection, ObjectSymbol};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::time::Duration;

const HELLO_C_ELF: &[u8] = include_bytes!("fixtures/hello_c.elf");
/// Small snapshot interval so reverse execution crosses several snapshots.
const INTERVAL: u64 = 400;

fn symbol(name: &str) -> u32 {
    let file = object::File::parse(HELLO_C_ELF).expect("elf");
    let addr = file
        .symbols()
        .find(|s| s.name() == Ok(name))
        .unwrap_or_else(|| panic!("symbol {name}"))
        .address();
    u32::try_from(addr).expect("32-bit symbol")
}

fn text_bytes(addr: u32, len: usize) -> Vec<u8> {
    let file = object::File::parse(HELLO_C_ELF).expect("elf");
    let text = file.section_by_name(".text").expect(".text");
    let off = usize::try_from(u64::from(addr) - text.address()).expect("offset");
    text.data().expect("data")[off..off + len].to_vec()
}

fn debugger() -> Debugger {
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, HELLO_C_ELF).expect("load");
    Debugger::new(m, INTERVAL, 4096)
}

/// Send one packet payload; returns the reply payloads as strings.
fn send(d: &mut Debugger, pkt: &str) -> Vec<String> {
    d.handle(pkt.as_bytes(), &mut || false)
        .packets
        .into_iter()
        .map(|p| String::from_utf8(p).expect("utf8"))
        .collect()
}

/// Last reply packet (the stop reply / OK).
fn send1(d: &mut Debugger, pkt: &str) -> String {
    send(d, pkt).pop().expect("a reply")
}

fn le32(s: &str) -> u32 {
    u32::from_str_radix(s, 16).expect("hex").swap_bytes()
}

fn pc(d: &mut Debugger) -> u32 {
    le32(&send1(d, "p20"))
}

fn monitor(d: &mut Debugger, cmd: &str) -> String {
    let out = send(d, &format!("qRcmd,{}", hex(cmd.as_bytes())));
    assert_eq!(out.last().map(String::as_str), Some("OK"));
    let o = out[0].strip_prefix('O').expect("console output");
    let bytes: Vec<u8> = (0..o.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&o[i..i + 2], 16).expect("hex"))
        .collect();
    String::from_utf8(bytes).expect("utf8")
}

fn uart_text(m: &mut Machine) -> String {
    m.bus.device_mut::<Uart>().expect("uart").captured_string()
}

#[test]
fn breakpoint_at_main_and_memory_reads() {
    let mut d = debugger();
    let main = symbol("main");
    assert_eq!(send1(&mut d, &format!("Z0,{main:x},2")), "OK");
    assert_eq!(send1(&mut d, "c"), "T05thread:01;swbreak:;");
    assert_eq!(pc(&mut d), main);
    // `g` lists x0..x31 then pc; x0 is always zero.
    let g = send1(&mut d, "g");
    assert_eq!(g.len(), 33 * 8);
    assert_eq!(&g[..8], "00000000");
    assert_eq!(le32(&g[32 * 8..]), main);

    // Code bytes at main match the ELF image.
    let m = send1(&mut d, &format!("m{main:x},10"));
    assert_eq!(m, hex(&text_bytes(main, 16)));
    // crt0 copied .data: counter == 3.
    assert_eq!(
        send1(&mut d, &format!("m{:x},4", symbol("counter"))),
        "03000000"
    );
    // ... and zeroed .bss.
    assert_eq!(
        send1(&mut d, &format!("m{:x},8", symbol("fib"))),
        "0000000000000000"
    );
    // Unmapped memory is an error, not a crash.
    assert_eq!(send1(&mut d, "m10000000,4"), "E14");
    // Unknown packets get the empty reply.
    assert_eq!(send1(&mut d, "qUnknownThing"), "");
}

#[test]
fn reverse_step_retraces_forward_steps_exactly() {
    let mut d = debugger();
    let main = symbol("main");
    send1(&mut d, &format!("Z0,{main:x},2"));
    send1(&mut d, "c");
    // Step 300 instructions forward, recording the full register file.
    let mut trace = vec![send1(&mut d, "g")];
    for _ in 0..300 {
        assert_eq!(send1(&mut d, "s"), "T05thread:01;");
        trace.push(send1(&mut d, "g"));
    }
    let uart_after = uart_text(&mut d.machine);
    // Reverse-step back to main: every intermediate state matches.
    for expected in trace.iter().rev().skip(1) {
        assert_eq!(send1(&mut d, "bs"), "T05thread:01;");
        assert_eq!(&send1(&mut d, "g"), expected);
    }
    assert_eq!(pc(&mut d), main);
    // Going forward again is deterministic.
    for _ in 0..300 {
        send1(&mut d, "s");
    }
    assert_eq!(&send1(&mut d, "g"), trace.last().expect("trace"));
    assert_eq!(uart_text(&mut d.machine), uart_after);
}

#[test]
fn reverse_step_at_history_start_reports_begin() {
    let mut d = debugger();
    let entry = pc(&mut d);
    send1(&mut d, "s");
    assert_eq!(send1(&mut d, "bs"), "T05thread:01;");
    assert_eq!(pc(&mut d), entry);
    assert_eq!(send1(&mut d, "bs"), "T05thread:01;replaylog:begin;");
    assert_eq!(pc(&mut d), entry);
}

#[test]
fn run_to_halt_then_reverse_continue_to_breakpoint() {
    let mut d = debugger();
    let out = send(&mut d, "c");
    assert!(
        out[0].starts_with('O'),
        "halt notice on the console: {out:?}"
    );
    assert_eq!(out[1], "T05thread:01;");
    let halted = d.machine.cycles();
    let text = uart_text(&mut d.machine);
    assert!(text.starts_with("HELLO\nfib(30)=832040\n"), "{text:?}");

    let main = symbol("main");
    send1(&mut d, &format!("Z0,{main:x},2"));
    assert_eq!(send1(&mut d, "bc"), "T05thread:01;swbreak:;");
    assert_eq!(pc(&mut d), main);
    assert!(d.machine.cycles() < halted);
    // UART output is rewound with the rest of the machine.
    assert_eq!(uart_text(&mut d.machine), "");
    // Continue from main hits nothing else and reproduces the same run.
    send1(&mut d, &format!("z0,{main:x},2"));
    send(&mut d, "c");
    assert_eq!(d.machine.cycles(), halted);
    assert_eq!(uart_text(&mut d.machine), text);
}

#[test]
fn write_watchpoint_forward_and_reverse() {
    let mut d = debugger();
    // fib[30] is written once by the loop in main.
    let slot = symbol("fib") + 30 * 4;
    assert_eq!(send1(&mut d, &format!("Z2,{slot:x},4")), "OK");
    // crt0 zeroes .bss first: that is the first hit.
    assert_eq!(send1(&mut d, "c"), format!("T05thread:01;watch:{slot:x};"));
    assert_eq!(send1(&mut d, &format!("m{slot:x},4")), "00000000");
    // Next hit: the loop stores fib(30).
    assert_eq!(send1(&mut d, "c"), format!("T05thread:01;watch:{slot:x};"));
    assert_eq!(
        send1(&mut d, &format!("m{slot:x},4")),
        hex(&832_040u32.to_le_bytes())
    );
    let store_cycle = d.machine.cycles();
    // Run to the end, then reverse-continue back to the same store.
    send(&mut d, "c");
    assert_eq!(send1(&mut d, "bc"), format!("T05thread:01;watch:{slot:x};"));
    assert_eq!(d.machine.cycles(), store_cycle);
    assert_eq!(
        send1(&mut d, &format!("m{slot:x},4")),
        hex(&832_040u32.to_le_bytes())
    );
    // Removing the watchpoint lets execution run to the halt.
    assert_eq!(send1(&mut d, &format!("z2,{slot:x},4")), "OK");
    assert_eq!(
        send(&mut d, "c").last().map(String::as_str),
        Some("T05thread:01;")
    );
}

#[test]
fn monitor_stats_rewind_and_brownout_replay_deterministically() {
    let mut d = debugger();
    let help = monitor(&mut d, "help");
    assert!(help.contains("monitor rewind"));

    // Run part-way, inject a brownout, then run to the halt.
    let main = symbol("main");
    send1(&mut d, &format!("Z0,{main:x},2"));
    send1(&mut d, "c");
    for _ in 0..200 {
        send1(&mut d, "s");
    }
    let out = monitor(&mut d, "fault brownout");
    assert!(out.starts_with("brownout injected at cycle"), "{out}");
    assert_eq!(d.machine.stats().brownouts, 1);
    assert_eq!(pc(&mut d), d.machine.cpu.reset_pc());
    send1(&mut d, &format!("z0,{main:x},2"));
    send(&mut d, "c");
    let end_cycles = d.machine.cycles();
    let end_uart = uart_text(&mut d.machine);
    let end_regs = send1(&mut d, "g");
    // The first boot printed part of the banner, the second the whole run.
    assert!(end_uart.matches("HELLO").count() >= 1, "{end_uart:?}");

    let stats = monitor(&mut d, "stats");
    assert!(
        stats.contains(&format!("virtual cycles:       {end_cycles}")),
        "{stats}"
    );
    assert!(
        stats.contains("resets:               1 (brownout 1"),
        "{stats}"
    );

    // Rewind most of the run (before the brownout), then run forward again:
    // the recorded brownout is replayed at the same point.
    let out = monitor(&mut d, &format!("rewind {}", end_cycles - 100));
    assert!(out.starts_with("rewound to cycle"), "{out}");
    assert!(
        d.machine.cycles() >= 100 && d.machine.cycles() < 200,
        "{}",
        d.machine.cycles()
    );
    assert_eq!(d.machine.stats().brownouts, 0);
    send(&mut d, "c");
    assert_eq!(d.machine.cycles(), end_cycles);
    assert_eq!(d.machine.stats().brownouts, 1);
    assert_eq!(uart_text(&mut d.machine), end_uart);
    assert_eq!(send1(&mut d, "g"), end_regs);

    // Rewinding further than the run's length goes back to cycle 0.
    let out = monitor(&mut d, &format!("rewind {}", end_cycles + 1));
    assert!(out.starts_with("rewound to cycle 0 "), "{out}");
    assert_eq!(d.machine.steps(), 0);
    assert_eq!(
        monitor(&mut d, "rewind x"),
        "usage: monitor rewind <cycles>\n"
    );
}

#[test]
fn register_and_memory_writes_are_part_of_the_timeline() {
    let mut d = debugger();
    let main = symbol("main");
    send1(&mut d, &format!("Z0,{main:x},2"));
    send1(&mut d, "c");
    let counter = symbol("counter");
    // counter = 5 changes the "mul=" line: 5 * 123456789.
    assert_eq!(send1(&mut d, &format!("M{counter:x},4:05000000")), "OK");
    // a0 = 0x1234 via P.
    assert_eq!(send1(&mut d, "Pa=34120000"), "OK");
    assert_eq!(le32(&send1(&mut d, "pa")), 0x1234);
    send1(&mut d, "s");
    send1(&mut d, "bs");
    // Reverse-stepping back over the write position keeps the write.
    assert_eq!(le32(&send1(&mut d, "pa")), 0x1234);
    send1(&mut d, &format!("z0,{main:x},2"));
    send(&mut d, "c");
    assert!(uart_text(&mut d.machine).contains("mul=617283945\n"));
    // Writes to unmapped memory fail cleanly.
    assert_eq!(send1(&mut d, "M10000000,1:00"), "E14");
}

#[test]
fn query_packets() {
    let mut d = debugger();
    let sup = send1(&mut d, "qSupported:multiprocess+;swbreak+");
    assert!(sup.contains("ReverseStep+") && sup.contains("ReverseContinue+"));
    assert!(sup.contains("qXfer:features:read+"));
    let xml = send1(&mut d, "qXfer:features:read:target.xml:0,fff");
    assert!(xml.starts_with('l') && xml.contains("riscv:rv32"), "{xml}");
    assert_eq!(send1(&mut d, "?"), "T05thread:01;");
    assert_eq!(send1(&mut d, "vCont?"), "vCont;c;C;s;S");
    assert_eq!(send1(&mut d, "vCont;s:1"), "T05thread:01;");
    assert_eq!(send1(&mut d, "qfThreadInfo"), "m01");
}

// ---- TCP ------------------------------------------------------------------

struct Client {
    stream: TcpStream,
    decoder: Decoder,
}

impl Client {
    fn read_item(&mut self) -> Incoming {
        let mut buf = [0u8; 4096];
        loop {
            if let Some(item) = self.decoder.next_item() {
                return item;
            }
            let n = self.stream.read(&mut buf).expect("read");
            assert!(n > 0, "server closed the connection");
            self.decoder.feed(&buf[..n]);
        }
    }

    fn reply(&mut self) -> String {
        loop {
            if let Incoming::Packet(p) = self.read_item() {
                self.stream.write_all(b"+").expect("ack");
                return String::from_utf8(p).expect("utf8");
            }
        }
    }

    fn cmd(&mut self, pkt: &str) -> String {
        self.stream
            .write_all(&encode(pkt.as_bytes()))
            .expect("write");
        match self.read_item() {
            Incoming::Ack => {}
            other => panic!("expected ack, got {other:?}"),
        }
        self.reply()
    }
}

#[test]
fn tcp_session_with_breakpoint_reverse_step_and_ctrl_c() {
    let listener = server::bind("127.0.0.1:0").expect("bind");
    let addr = listener.local_addr().expect("addr");
    let srv = std::thread::spawn(move || {
        let mut d = debugger();
        server::serve(&listener, &mut d).expect("serve");
        d.machine.cycles()
    });

    let stream = TcpStream::connect(addr).expect("connect");
    stream
        .set_read_timeout(Some(Duration::from_secs(60)))
        .expect("timeout");
    let mut c = Client {
        stream,
        decoder: Decoder::new(),
    };
    assert!(c.cmd("qSupported:swbreak+").contains("ReverseStep+"));
    assert_eq!(c.cmd("?"), "T05thread:01;");
    let main = symbol("main");
    assert_eq!(c.cmd(&format!("Z0,{main:x},2")), "OK");
    assert_eq!(c.cmd("c"), "T05thread:01;swbreak:;");
    assert_eq!(le32(&c.cmd("p20")), main);
    assert_eq!(c.cmd(&format!("m{main:x},10")), hex(&text_bytes(main, 16)));
    assert_eq!(c.cmd("s"), "T05thread:01;");
    assert_ne!(le32(&c.cmd("p20")), main);
    assert_eq!(c.cmd("bs"), "T05thread:01;");
    assert_eq!(le32(&c.cmd("p20")), main);

    // Park the CPU in an endless `j .` in SRAM, continue, and interrupt.
    assert_eq!(c.cmd("M20010000,4:6f000000"), "OK");
    assert_eq!(c.cmd("P20=00000120"), "OK");
    c.stream.write_all(&encode(b"c")).expect("write");
    assert!(matches!(c.read_item(), Incoming::Ack));
    std::thread::sleep(Duration::from_millis(50));
    c.stream.write_all(&[0x03]).expect("ctrl-c");
    assert_eq!(c.reply(), "T02thread:01;");
    assert_eq!(le32(&c.cmd("p20")), 0x2001_0000);

    // Switch to no-ack mode, then detach.
    assert_eq!(c.cmd("QStartNoAckMode"), "OK");
    c.stream.write_all(&encode(b"D")).expect("write");
    assert_eq!(c.reply(), "OK");
    let cycles = srv.join().expect("server thread");
    assert!(cycles > 0);
}

#[test]
fn debugger_stop_kinds() {
    let mut d = debugger();
    assert_eq!(d.resume(true, &mut || false), Stop::Step);
    assert_eq!(d.resume(false, &mut || false), Stop::Halted);
    assert_eq!(d.reverse_continue(), Stop::HistoryBegin);
    assert_eq!(d.machine.steps(), 0);
}

#[test]
fn read_and_access_watchpoints_forward_and_reverse() {
    let mut d = debugger();
    // `counter` (.data) is read exactly once, for the "mul=" line.
    let counter = symbol("counter");
    assert_eq!(send1(&mut d, &format!("Z3,{counter:x},4")), "OK");
    assert_eq!(
        send1(&mut d, "c"),
        format!("T05thread:01;rwatch:{counter:x};")
    );
    // (The compiler hoists this load; it happens before any "mul=" output.)
    let read_at = d.machine.cycles();
    assert!(!uart_text(&mut d.machine).contains("mul="));
    // No further reads: runs to the halt.
    assert_eq!(
        send(&mut d, "c").last().map(String::as_str),
        Some("T05thread:01;")
    );
    // Reverse-continue finds the read again.
    assert_eq!(
        send1(&mut d, "bc"),
        format!("T05thread:01;rwatch:{counter:x};")
    );
    assert_eq!(d.machine.cycles(), read_at);
    assert_eq!(send1(&mut d, &format!("z3,{counter:x},4")), "OK");

    // An access watchpoint on fib[30]: crt0 zeroing (write), the loop's
    // store (write), and any read. Going back from the `counter` read finds
    // the latest of those before it.
    let slot = symbol("fib") + 30 * 4;
    assert_eq!(send1(&mut d, &format!("Z4,{slot:x},4")), "OK");
    assert_eq!(
        send1(&mut d, "bc"),
        format!("T05thread:01;awatch:{slot:x};")
    );
    let hits_back = d.machine.cycles();
    assert!(hits_back < read_at);
    assert_eq!(send1(&mut d, &format!("z4,{slot:x},4")), "OK");
    // From the start, forward: every hit in order, then the halt.
    let mut d = debugger();
    send1(&mut d, &format!("Z4,{slot:x},4"));
    let mut cycles = Vec::new();
    loop {
        let r = send(&mut d, "c").pop().expect("reply");
        if r == "T05thread:01;" {
            break;
        }
        assert_eq!(r, format!("T05thread:01;awatch:{slot:x};"));
        cycles.push(d.machine.cycles());
        assert!(cycles.len() < 10, "{cycles:?}");
    }
    assert!(cycles.len() >= 2, "zeroing + the loop's store: {cycles:?}");
    assert!(cycles.windows(2).all(|w| w[0] < w[1]), "{cycles:?}");
    assert!(cycles.contains(&hits_back), "{cycles:?} vs {hits_back}");
    // Unknown watch kinds are reported as unsupported (empty reply).
    assert_eq!(send1(&mut d, "Z9,0,4"), "");
}
