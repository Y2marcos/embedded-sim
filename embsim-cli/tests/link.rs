//! Two boards talking over a UART <-> Unix socket link, and replaying one
//! side of the conversation from its receive log.

use embsim_cli::link::{replay_log, run_linked, UartLink};
use embsim_cli::{load_elf, RunReport};
use embsim_core::{Machine, RunExit};
use embsim_peripherals::{Board, BoardConfig, Uart};
use object::{Object, ObjectSymbol};
use std::io::Write;
use std::os::unix::net::UnixStream;
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::Duration;

const PING: &[u8] = include_bytes!("fixtures/link_ping.elf");
const PONG: &[u8] = include_bytes!("fixtures/link_pong.elf");

/// A `Write` that appends into shared memory.
#[derive(Clone, Default)]
struct Shared(Arc<Mutex<Vec<u8>>>);

impl Write for Shared {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0.lock().expect("lock").extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

fn result_var(elf: &[u8], m: &mut Machine) -> u32 {
    let file = object::File::parse(elf).expect("elf");
    let addr = file
        .symbols()
        .find(|s| s.name() == Ok("result"))
        .expect("result symbol")
        .address() as u32;
    let b: Vec<u8> = (0..4)
        .map(|i| m.bus.peek(addr + i).expect("peek"))
        .collect();
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

struct Outcome {
    report: RunReport,
    tx: String,
    result: u32,
    log: String,
}

fn node(elf: &'static [u8], stream: UnixStream) -> Outcome {
    let log = Shared::default();
    let (backend, mut link) = UartLink::new(stream, Some(Box::new(log.clone()))).expect("link");
    let mut m = Board::build(BoardConfig {
        uart_backend: Some(backend),
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, elf).expect("load");
    let report = run_linked(
        &mut m,
        &mut link,
        50_000_000,
        5_000,
        Duration::from_secs(20),
    )
    .expect("run");
    let tx = m.bus.device_mut::<Uart>().expect("uart").captured_string();
    let result = result_var(elf, &mut m);
    let log = String::from_utf8(log.0.lock().expect("lock").clone()).expect("utf8");
    Outcome {
        report,
        tx,
        result,
        log,
    }
}

#[test]
fn two_boards_ping_pong_over_a_socket_and_replay_one_side() {
    let (a, b) = UnixStream::pair().expect("pair");
    let pong = std::thread::spawn(move || node(PONG, b));
    let ping = node(PING, a);
    let pong = pong.join().expect("pong thread");

    assert!(matches!(ping.report.exit, RunExit::WfiHalt { .. }));
    assert!(matches!(pong.report.exit, RunExit::WfiHalt { .. }));
    assert_eq!(ping.tx, "ping 1\nping 2\nping 3\nping 4\nping 5\nbye\n");
    assert_eq!(pong.tx, "pong 1\npong 2\npong 3\npong 4\npong 5\n");
    assert_eq!(ping.result, 5, "every pong matched its ping");
    assert_eq!(pong.result, 5);

    // The pong board's receive log reproduces its run exactly, alone.
    let mut m = Board::build(BoardConfig {
        capture_uart: true,
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, PONG).expect("load");
    let chunks = replay_log(&mut m, pong.log.as_bytes()).expect("replay");
    assert!(chunks >= 1);
    let exit = m.run(50_000_000);
    assert_eq!(exit, pong.report.exit);
    assert_eq!(m.cycles(), pong.report.cycles, "same virtual end time");
    assert_eq!(
        m.bus.device_mut::<Uart>().expect("uart").captured_string(),
        pong.tx
    );
    assert_eq!(m.stats().retired, pong.report.instret);
}

#[test]
fn replay_log_rejects_garbage() {
    let mut m = Board::build(BoardConfig::default()).expect("board");
    assert!(replay_log(&mut m, "12 zz\n".as_bytes()).is_err());
    assert!(replay_log(&mut m, "abc 00\n".as_bytes()).is_err());
    assert!(replay_log(&mut m, "12 0\n".as_bytes()).is_err());
    assert_eq!(
        replay_log(&mut m, "# comment\n\n100 6869\n".as_bytes()).expect("ok"),
        1
    );
}

#[test]
fn two_embsim_processes_linked_by_a_socket() {
    let dir = std::env::temp_dir().join(format!("embsim-link-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("tmp dir");
    let sock = dir.join("uart.sock");
    let log = dir.join("pong.rxlog");
    let fixtures = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures");
    let exe = env!("CARGO_BIN_EXE_embsim");

    let sock2 = sock.clone();
    let log2 = log.clone();
    let listener = std::thread::spawn(move || {
        Command::new(exe)
            .args(["run", &format!("{fixtures}/link_pong.elf"), "--uart-listen"])
            .arg(&sock2)
            .arg("--uart-log")
            .arg(&log2)
            .output()
            .expect("pong process")
    });
    let ping = Command::new(exe)
        .args(["run", &format!("{fixtures}/link_ping.elf"), "--uart-socket"])
        .arg(&sock)
        .output()
        .expect("ping process");
    let pong = listener.join().expect("pong thread");

    assert!(
        ping.status.success(),
        "{}",
        String::from_utf8_lossy(&ping.stderr)
    );
    assert!(
        pong.status.success(),
        "{}",
        String::from_utf8_lossy(&pong.stderr)
    );
    assert_eq!(
        String::from_utf8_lossy(&ping.stdout),
        "ping 1\nping 2\nping 3\nping 4\nping 5\nbye\n"
    );
    assert_eq!(
        String::from_utf8_lossy(&pong.stdout),
        "pong 1\npong 2\npong 3\npong 4\npong 5\n"
    );

    // Replaying the recorded log gives the same output and end cycle.
    let replay = Command::new(exe)
        .args(["run", &format!("{fixtures}/link_pong.elf"), "--uart-replay"])
        .arg(&log)
        .output()
        .expect("replay process");
    assert!(replay.status.success());
    assert_eq!(replay.stdout, pong.stdout);
    let end_line = |o: &std::process::Output| {
        String::from_utf8_lossy(&o.stderr)
            .lines()
            .find(|l| l.contains(" cycles, "))
            .map(|l| {
                l.split(';')
                    .nth(1)
                    .unwrap_or("")
                    .split(',')
                    .next()
                    .unwrap_or("")
                    .to_string()
            })
            .expect("summary line")
    };
    assert_eq!(end_line(&replay), end_line(&pong));
    let _ = std::fs::remove_dir_all(&dir);
}
