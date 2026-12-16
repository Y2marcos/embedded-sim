//! Browser debugger: the HTTP API over a real socket, driving the sensor
//! logger firmware (`firmware/sensors/logger.c`).

use embsim_cli::{load_elf, web};
use embsim_debug::web::{serve, WebSession};
use embsim_peripherals::{Board, BoardConfig};
use serde_json::Value;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};

const ELF: &[u8] = include_bytes!("fixtures/logger.elf");

fn session() -> WebSession {
    let (rec, log) = web::UartRecorder::new(false);
    let mut m = Board::build(BoardConfig {
        uart_backend: Some(Box::new(rec)),
        ..Default::default()
    })
    .expect("board");
    load_elf(&mut m, ELF).expect("load");
    web::session(m, ELF, "logger.elf".into(), log)
}

/// Start a server on an ephemeral port; returns its address.
fn start() -> std::net::SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind");
    let addr = listener.local_addr().expect("ok");
    std::thread::spawn(move || {
        let mut s = session();
        let _ = serve(&listener, &mut s);
    });
    addr
}

fn raw(addr: std::net::SocketAddr, req: &str) -> (u16, String) {
    let mut c = TcpStream::connect(addr).expect("connect");
    c.write_all(req.as_bytes()).expect("ok");
    let mut out = String::new();
    c.read_to_string(&mut out).expect("ok");
    let code = out[9..12].parse().expect("ok");
    let body = out
        .split_once("\r\n\r\n")
        .map(|x| x.1)
        .unwrap_or("")
        .to_string();
    (code, body)
}

fn call(addr: std::net::SocketAddr, method: &str, path: &str) -> Value {
    let (code, body) = raw(
        addr,
        &format!("{method} {path} HTTP/1.1\r\nHost: 127.0.0.1:{}\r\nX-Embsim: 1\r\nContent-Length: 0\r\n\r\n", addr.port()),
    );
    assert_eq!(code, 200, "{method} {path}: {body}");
    serde_json::from_str(&body).expect("json")
}

#[test]
fn serves_the_page_and_symbols() {
    let a = start();
    let (code, body) = raw(a, "GET / HTTP/1.1\r\nHost: localhost\r\n\r\n");
    assert_eq!(code, 200);
    assert!(body.contains("<canvas id=\"tl\">"));
    let syms = call(a, "GET", "/api/symbols");
    assert!(syms
        .as_array()
        .expect("ok")
        .iter()
        .any(|s| s["name"] == "main"));
    let s = call(a, "GET", "/api/state");
    assert_eq!(s["cycle"], 0);
    assert_eq!(s["where"], "_start");
    assert_eq!(s["disasm"][0]["cur"], true);
    assert_eq!(s["regs"].as_array().expect("ok").len(), 32);
}

#[test]
fn refuses_foreign_hosts_and_unmarked_posts() {
    let a = start();
    let (code, _) = raw(
        a,
        "GET /api/state HTTP/1.1\r\nHost: attacker.example\r\n\r\n",
    );
    assert_eq!(code, 403);
    let (code, _) = raw(a, "POST /api/brownout HTTP/1.1\r\nHost: localhost\r\n\r\n");
    assert_eq!(code, 403);
    // The refused POST did nothing.
    assert_eq!(call(a, "GET", "/api/state")["stats"]["resets"], 0);
}

#[test]
fn run_scrub_back_and_forth_and_inject() {
    let a = start();
    let s = call(a, "POST", "/api/step?n=5");
    assert_eq!(s["steps"], 5);
    let s = call(a, "POST", "/api/back?n=2");
    assert_eq!(s["steps"], 3);

    // Run to the end: the logger prints 12 samples and halts.
    let mut s = call(a, "POST", "/api/continue?ms=5000");
    while s["stop"] == "paused" {
        s = call(a, "POST", "/api/continue?ms=5000");
    }
    assert_eq!(s["status"], "halted");
    let end = s["cycle"].as_u64().expect("ok");
    let full = s["uart"].as_str().expect("ok").to_string();
    assert_eq!(full.matches('\n').count(), 13, "{full}");
    let lines: Vec<u64> = s["timeline"]["events"]
        .as_array()
        .expect("ok")
        .iter()
        .filter(|e| e["kind"] == "uart")
        .map(|e| e["cycle"].as_u64().expect("ok"))
        .collect();
    assert_eq!(lines.len(), 13);

    // Scrub back to just after the fourth line: UART output is cut there,
    // and replaying forward does not duplicate it.
    let s = call(a, "POST", &format!("/api/seek?cycle={}", lines[3]));
    assert!(s["cycle"].as_u64().expect("ok") <= lines[3] + 64);
    assert_eq!(s["uart"].as_str().expect("ok").matches('\n').count(), 4);
    let s = call(a, "POST", &format!("/api/seek?cycle={end}"));
    assert_eq!(s["uart"].as_str().expect("ok"), full);

    // Breakpoint on main, then run backward into it.
    let syms = call(a, "GET", "/api/symbols");
    let main_fn = syms
        .as_array()
        .expect("ok")
        .iter()
        .find(|s| s["name"] == "main")
        .map(|s| s["start"].as_u64().expect("ok"));
    {
        let addr = main_fn.expect("main");
        let s = call(a, "POST", &format!("/api/break?addr={addr}&set=1"));
        assert_eq!(s["breakpoints"][0], addr);
        let s = call(a, "POST", "/api/reverse");
        assert_eq!(s["pc"], addr);
        assert_eq!(s["stop"], "breakpoint");
        let s = call(a, "POST", &format!("/api/break?addr={addr}&set=0"));
        assert!(s["breakpoints"].as_array().expect("ok").is_empty());
    }

    // Cut power in the middle: the future is replaced and shows a reset.
    let s = call(a, "POST", &format!("/api/seek?cycle={}", lines[5]));
    let cut = s["cycle"].as_u64().expect("ok");
    call(a, "POST", "/api/brownout");
    let mut s = call(a, "POST", "/api/continue?ms=5000");
    while s["stop"] == "paused" {
        s = call(a, "POST", "/api/continue?ms=5000");
    }
    let ev = s["timeline"]["events"].as_array().expect("ok");
    assert!(ev.iter().any(|e| e["kind"] == "host" && e["cycle"] == cut));
    assert_eq!(s["stats"]["resets"], 1);
    // The board booted again and logged from sample 0 once more.
    let uart = s["uart"].as_str().expect("ok");
    assert_eq!(uart.matches("s0 ").count(), 2, "{uart}");

    // Memory reads are side-effect free and mark unmapped bytes.
    let m = call(a, "GET", "/api/mem?addr=0x20000000&len=16");
    assert_eq!(m["bytes"].as_array().expect("ok").len(), 16);
    let m = call(a, "GET", "/api/mem?addr=0x70000000&len=4");
    assert!(m["bytes"][0].is_null());
}
