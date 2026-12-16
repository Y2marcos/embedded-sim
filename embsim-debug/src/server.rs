//! TCP transport for the RSP server.

use crate::debugger::Debugger;
use crate::rsp::{encode, Decoder, Incoming};
use std::io::{self, ErrorKind, Read, Write};
use std::net::{TcpListener, TcpStream, ToSocketAddrs};

/// Bind a listener (e.g. `"127.0.0.1:3333"`).
pub fn bind(addr: impl ToSocketAddrs) -> io::Result<TcpListener> {
    TcpListener::bind(addr)
}

/// Accept one client on `listener` and serve it until it detaches, kills
/// the session or disconnects.
pub fn serve(listener: &TcpListener, dbg: &mut Debugger) -> io::Result<()> {
    let (stream, _) = listener.accept()?;
    serve_stream(stream, dbg)
}

/// Serve one connected client.
pub fn serve_stream(mut stream: TcpStream, dbg: &mut Debugger) -> io::Result<()> {
    stream.set_nodelay(true)?;
    let mut decoder = Decoder::new();
    let mut ack_mode = true;
    let mut last_sent: Vec<u8> = Vec::new();
    let mut buf = [0u8; 4096];
    loop {
        while let Some(item) = decoder.next_item() {
            match item {
                Incoming::Ack => {}
                Incoming::Nak => stream.write_all(&last_sent)?,
                Incoming::Corrupt => stream.write_all(b"-")?,
                Incoming::Interrupt => {
                    // Interrupt while stopped: report the stop again.
                    let p = encode(b"T02thread:01;");
                    stream.write_all(&p)?;
                    last_sent = p;
                }
                Incoming::Packet(pkt) => {
                    if ack_mode {
                        stream.write_all(b"+")?;
                    }
                    let poll_stream = stream.try_clone()?;
                    let mut pending = Vec::new();
                    let mut interrupted = || poll_interrupt(&poll_stream, &mut pending);
                    let resp = dbg.handle(&pkt, &mut interrupted);
                    decoder.feed(&pending);
                    for p in &resp.packets {
                        let framed = encode(p);
                        stream.write_all(&framed)?;
                        last_sent = framed;
                    }
                    if resp.no_ack {
                        ack_mode = false;
                    }
                    if resp.end_session {
                        return Ok(());
                    }
                }
            }
        }
        let n = match stream.read(&mut buf) {
            Ok(0) => return Ok(()),
            Ok(n) => n,
            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
            Err(e) if e.kind() == ErrorKind::ConnectionReset => return Ok(()),
            Err(e) => return Err(e),
        };
        decoder.feed(&buf[..n]);
    }
}

/// Non-blocking check for a Ctrl-C byte; other bytes are kept in `pending`.
fn poll_interrupt(stream: &TcpStream, pending: &mut Vec<u8>) -> bool {
    if stream.set_nonblocking(true).is_err() {
        return false;
    }
    let mut buf = [0u8; 256];
    let mut hit = false;
    let mut s = stream;
    while let Ok(n) = s.read(&mut buf) {
        if n == 0 {
            hit = true; // client went away: stop running
            break;
        }
        for &b in &buf[..n] {
            if b == 0x03 {
                hit = true;
            } else {
                pending.push(b);
            }
        }
    }
    let _ = stream.set_nonblocking(false);
    hit
}
