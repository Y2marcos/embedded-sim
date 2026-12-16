//! Lockstep multi-board meshes: deterministic end to end.

use embsim_cli::load_elf;
use embsim_core::RunExit;
use embsim_peripherals::mesh::{tap, Mesh, MeshError, MeshReport};
use embsim_peripherals::{Board, BoardConfig, Uart};

const PING: &[u8] = include_bytes!("fixtures/link_ping.elf");
const PONG: &[u8] = include_bytes!("fixtures/link_pong.elf");
const HELLO: &[u8] = include_bytes!("fixtures/hello_c.elf");

fn mesh(images: &[&[u8]], links: &[(usize, usize)], latency: u64) -> Mesh {
    let mut mesh = Mesh::new(latency);
    for elf in images {
        let (log, backend) = tap(None);
        let mut m = Board::build(BoardConfig {
            uart_backend: Some(backend),
            capture_uart: true,
            ..Default::default()
        })
        .expect("board");
        load_elf(&mut m, elf).expect("load");
        mesh.add(m, log);
    }
    for &(a, b) in links {
        mesh.link(a, b).expect("link");
    }
    mesh
}

/// Everything observable: report, per-board UART output with timestamps,
/// cycles, counters and registers.
fn observe(mesh: &mut Mesh, report: MeshReport) -> String {
    let mut s = format!("{report:?}\n");
    for i in 0..mesh.len() {
        let m = mesh.board(i).expect("board");
        let u = m.bus.device_mut::<Uart>().expect("uart");
        let timed = format!("{:?}", u.captured_timed());
        s += &format!(
            "{i}: {timed} cycles={} {:?} {:?}\n",
            m.cycles(),
            m.stats(),
            m.cpu.regs()
        );
    }
    s
}

fn text(mesh: &mut Mesh, i: usize) -> String {
    mesh.board(i)
        .expect("board")
        .bus
        .device_mut::<Uart>()
        .expect("uart")
        .captured_string()
}

#[test]
fn ping_pong_mesh_is_bit_identical_across_runs() {
    let mut runs = Vec::new();
    for _ in 0..3 {
        let mut m = mesh(&[PING, PONG], &[(0, 1)], 200);
        let r = m.run(50_000_000);
        assert!(
            r.exits.iter().all(|e| matches!(e, RunExit::WfiHalt { .. })),
            "{r:?}"
        );
        assert_eq!(
            text(&mut m, 0),
            "ping 1\nping 2\nping 3\nping 4\nping 5\nbye\n"
        );
        assert_eq!(text(&mut m, 1), "pong 1\npong 2\npong 3\npong 4\npong 5\n");
        assert_eq!(r.bytes, 74);
        runs.push(observe(&mut m, r));
    }
    assert_eq!(runs[0], runs[1]);
    assert_eq!(runs[1], runs[2]);
}

#[test]
fn latency_shifts_timing_only() {
    let mut a = mesh(&[PING, PONG], &[(0, 1)], 50);
    let ra = a.run(50_000_000);
    let mut b = mesh(&[PING, PONG], &[(0, 1)], 5_000);
    let rb = b.run(50_000_000);
    assert_eq!(text(&mut a, 1), text(&mut b, 1));
    assert!(rb.cycles > ra.cycles, "{} vs {}", rb.cycles, ra.cycles);
}

#[test]
fn two_independent_pairs_and_an_unlinked_board() {
    let mut m = mesh(&[PING, PONG, PONG, PING, HELLO], &[(0, 1), (3, 2)], 200);
    let r = m.run(50_000_000);
    assert!(
        r.exits.iter().all(|e| matches!(e, RunExit::WfiHalt { .. })),
        "{r:?}"
    );
    for (ping, pong) in [(0, 1), (3, 2)] {
        assert!(text(&mut m, ping).ends_with("bye\n"));
        assert!(text(&mut m, pong).ends_with("pong 5\n"));
    }
    assert!(text(&mut m, 4).starts_with("HELLO\n"));
}

#[test]
fn link_errors() {
    let mut m = mesh(&[PING, PONG, PONG], &[], 100);
    assert_eq!(m.link(0, 3), Err(MeshError::NoSuchBoard(0, 3)));
    assert_eq!(m.link(1, 1), Err(MeshError::SelfLink(1)));
    m.link(0, 1).expect("link");
    assert_eq!(m.link(2, 1), Err(MeshError::AlreadyLinked(1)));
}

#[test]
fn unanswered_ping_halts_instead_of_hanging() {
    // Ping linked to a board that never answers (hello_c prints four lines
    // and halts): ping consumes those lines as non-matching replies, then
    // waits forever; the mesh notices nothing can happen and stops.
    let mut m = mesh(&[PING, HELLO], &[(0, 1)], 200);
    let r = m.run(50_000_000);
    assert!(r.cycles < 1_000_000, "{r:?}");
    assert!(r.exits.iter().all(|e| matches!(e, RunExit::WfiHalt { .. })));
    let out = text(&mut m, 0);
    assert!(
        out.starts_with("ping 1\n") && !out.contains("bye"),
        "{out:?}"
    );
}
