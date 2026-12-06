//! The phone website against clients that try to hold it: connections kept open with
//! nothing sent, request heads sent a byte at a time, more connections than one address
//! needs, and a chunked body that never ends. Each of those used to hold a thread and a
//! socket of the app (or its memory) for as long as the client liked. The emergency stop
//! must answer throughout.

mod common;

use std::io::{ErrorKind, Read, Write};
use std::net::TcpStream;
use std::thread;
use std::time::{Duration, Instant};

use common::*;
use robocar_audio::web::ServerLimits;

const ESTOP: &[u8] = b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nContent-Length: 18\r\nConnection: close\r\n\r\n{\"action\":\"estop\"}";

fn limited(tag: &str, limits: ServerLimits) -> Site {
    site_with(tag, SiteOptions { limits: Some(limits), ..Default::default() })
}

/// Wait up to `wait` for the server to close `c`: what it sent before closing, or None if
/// it kept the connection open.
fn closed_within(c: &mut TcpStream, wait: Duration) -> Option<Vec<u8>> {
    let until = Instant::now() + wait;
    c.set_read_timeout(Some(Duration::from_millis(100))).unwrap();
    let mut got = Vec::new();
    let mut buf = [0u8; 1024];
    while Instant::now() < until {
        match c.read(&mut buf) {
            Ok(0) => return Some(got),
            Ok(n) => got.extend_from_slice(&buf[..n]),
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {}
            Err(_) => return Some(got),
        }
    }
    None
}

/// A browser's kept-alive connection, or anyone's, that sends nothing more: closed after the
/// limit, quietly (no reply to a request nobody made).
#[test]
fn an_idle_connection_is_closed_after_the_time_limit() {
    let s = limited("idle", ServerLimits { io_timeout: Some(Duration::from_secs(1)), ..ServerLimits::default() });
    let mut fresh = TcpStream::connect(("127.0.0.1", s.port)).unwrap();
    let mut kept = TcpStream::connect(("127.0.0.1", s.port)).unwrap();
    kept.write_all(b"GET /api/status HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n").unwrap();
    let asked = Instant::now();
    let got = closed_within(&mut fresh, Duration::from_secs(5)).expect("a connection that sends nothing is never closed");
    assert!(got.is_empty(), "{}", String::from_utf8_lossy(&got));
    assert!(asked.elapsed() >= Duration::from_millis(800), "closed after {:?}, before the limit", asked.elapsed());
    // The kept-alive one got its reply, then nothing more came: closed too.
    let got = closed_within(&mut kept, Duration::from_secs(5)).expect("an idle kept-alive connection is never closed");
    let text = String::from_utf8_lossy(&got);
    assert!(text.starts_with("HTTP/1.1 200") && text.matches("HTTP/1.1").count() == 1, "{text}");
    assert_eq!(raw(s.port, ESTOP).status, 200);
}

/// A request head sent a byte at a time, each in time for the read limit: cut off when the
/// head as a whole takes too long, with 408.
#[test]
fn a_head_sent_a_byte_at_a_time_is_cut_off() {
    let s = limited("trickle", ServerLimits { io_timeout: Some(Duration::from_secs(2)), head_timeout: Some(Duration::from_secs(1)), ..ServerLimits::default() });
    let mut c = TcpStream::connect(("127.0.0.1", s.port)).unwrap();
    let mut sender = c.try_clone().unwrap();
    let start = Instant::now();
    let trickle = thread::spawn(move || {
        let head = b"GET /api/status HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Slow: aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
        for b in head.iter() {
            if sender.write_all(&[*b]).is_err() {
                return;
            }
            thread::sleep(Duration::from_millis(150));
        }
    });
    let got = closed_within(&mut c, Duration::from_secs(6)).expect("a head trickled a byte at a time holds the connection");
    let elapsed = start.elapsed();
    assert!(elapsed < Duration::from_secs(4), "cut off after {elapsed:?}");
    assert!(String::from_utf8_lossy(&got).starts_with("HTTP/1.1 408"), "{}", String::from_utf8_lossy(&got));
    trickle.join().unwrap();
    assert_eq!(raw(s.port, ESTOP).status, 200);
}

/// One address holds at most so many connections: more are closed when accepted, and a
/// connection given back makes room again. (A browser needs six or so.)
#[test]
fn connections_from_one_address_are_limited() {
    let s = limited("per-address", ServerLimits { per_address: Some(3), ..ServerLimits::default() });
    // (Until the server has seen the test's probe for it close, that counts too.)
    thread::sleep(Duration::from_millis(300));
    let held: Vec<TcpStream> = (0..3).map(|_| TcpStream::connect(("127.0.0.1", s.port)).unwrap()).collect();
    thread::sleep(Duration::from_millis(200));
    let mut extra = TcpStream::connect(("127.0.0.1", s.port)).unwrap();
    let _ = extra.write_all(b"GET /api/status HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n");
    let got = closed_within(&mut extra, Duration::from_secs(3)).expect("a fourth connection was served");
    assert!(got.is_empty(), "{}", String::from_utf8_lossy(&got));
    drop(held);
    // The slots are given back once the server has seen them close.
    let mut answered = None;
    for _ in 0..50 {
        if let Ok(r) = try_raw(s.port, ESTOP, Duration::from_secs(2)) {
            answered = Some(r.status);
            break;
        }
        thread::sleep(Duration::from_millis(50));
    }
    assert_eq!(answered, Some(200));
}

/// "Transfer-Encoding: chunked" and a chunk size that never ends: the decoder kept every
/// byte of it, so one client could fill the phone's memory. Refused after a kilobyte.
#[test]
fn a_chunk_size_without_end_is_refused() {
    let s = site("chunked");
    for path in ["/drive", "/api/drive", "/route", "/api/route?name=x", "/speak"] {
        let mut c = TcpStream::connect(("127.0.0.1", s.port)).unwrap();
        let head = format!("POST {path} HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nTransfer-Encoding: chunked\r\n\r\n");
        c.write_all(head.as_bytes()).unwrap();
        let mut sender = c.try_clone().unwrap();
        let feed = thread::spawn(move || {
            let block = vec![b'f'; 64 * 1024];
            let until = Instant::now() + Duration::from_secs(4);
            while Instant::now() < until && sender.write_all(&block).is_ok() {}
        });
        let mut got = Vec::new();
        c.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        let mut buf = [0u8; 512];
        while !got.windows(4).any(|w| w == b"\r\n\r\n") {
            match c.read(&mut buf) {
                Ok(0) | Err(_) => break,
                Ok(n) => got.extend_from_slice(&buf[..n]),
            }
        }
        let text = String::from_utf8_lossy(&got);
        assert!(text.starts_with("HTTP/1.1 400"), "{path}: {text:?}");
        drop(c);
        feed.join().unwrap();
    }
    assert!(s.car.log().is_empty(), "{:?}", s.car.log());
    // A body with a length still works, and the emergency stop answers.
    assert_eq!(raw(s.port, ESTOP).status, 200);
    assert_eq!(s.api("/api/drive", r#"{"action":"pause"}"#).status, 200);
}
