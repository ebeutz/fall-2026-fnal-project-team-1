//! What the website's server holds of the app (threads and sockets) while clients
//! misbehave, counted in /proc: refused bodies, pipelined requests whose replies are never
//! read, and the app running out of file descriptors. One test, so that nothing else in
//! this process opens sockets or threads meanwhile.

#![cfg(target_os = "linux")]

mod common;

use std::io::{Read, Write};
use std::net::TcpStream;
use std::thread;
use std::time::{Duration, Instant};

use common::*;
use robocar_audio::web::ServerLimits;

const ESTOP: &[u8] = b"POST /api/drive HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nContent-Length: 18\r\nConnection: close\r\n\r\n{\"action\":\"estop\"}";

fn count(dir: &str) -> usize {
    std::fs::read_dir(dir).map(|d| d.count()).unwrap_or(0)
}

fn fds() -> usize {
    count("/proc/self/fd")
}

fn threads() -> usize {
    count("/proc/self/task")
}

/// Wait up to `secs` for `f` to hold.
fn settles(secs: f64, f: impl Fn() -> bool) -> bool {
    let until = Instant::now() + Duration::from_secs_f64(secs);
    while Instant::now() < until {
        if f() {
            return true;
        }
        thread::sleep(Duration::from_millis(50));
    }
    f()
}

fn set_fd_limit(n: u64) -> u64 {
    // SAFETY: getrlimit/setrlimit on a local struct.
    unsafe {
        let mut l = libc::rlimit { rlim_cur: 0, rlim_max: 0 };
        assert_eq!(libc::getrlimit(libc::RLIMIT_NOFILE, &mut l), 0);
        let old = l.rlim_cur;
        l.rlim_cur = n.min(l.rlim_max);
        assert_eq!(libc::setrlimit(libc::RLIMIT_NOFILE, &l), 0);
        old
    }
}

#[test]
fn misbehaving_clients_cost_the_app_nothing_that_stays() {
    let limits = ServerLimits { io_timeout: Some(Duration::from_secs(1)), head_timeout: Some(Duration::from_secs(1)), per_address: Some(1000) };
    let s = site_with("resources", SiteOptions { limits: Some(limits), ..Default::default() });
    assert_eq!(raw(s.port, ESTOP).status, 200);
    thread::sleep(Duration::from_millis(300));
    let (fd0, th0) = (fds(), threads());

    // 1. Bodies announced too large to read: answered 413. Each used to leak its connection
    //    (the request was "forgotten" so that tiny_http would not try to read the body into
    //    one buffer of the announced size): a socket and a thread for good.
    for _ in 0..100 {
        // (The reply is read for a second at most: a leaked connection is never closed.)
        let r = try_raw(s.port, b"POST /route HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Car-Request: 1\r\nContent-Length: 1000000000000\r\n\r\n", Duration::from_secs(1));
        assert_eq!(r.map(|r| r.status), Ok(413));
    }
    assert!(settles(5.0, || fds() <= fd0 + 10), "sockets left open by refused bodies: {} more", fds() - fd0);
    assert!(settles(5.0, || threads() <= th0 + 10), "threads left by refused bodies: {} more", threads() - th0);

    // 2. A client pipelines a thousand requests and never reads a reply. Every request
    //    used to get a thread of its own at once, all waiting to write.
    let mut greedy = TcpStream::connect(("127.0.0.1", s.port)).unwrap();
    let one = b"GET / HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n";
    let many: Vec<u8> = one.iter().copied().cycle().take(one.len() * 1000).collect();
    greedy.set_write_timeout(Some(Duration::from_secs(5))).unwrap();
    let _ = greedy.write_all(&many);
    thread::sleep(Duration::from_millis(1500));
    let peak = threads();
    assert!(peak <= th0 + 10, "{} threads for one client's pipelined requests", peak - th0);
    // And once its writes time out the connection goes, and with it what it held.
    drop(greedy);
    assert!(settles(10.0, || threads() <= th0 + 10 && fds() <= fd0 + 10), "left: {} threads, {} sockets", threads() - th0, fds() - fd0);
    assert_eq!(raw(s.port, ESTOP).status, 200);

    // 3. The app runs out of file descriptors (too many connections): the server refuses
    //    what it cannot take, and serves again once some are closed. Running out used to
    //    end its accept thread for good (an accept error, or a panic duplicating a socket):
    //    the website, the emergency stop included, never answered again.
    let old = set_fd_limit(fds() as u64 + 40);
    let mut held = Vec::new();
    for _ in 0..200 {
        match TcpStream::connect(("127.0.0.1", s.port)) {
            Ok(c) => held.push(c),
            Err(_) => break,
        }
        thread::sleep(Duration::from_millis(2));
    }
    thread::sleep(Duration::from_millis(500));
    drop(held);
    set_fd_limit(old);
    let mut answered = None;
    for _ in 0..40 {
        let mut c = match TcpStream::connect(("127.0.0.1", s.port)) {
            Ok(c) => c,
            Err(_) => {
                thread::sleep(Duration::from_millis(100));
                continue;
            }
        };
        c.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let _ = c.write_all(ESTOP);
        let mut out = Vec::new();
        let _ = c.read_to_end(&mut out);
        if out.starts_with(b"HTTP/1.1 200") {
            answered = Some(Instant::now());
            break;
        }
        thread::sleep(Duration::from_millis(100));
    }
    assert!(answered.is_some(), "after running out of file descriptors the website never answered again");
}
