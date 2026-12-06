//! Driving for an hour of simulated time (the whole car with the simulator, as in
//! `tests/car`): routes round and round, the controller, obstacles coming and going, GPS
//! outages and bad stretches, emergency stops, the app to the background and back. What
//! the car and the simulator hold must stay bounded: the memory in use (a counting
//! allocator), the simulated VESC's queues, the trail, the fixes, the car model's history,
//! the announcements, the screen and the website's map. And the rules of `rig::Watch` hold
//! all along.
//!
//! ```text
//! cargo test --release -p robocar_sim --test soak -- --nocapture            # 4 minutes
//! cargo test --release -p robocar_sim --test soak -- --ignored --nocapture # an hour
//! ```

#[path = "car/rig.rs"]
mod rig;

use rig::*;
use robocar_autonomy::codes::nav as nav_mode;
use robocar_core::drive::Drive;
use robocar_sim::world::{Kind, Obstacle};
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicIsize, Ordering};
use std::sync::Mutex;

/// The bytes allocated and not yet freed, by anyone in the process.
static LIVE: AtomicIsize = AtomicIsize::new(0);

struct Counting;

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = unsafe { System.alloc(l) };
        if !p.is_null() {
            LIVE.fetch_add(l.size() as isize, Ordering::Relaxed);
        }
        p
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        let p = unsafe { System.alloc_zeroed(l) };
        if !p.is_null() {
            LIVE.fetch_add(l.size() as isize, Ordering::Relaxed);
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        unsafe { System.dealloc(p, l) };
        LIVE.fetch_sub(l.size() as isize, Ordering::Relaxed);
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, new: usize) -> *mut u8 {
        let q = unsafe { System.realloc(p, l, new) };
        if !q.is_null() {
            LIVE.fetch_add(new as isize - l.size() as isize, Ordering::Relaxed);
        }
        q
    }
}

#[global_allocator]
static ALLOC: Counting = Counting;

/// One soak at a time: the count is the whole process's.
static ONE: Mutex<()> = Mutex::new(());

/// A square of 16 m, round and round (start = end), waypoints every 4 m.
fn square() -> Vec<(f64, f64)> {
    let corners = [(0.0, 0.0), (16.0, 0.0), (16.0, 16.0), (0.0, 16.0), (0.0, 0.0)];
    let mut p = vec![corners[0]];
    for w in corners.windows(2) {
        for k in 1..=4 {
            let f = k as f64 / 4.0;
            p.push((w[0].0 + f * (w[1].0 - w[0].0), w[0].1 + f * (w[1].1 - w[0].1)));
        }
    }
    p
}

/// What was held at the end of a minute.
#[derive(Clone, Copy, Debug)]
struct Held {
    live: isize,
    /// The engine's: bytes to the VESC, its replies, messages out, trail, fixes, history.
    engine: [usize; 6],
    said: usize,
    threads: usize,
    /// The website's map: trail, fixes, obstacles, route.
    map: [usize; 4],
}

fn held(r: &Rig) -> Held {
    let s = r.web().simulator().unwrap_or_default();
    Held {
        live: LIVE.load(Ordering::Relaxed),
        engine: r.engine(|e| e.held()).unwrap_or_default(),
        said: lock(&r.voice.said).len(),
        threads: r.clock.threads(),
        map: [s.trail.len(), s.fixes.len(), s.obstacles.len(), s.route.len()],
    }
}

/// Minute `m` of the soak: each a different thing to do, all of them over and over.
fn minute(r: &mut Rig, m: usize, laps: &mut usize) {
    let t0 = r.t();
    match m % 4 {
        // The route, with a cone put in its way and a GPS outage.
        0 | 2 => {
            r.release();
            r.command("start square");
            r.run(10.0);
            r.engine(|e| {
                let p = e.physics().pose;
                let now = e.t();
                let d = 6.0 + m as f64 % 3.0;
                e.place(Obstacle { c: (p.x + d * p.yaw.cos(), p.y + d * p.yaw.sin()), r: 0.15, kind: Kind::Cone, from: now, until: now + 15.0 });
            });
            r.run(10.0);
            r.engine(|e| e.gnss_off = true);
            r.run(4.0);
            r.engine(|e| e.gnss_off = false);
            if m % 8 == 2 {
                r.engine(|e| e.gnss_bad = 6.0);
            }
            r.run(10.0);
            r.engine(|e| e.gnss_bad = 0.0);
        }
        // The controller: round in circles, turbo, a person in front.
        1 => {
            r.command("stop");
            r.stick(Some((0.6, 0.6)));
            r.run(15.0);
            r.turbo(true);
            r.stick(Some((1.0, -0.3)));
            r.run(5.0);
            r.turbo(false);
            r.input(|i| i.person = Some(2.5));
            r.stick(Some((0.5, 0.0)));
            r.run(6.0);
            r.input(|i| i.person = None);
            r.stick(Some((-0.4, 0.0)));
            r.run(3.0);
            r.stick(None);
            r.run(2.0);
        }
        // Emergency stops, B, the app to the background; then the route on.
        _ => {
            r.estop_tap();
            r.run(3.05);
            assert!(r.release(), "minute {m}: released 3 s after the tap");
            r.command("resume");
            r.run(5.0);
            r.press_b();
            r.run(3.05);
            r.release();
            r.command("resume");
            r.run(3.0);
            r.pause_app(true);
            r.run(10.0);
            r.pause_app(false);
            r.run(3.05);
            r.release();
            r.command("resume");
            r.run(5.0);
        }
    }
    if r.snap.mode == nav_mode::ARRIVED {
        *laps += 1;
    }
    let left = t0 + 60.0 - r.t();
    if left > 0.0 {
        r.run(left);
    }
}

fn soak(minutes: usize) {
    let _one = ONE.lock().unwrap_or_else(|p| p.into_inner());
    // No trace of the rig's own (it keeps every step).
    let opts = Opts { routes: vec![("square".into(), square())], trace_every: 0, ..Opts::default() };
    let mut r = Rig::new(opts);
    let mut row = Vec::new();
    r.sim_on(Some("square")).unwrap();
    r.run(3.05);
    assert!(r.release());
    let mut laps = 0;
    let real = std::time::Instant::now();
    for m in 0..minutes {
        minute(&mut r, m, &mut laps);
        // The screen, the website's map, as a phone shows them now and then.
        let lines = r.car.screen_lines();
        assert!(lines.len() < 40, "minute {m}: {} screen lines", lines.len());
        row.push(held(&r));
        let h = row[m];
        if m % 5 == 4 || m + 1 == minutes {
            println!("minute {:>3}: {:>6} kB live, engine {:?}, {} said, {} threads, map {:?}", m + 1, h.live / 1024, h.engine, h.said, h.threads, h.map);
        }
    }
    let driven = r.engine(|e| e.odometer()).unwrap_or_default();
    println!("{minutes} min simulated in {:.1} s: {} turns, odometer {driven:?}, {laps} minutes ended arrived", real.elapsed().as_secs_f64(), r.clock.turns());

    // Bounded: the queues near empty, the rest within their caps.
    for (m, h) in row.iter().enumerate() {
        let [to_vesc, from_vesc, out, trail, fixes, history] = h.engine;
        assert!(to_vesc < 1024 && from_vesc < 64 && out < 4096, "minute {m}: queues {:?}", h.engine);
        assert!(trail <= 3001 && fixes <= 61 && history <= 401, "minute {m}: {:?}", h.engine);
        assert!(h.said <= 2000, "minute {m}: {} said", h.said);
        assert_eq!(h.threads, row[0].threads, "minute {m}: the clock's threads");
        assert!(h.map.iter().all(|&n| n <= 300), "minute {m}: map {:?}", h.map);
    }
    // The memory: after the first ten minutes (the trail filling, the caches warm), no
    // growth beyond noise.
    if minutes >= 20 {
        let settled = row[9].live;
        let most = row[10..].iter().map(|h| h.live).max().unwrap();
        let last = row[minutes - 1].live;
        println!("live: {} kB at 10 min, at most {} kB after, {} kB at the end", settled / 1024, most / 1024, last / 1024);
        assert!(most - settled < 2 << 20, "the memory grows: {} kB at 10 min, {} kB later", settled / 1024, most / 1024);
    }
    r.assert_clean("soak");
}

/// Four minutes, each thing once.
#[test]
fn soak_minutes() {
    soak(4);
}

/// An hour.
#[test]
#[ignore]
fn soak_hour() {
    soak(60);
}
