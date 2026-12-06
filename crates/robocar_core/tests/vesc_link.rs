//! The VESC driver's loop over a link on simulated time (TEST-NAV): commands that come and
//! stop at random, a VESC that answers or is silent (USB connected, battery not), a link
//! that fails, settings at their bounds. What must always hold:
//!
//! * a motor command is followed, if no other comes, by the stop within `cmd_timeout`
//!   (and one loop's wait, 10 ms): the VESC's own release comes later;
//! * telemetry is asked for at `poll_rate`, without a burst after a long wait;
//! * the first thing on a new link is the firmware request, the last before a shutdown the
//!   stop; a failed link ends the loop at once with the error (the app reconnects).

use robocar_core::config::VescConfig;
use robocar_core::msgs::Cmd;
use robocar_core::platform::VescTransport;
use robocar_core::vesc::{run, Reply};
use robocar_hw::vesc::{self, Command, Decoder, Values};
use std::io;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn uniform(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// The link: what the driver writes, with the simulated time it was written at; a read
/// waits its timeout on the simulated clock, and the VESC answers each telemetry request
/// 3 ms later unless silent.
struct Link {
    clock: Clock,
    dec: Decoder,
    told: Vec<(f64, Command)>,
    pending: Vec<(f64, Vec<u8>)>,
    silent: bool,
    fail_at: f64,
}

/// Simulated seconds.
#[derive(Clone, Default)]
struct Clock(Arc<AtomicU64>);

impl Clock {
    fn get(&self) -> f64 {
        f64::from_bits(self.0.load(Ordering::SeqCst))
    }
    fn set(&self, t: f64) {
        self.0.store(t.to_bits(), Ordering::SeqCst);
    }
}

impl VescTransport for Link {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        let now = self.clock.get();
        if now >= self.fail_at {
            return Err(io::Error::other("unplugged"));
        }
        for p in self.dec.push(data) {
            let c = Command::parse(&p).expect("a command the VESC knows");
            if c == Command::GetValues && !self.silent {
                self.pending.push((now + 0.003, vesc::encode(&Values { erpm: 1000.0, voltage_input: 12.0, ..Default::default() }.payload())));
            }
            self.told.push((now, c));
        }
        Ok(())
    }
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let now = self.clock.get();
        if now >= self.fail_at {
            return Err(io::Error::other("unplugged"));
        }
        let until = now + timeout.as_secs_f64();
        if let Some(k) = self.pending.iter().position(|p| p.0 <= until) {
            let (at, bytes) = self.pending.remove(k);
            self.clock.set(at.max(now));
            buf[..bytes.len()].copy_from_slice(&bytes);
            return Ok(bytes.len());
        }
        self.clock.set(until);
        Ok(0)
    }
}

#[test]
fn the_stop_and_the_telemetry_come_on_time_whatever_the_commands() {
    let mut replies_total = 0;
    for seed in 1..=60u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let cfg = VescConfig { cmd_timeout: [0.5, 0.2, 1.0, 0.05][seed as usize % 4], poll_rate: [20.0, 50.0, 5.0][seed as usize % 3], ..VescConfig::default() };
        let clock = Clock::default();
        let end = 30.0;
        let fails = seed % 3 == 0;
        let mut link = Link { clock: clock.clone(), dec: Decoder::default(), told: Vec::new(), pending: Vec::new(), silent: seed % 5 == 0, fail_at: if fails { 17.3 } else { f64::INFINITY } };
        // Commands: bursts every 50 ms, with pauses of up to 2 s, the speed at random.
        let mut schedule = Vec::new();
        let mut t = 0.2;
        while t < end {
            let burst = 0.1 + 3.0 * rng.uniform();
            let speed = if rng.uniform() < 0.3 { 0.0 } else { 2.0 * rng.uniform() - 0.5 };
            let mut s = t;
            while s < t + burst {
                schedule.push((s, Cmd { speed, steer: 0.1 }));
                s += 0.05;
            }
            t = s + 2.0 * rng.uniform();
        }
        let shutdown = AtomicBool::new(false);
        let mut next = 0;
        let mut replies = 0;
        let result = {
            let c2 = clock.clone();
            let c3 = clock.clone();
            let sd = &shutdown;
            run(
                &mut link,
                &cfg,
                move || c2.get(),
                sd,
                || {
                    let now = c3.get();
                    if now >= end {
                        sd.store(true, Ordering::SeqCst);
                    }
                    let mut last = None;
                    while next < schedule.len() && schedule[next].0 <= now {
                        last = Some(schedule[next].1);
                        next += 1;
                    }
                    last
                },
                |r| {
                    if matches!(r, Reply::Telemetry(_)) {
                        replies += 1;
                    }
                },
            )
        };
        replies_total += replies;
        let told = &link.told;
        // The first thing said, and the last.
        assert_eq!(told[0].1, Command::FwVersion, "seed {seed}");
        if fails {
            assert!(result.is_err(), "seed {seed}: the failed link ended the loop with its error");
            assert!(clock.get() < 17.3 + 0.02, "seed {seed}: noticed {:.3} s late", clock.get() - 17.3);
        } else {
            result.unwrap();
            assert_eq!(told.last().unwrap().1, vesc::STOP, "seed {seed}: the shutdown's stop");
        }
        // Every motor command is followed by another or by the stop within cmd_timeout
        // (and one loop's wait).
        let timeout = cfg.cmd_timeout.min(1.0);
        let motor: Vec<(f64, Command)> = told.iter().filter(|(_, c)| matches!(c, Command::SetRpm(_))).copied().collect();
        let stop_horizon = if fails { 17.3 } else { clock.get() };
        for w in motor.windows(2) {
            if matches!(w[0].1, Command::SetRpm(e) if e != 0.0) {
                assert!(w[1].0 - w[0].0 <= timeout + 0.0101, "seed {seed}: the motor ran {:.3} s on a command (cmd_timeout {timeout})", w[1].0 - w[0].0);
            }
        }
        if let Some(&(at, Command::SetRpm(e))) = motor.last() {
            assert!(e == 0.0 || stop_horizon - at <= timeout + 0.0101, "seed {seed}: left running");
        }
        // No stop between two commands of a burst (a cycle apart).
        for w in motor.windows(3) {
            if w[1].1 == vesc::STOP && w[0].1 != vesc::STOP && w[2].1 == w[0].1 && w[2].0 - w[0].0 < 0.06 {
                panic!("seed {seed}: stopped between two commands at {:.3}", w[1].0);
            }
        }
        // Telemetry at its rate, no bursts.
        let period = 1.0 / cfg.poll_rate;
        let polls: Vec<f64> = told.iter().filter(|(_, c)| *c == Command::GetValues).map(|(t, _)| *t).collect();
        let span = polls.last().unwrap() - polls[0];
        let rate = (polls.len() - 1) as f64 / span;
        assert!((rate - cfg.poll_rate).abs() < 0.05 * cfg.poll_rate, "seed {seed}: {rate:.2} Hz for {}", cfg.poll_rate);
        for w in polls.windows(2) {
            assert!(w[1] - w[0] > 0.5 * period, "seed {seed}: two requests {:.4} s apart", w[1] - w[0]);
        }
        if link.silent {
            assert_eq!(replies, 0);
        } else {
            assert!(replies as f64 >= 0.9 * polls.len() as f64, "seed {seed}: {replies} replies to {} requests", polls.len());
        }
    }
    assert!(replies_total > 10_000);
}
