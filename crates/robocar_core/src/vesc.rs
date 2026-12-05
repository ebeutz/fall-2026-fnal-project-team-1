//! The VESC driver (was `robocar-vesc`): speed and steering commands to the motor
//! controller, telemetry back.
//!
//! A zero speed stops the motor with a zero speed set-point (`COMM_SET_RPM 0`), which
//! makes the VESC brake; zero current would only release the motor and let the car coast.
//! The same stop is sent if no command arrives for `cmd_timeout`, and at shutdown. After
//! its own command timeout (1 s by default) the VESC then releases the motor. Telemetry
//! (`COMM_GET_VALUES`) is asked for at `poll_rate`; its ERPM is the car's speed for the
//! odometry.
//!
//! [`VescDriver`] is the protocol state machine, with time given by the caller (the tests
//! drive it against an emulated VESC on simulated time); [`run`] is the loop that drives it
//! over a [`VescTransport`].
//!
//! Changes from the Pi: the link is whatever the app opened (USB host on the phone), not a
//! serial port found through sysfs; when it fails, `run` returns and the app reconnects.
//! The raw `commands/motor/*` and `commands/servo/position` topics, the battery and
//! `vesc/state` messages and the odometry pose and TF are gone: the car's speed and the
//! steering angle sent are what the rest of the car uses, and the battery voltage is on
//! the phone's screen.

use crate::config::VescConfig;
use crate::msgs::Cmd;
use crate::platform::VescTransport;
use robocar_hw::vesc::{self, Command, Decoder, FwVersion, Values};
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

impl VescConfig {
    /// `None` for an angle that is not a number: the servo then keeps its position.
    pub fn servo_for_angle(&self, angle: f64) -> Option<f64> {
        self.servo_limited(self.steering_angle_to_servo_gain * angle + self.steering_angle_to_servo_offset)
    }

    pub fn servo_limited(&self, position: f64) -> Option<f64> {
        vesc::servo_position(position, self.servo_min, self.servo_max)
    }

    pub fn angle_for_servo(&self, servo: f64) -> f64 {
        let g = self.steering_angle_to_servo_gain;
        if g == 0.0 {
            0.0
        } else {
            (servo - self.steering_angle_to_servo_offset) / g
        }
    }

    /// The motor command for a speed in m/s. Zero is a stop (the VESC brakes), not the
    /// ERPM offset and not zero current.
    pub fn motor_for_speed(&self, v: f64) -> Command {
        if v == 0.0 {
            return vesc::STOP;
        }
        let erpm = self.speed_to_erpm_gain * v + self.speed_to_erpm_offset;
        vesc::speed_command(erpm, self.max_erpm)
    }

    pub fn speed_for_erpm(&self, erpm: f64) -> f64 {
        let g = self.speed_to_erpm_gain;
        if g == 0.0 {
            0.0
        } else {
            (erpm - self.speed_to_erpm_offset) / g
        }
    }
}

/// Time between telemetry requests, s: 1..=200 Hz, and 20 Hz if `poll_rate` is not a
/// number.
fn poll_period(rate_hz: f64) -> f64 {
    let rate = if rate_hz.is_nan() { 20.0 } else { rate_hz.clamp(1.0, 200.0) };
    1.0 / rate
}

/// One telemetry reply.
#[derive(Clone, Debug)]
pub struct Telemetry {
    /// m/s, from the ERPM.
    pub speed: f64,
    /// The steering angle last sent, rad (0 before any).
    pub steer: f64,
    pub values: Values,
}

/// What the driver has heard from the VESC.
#[derive(Clone, Debug)]
pub enum Reply {
    Telemetry(Telemetry),
    Firmware(FwVersion),
}

/// The driver's state on one link. Times are seconds on any clock that only moves forward.
pub struct VescDriver {
    pub cfg: VescConfig,
    dec: Decoder,
    next_poll: f64,
    last_motor: Option<f64>,
    last_reply: f64,
    warned_no_reply: bool,
    /// Last servo position sent (the steering angle is derived from it).
    servo: Option<f64>,
}

impl VescDriver {
    /// A driver for a link opened at `now`.
    pub fn new(cfg: VescConfig, now: f64) -> VescDriver {
        VescDriver { cfg, dec: Decoder::default(), next_poll: now, last_motor: None, last_reply: now, warned_no_reply: false, servo: None }
    }

    /// The first bytes to send: ask for the firmware version (logged when it comes).
    pub fn hello(&self) -> Vec<u8> {
        Command::FwVersion.frame()
    }

    /// The stop (brake) command.
    pub fn stop(&self) -> Vec<u8> {
        vesc::STOP.frame()
    }

    /// A speed and steering command: the bytes to send.
    pub fn command(&mut self, cmd: Cmd, now: f64) -> Vec<u8> {
        let mut out = self.cfg.motor_for_speed(cmd.speed).frame();
        self.last_motor = Some(now);
        if let Some(s) = self.cfg.servo_for_angle(cmd.steer) {
            out.extend(Command::SetServoPos(s).frame());
            self.servo = Some(s);
        }
        out
    }

    /// The steering angle last sent, rad.
    pub fn steer(&self) -> f64 {
        self.servo.map(|s| self.cfg.angle_for_servo(s)).unwrap_or(0.0)
    }

    /// Whether the VESC answered within the last `secs`.
    pub fn answering(&self, now: f64, secs: f64) -> bool {
        now - self.last_reply <= secs
    }

    /// What is due at `now`: the stop after `cmd_timeout` without a command, and the
    /// telemetry request.
    pub fn poll(&mut self, now: f64) -> Vec<u8> {
        let mut out = Vec::new();
        if let Some(t) = self.last_motor {
            if now - t > self.cfg.cmd_timeout {
                out.extend(vesc::STOP.frame());
                self.last_motor = None;
                log::info!("no motor command for {:.2} s: motor stopped", self.cfg.cmd_timeout);
            }
        }
        if now >= self.next_poll {
            out.extend(Command::GetValues.frame());
            let period = poll_period(self.cfg.poll_rate);
            self.next_poll = if now > self.next_poll + period { now + period } else { self.next_poll + period };
            if !self.warned_no_reply && now - self.last_reply > 3.0 {
                log::warn!("VESC is not answering (USB connected but no reply; is the battery connected?)");
                self.warned_no_reply = true;
            }
        }
        out
    }

    /// How long until `poll` has something to do, s.
    pub fn idle_for(&self, now: f64) -> f64 {
        let timeout = self.last_motor.map_or(f64::INFINITY, |t| t + self.cfg.cmd_timeout - now);
        (self.next_poll - now).min(timeout).max(0.0)
    }

    /// Bytes from the VESC.
    pub fn on_bytes(&mut self, bytes: &[u8], now: f64) -> Vec<Reply> {
        let mut out = Vec::new();
        for payload in self.dec.push(bytes) {
            self.last_reply = now;
            self.warned_no_reply = false;
            if let Some(v) = Values::parse(&payload) {
                out.push(Reply::Telemetry(Telemetry { speed: self.cfg.speed_for_erpm(v.erpm), steer: self.steer(), values: v }));
            } else if let Some(fw) = FwVersion::parse(&payload) {
                log::info!("VESC firmware {}.{:02}, hardware {}", fw.major, fw.minor, fw.hw_name);
                out.push(Reply::Firmware(fw));
            }
        }
        out
    }
}

/// Drive the VESC over `link` until `shutdown` is set (the stop is sent, Ok) or the link
/// fails (Err: the caller reconnects). `clock` gives the time in seconds, `next_cmd` the
/// newest command not yet sent, if any; `on_reply` gets what the VESC says.
pub fn run(
    link: &mut dyn VescTransport,
    cfg: &VescConfig,
    clock: impl Fn() -> f64,
    shutdown: &AtomicBool,
    mut next_cmd: impl FnMut() -> Option<Cmd>,
    mut on_reply: impl FnMut(Reply),
) -> io::Result<()> {
    let mut drv = VescDriver::new(cfg.clone(), clock());
    if shutdown.load(Ordering::SeqCst) {
        return link.write_all(&drv.stop());
    }
    link.write_all(&drv.hello())?;
    let mut buf = [0u8; 512];
    loop {
        if shutdown.load(Ordering::SeqCst) {
            return link.write_all(&drv.stop());
        }
        let now = clock();
        if let Some(c) = next_cmd() {
            link.write_all(&drv.command(c, now))?;
        }
        let due = drv.poll(now);
        if !due.is_empty() {
            link.write_all(&due)?;
        }
        // Not longer than 10 ms: commands come every 50 ms and should go out at once.
        let wait = drv.idle_for(clock()).clamp(0.001, 0.010);
        let n = link.read(&mut buf, Duration::from_secs_f64(wait))?;
        if n > 0 {
            for r in drv.on_bytes(&buf[..n], clock()) {
                on_reply(r);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::sync::Mutex;

    #[test]
    fn poll_period_never_panics() {
        assert_eq!(poll_period(20.0), 0.05);
        assert_eq!(poll_period(0.0), 1.0);
        assert_eq!(poll_period(-5.0), 1.0);
        assert_eq!(poll_period(1e9), 0.005);
        assert_eq!(poll_period(f64::INFINITY), 0.005);
        assert_eq!(poll_period(f64::NAN), 0.05);
    }

    fn sent(bytes: &[u8]) -> Vec<Command> {
        Decoder::default().push(bytes).iter().filter_map(|p| Command::parse(p)).collect()
    }

    #[test]
    fn zero_is_a_brake_and_silence_a_stop() {
        let mut d = VescDriver::new(VescConfig::default(), 0.0);
        assert_eq!(sent(&d.command(Cmd { speed: 0.0, steer: 0.0 }, 0.0)), vec![vesc::STOP, Command::SetServoPos(0.53)]);
        let c = sent(&d.command(Cmd { speed: 1.0, steer: 0.1 }, 0.1));
        assert_eq!(c[0], Command::SetRpm(4614.0));
        assert!((d.steer() - 0.1).abs() < 1e-3);
        // NaN steering: the servo keeps its position.
        assert_eq!(sent(&d.command(Cmd { speed: 1.0, steer: f64::NAN }, 0.2)).len(), 1);
        assert_eq!(sent(&d.poll(0.2)), vec![Command::GetValues]);
        assert!(!sent(&d.poll(0.6)).contains(&vesc::STOP));
        assert!(sent(&d.poll(0.75)).contains(&vesc::STOP), "cmd_timeout");
        assert!(!sent(&d.poll(2.0)).contains(&vesc::STOP), "once");
    }

    #[test]
    fn telemetry_is_the_speed_and_the_steering_sent() {
        let mut d = VescDriver::new(VescConfig::default(), 0.0);
        d.command(Cmd { speed: 1.0, steer: -0.2 }, 0.0);
        let v = Values { erpm: 2307.0, voltage_input: 12.3, ..Default::default() };
        let mut bytes = vesc::encode(&v.payload());
        bytes.extend(vesc::encode(&FwVersion { major: 6, minor: 2, hw_name: "60".into() }.payload()));
        let r = d.on_bytes(&bytes, 0.1);
        let Reply::Telemetry(t) = &r[0] else { panic!("{r:?}") };
        assert!((t.speed - 0.5).abs() < 1e-9 && (t.steer + 0.2).abs() < 1e-3, "{t:?}");
        assert!(matches!(&r[1], Reply::Firmware(fw) if fw.major == 6));
        assert!(d.answering(0.5, 1.0) && !d.answering(1.2, 1.0));
    }

    /// A link that answers every GET_VALUES and fails after a while.
    struct Fake {
        written: Vec<u8>,
        inbox: VecDeque<u8>,
        reads: usize,
        fail_after: usize,
    }

    impl VescTransport for Fake {
        fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
            for c in sent(data) {
                if c == Command::GetValues {
                    self.inbox.extend(vesc::encode(&Values { erpm: 4614.0, ..Default::default() }.payload()));
                }
            }
            self.written.extend_from_slice(data);
            Ok(())
        }
        fn read(&mut self, buf: &mut [u8], _: Duration) -> io::Result<usize> {
            self.reads += 1;
            if self.reads > self.fail_after {
                return Err(io::Error::other("unplugged"));
            }
            let n = buf.len().min(self.inbox.len());
            for b in buf.iter_mut().take(n) {
                *b = self.inbox.pop_front().unwrap();
            }
            Ok(n)
        }
    }

    #[test]
    fn the_loop_sends_commands_reports_telemetry_and_ends_with_the_link_or_a_stop() {
        let mut link = Fake { written: Vec::new(), inbox: VecDeque::new(), reads: 0, fail_after: 5 };
        let shutdown = AtomicBool::new(false);
        let cmds = Mutex::new(vec![Cmd { speed: 0.5, steer: 0.0 }]);
        let mut speeds = Vec::new();
        let r = run(&mut link, &VescConfig::default(), || 0.0, &shutdown, || cmds.lock().unwrap().pop(), |r| {
            if let Reply::Telemetry(t) = r {
                speeds.push(t.speed)
            }
        });
        assert!(r.is_err());
        let c = sent(&link.written);
        assert_eq!(c[0], Command::FwVersion);
        assert!(c.contains(&Command::SetRpm(2307.0)));
        assert_eq!(speeds.first(), Some(&1.0));
        // Shut down: the stop goes out and the loop ends.
        let mut link = Fake { written: Vec::new(), inbox: VecDeque::new(), reads: 0, fail_after: usize::MAX };
        shutdown.store(true, Ordering::SeqCst);
        run(&mut link, &VescConfig::default(), || 0.0, &shutdown, || None, |_| {}).unwrap();
        assert_eq!(sent(&link.written), vec![vesc::STOP]);
    }
}
