//! Steering by the gyroscope: the car turns the way it was asked to.
//!
//! The navigator and the controller ask for a steering angle δ, which on the bicycle model
//! is a circle: curvature tan(δ)/L, a yaw rate r* = v·tan(δ)/L at speed v. What the car
//! drives is something else: the servo's trim (straight is not quite straight), its
//! nonlinearity and backlash, a loose linkage, understeer (the tyres slip sideways and the
//! circle is wider), a camber or a side slope or a crosswind that pulls it to one side.
//! The phone's gyroscope measures the yaw rate the car really has, so the difference can
//! be corrected where it arises, in the servo command, long before it shows up as a metre
//! off the route at the next GPS fix.
//!
//! **The loop.** The yaw rate is compared as a steering angle: the measured r gives the
//! angle the car is effectively driving, atan(L·r/v), and the error is the asked angle
//! less that one. Dividing by v this way is the gain schedule: the yaw rate per radian of
//! steering grows with speed, the error in radians does not, so one set of gains holds
//! from walking pace to full speed. The servo command is
//!
//! ```text
//! u = (δ − trim) / gain + correction,   correction = Kp·e + ∫ Ki·e dt   (e in servo radians)
//! ```
//!
//! with `trim` and `gain` learnt (below) and the correction a PI controller on the error.
//! Its integral (Ki 3/s) crosses over near 3.5 rad/s with a phase margin of about 70°
//! against the servo's slew, the command's way to the VESC and the gyroscope's smoothing
//! (about 0.1 s together; `tests::margins_over_the_speed_range`). The pure-pursuit
//! navigator steers on a scale of seconds (its lookahead is 2-6 m at 1-3 m/s, about
//! 0.3-0.6 rad/s): the inner loop is five to ten times faster, so the navigator sees a car
//! that turns as it asks, and the two do not fight.
//!
//! The error is taken against a model of how the car follows a change of the command (a
//! 0.12 s lag and 0.1 s delay), and the integral waits 0.4 s after a sudden change, so
//! the car's own lag in following a new command is not taken for an error.
//!
//! **Bounds.** The correction is never more than `max_correction` times half the steering
//! range, and changes by at most `rate` rad/s, so a wrong sign or a bad gyroscope can only
//! nudge the steering, and the loop cannot drive the servo into an oscillation faster
//! than the car could follow. The integral stops growing while the servo is at its stop in
//! that direction (anti-windup), and is bounded too.
//!
//! **When it does nothing** (the correction is held as it is, and the learnt trim still
//! applies): below `min_speed` (the yaw rate is small and noisy there: at 0.3 m/s a
//! degree of steering is 0.9°/s), reversing (the same physics, but the car is driven
//! slowly and briefly backwards, and the error of a wrong sign is worst there), while the
//! wheels slip (the gyroscope then shows the car sliding, which the steering cannot fix),
//! and without a fresh gyroscope reading. Between `min_speed` and twice it the gains ramp
//! up; above 2.5 m/s they fall as 1/v, where the tyres' own lag starts to count.
//!
//! **A gyroscope that disagrees.** A yaw rate of the wrong sign (the phone's axes taken
//! the wrong way round) would turn the correction into the opposite of one. If, turning
//! clearly (asked 5° or more, at 0.8 m/s or more), the car is measured turning the other
//! way for 1.5 s, the correction is dropped and stays off until "reset steering", and the
//! screen says so. The bound above limits what it can do before that.
//!
//! **Learning.** The slow part of the correction is the servo's offset: while the car
//! drives straight (asked within 2°), at 0.8 m/s or more, not slipping, settled (error
//! under 3°), and not on a side slope (which pulls the car without being the servo's
//! fault), the integral is moved into `trim` with a time constant of 10 s. After 20 s of
//! such driving the trim counts as learnt; the app keeps it in a file. Turning steadily
//! (asked more than 4° from the trim), the integral that remains is a wrong `gain`: the
//! servo's angle per commanded angle, less understeer. It is learnt the same way once the
//! trim is, bounded to 0.6-1.3, and also kept. The governor and the navigator use the
//! learnt trim and gain for the circles the car can really drive ([`SteeringLoop::reach`]).

use crate::wrap_pi;
use std::collections::VecDeque;

/// Time constant of the reference model, s.
const REF_TAU: f64 = 0.12;
/// Delay of the reference model, cycles (of 50 ms).
const REF_DELAY: usize = 2;
/// A change of the asked angle of more than this (rad) in one cycle is a step.
const STEP: f64 = 0.02;
/// The integral waits this long after a step, s.
const SETTLE: f64 = 0.4;
/// Learning: time constants (s) and when it counts as learnt (s of qualifying driving).
const TRIM_TAU: f64 = 10.0;
const GAIN_TAU: f64 = 10.0;
const LEARNT: f64 = 20.0;
/// Straight: asked within this of zero (rad).
const STRAIGHT: f64 = 0.035;
/// Turning, for the gain: asked this far from the trim (rad).
const TURNING: f64 = 0.07;
/// Settled: the error under this (rad).
const SETTLED: f64 = 0.05;
/// No learning on a side slope steeper than this (rad, about 3°).
const SIDE_SLOPE: f64 = 0.05;
/// No learning below this speed, m/s.
const LEARN_SPEED: f64 = 0.8;
/// Above this speed the gains fall as 1/v, m/s.
const FAST: f64 = 2.5;
/// The gyroscope is given up on when the car is measured turning against an asked angle
/// of more than this (rad, about 5°) for this long (s).
const AGAINST_ASKED: f64 = 0.08;
const AGAINST_TIME: f64 = 1.5;

/// The loop's settings.
#[derive(Clone, Debug)]
pub struct SteeringParams {
    /// Front-to-rear axle distance, m.
    pub wheelbase: f64,
    /// The servo's reach as steering angles, rad: (full right, negative; full left,
    /// positive).
    pub reach: (f64, f64),
    /// No correction below this speed, m/s.
    pub min_speed: f64,
    /// Integral gain, 1/s, and proportional gain.
    pub ki: f64,
    pub kp: f64,
    /// The correction is at most this fraction of half the steering range.
    pub max_correction: f64,
    /// The correction changes by at most this much, rad/s.
    pub rate: f64,
    /// The learnt trim is at most this, rad.
    pub max_trim: f64,
    /// The learnt gain stays within this.
    pub gain_range: (f64, f64),
}

impl Default for SteeringParams {
    fn default() -> Self {
        SteeringParams { wheelbase: 0.33, reach: (-0.263, 0.313), min_speed: 0.5, ki: 3.0, kp: 0.4, max_correction: 0.3, rate: 0.5, max_trim: 0.1, gain_range: (0.6, 1.3) }
    }
}

/// One cycle's inputs.
#[derive(Clone, Copy, Debug)]
pub struct SteerInput {
    /// s.
    pub t: f64,
    /// The steering angle asked for, rad (left positive): the circle tan(δ)/L.
    pub asked: f64,
    /// The car's horizontal speed, m/s (+ forwards).
    pub speed: f64,
    /// The yaw rate now, rad/s counter-clockwise, less the gyroscope's bias; None without
    /// a fresh reading.
    pub yaw_rate: Option<f64>,
    pub slipping: bool,
    /// The road's slope across the car, rad (+ left side up), if known.
    pub side_slope: Option<f64>,
    /// Correct by the gyroscope (else only the learnt trim and gain apply).
    pub feedback: bool,
    pub learn_trim: bool,
    pub learn_gain: bool,
}

/// What the loop is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoopState {
    /// Switched off in the settings.
    Off,
    /// Holding its correction, and why.
    Holding(&'static str),
    Active,
}

#[derive(Clone, Debug)]
pub struct SteeringLoop {
    pub params: SteeringParams,
    trim: f64,
    gain: f64,
    integral: f64,
    /// The correction applied (rate limited), servo rad.
    correction: f64,
    lagged: f64,
    delayed: VecDeque<f64>,
    last_t: Option<f64>,
    last_asked: f64,
    hold_until: f64,
    /// +1 / -1: the servo was at its stop that way in the last cycle.
    saturated: i8,
    /// Seconds of driving the trim and the gain were learnt from.
    trim_time: f64,
    gain_time: f64,
    state: LoopState,
    error: f64,
    /// What was last handed out to be kept, and when.
    saved: Option<(f64, f64)>,
    saved_at: f64,
    reset: bool,
    /// How long the gyroscope has been seen turning against the steering, s, and whether
    /// it has been given up on.
    against: f64,
    distrusted: bool,
}

impl SteeringLoop {
    pub fn new(params: SteeringParams) -> SteeringLoop {
        SteeringLoop {
            params,
            trim: 0.0,
            gain: 1.0,
            integral: 0.0,
            correction: 0.0,
            lagged: 0.0,
            delayed: VecDeque::new(),
            last_t: None,
            last_asked: 0.0,
            hold_until: 0.0,
            saturated: 0,
            trim_time: 0.0,
            gain_time: 0.0,
            state: LoopState::Holding("starting"),
            error: f64::NAN,
            saved: None,
            saved_at: f64::NEG_INFINITY,
            reset: false,
            against: 0.0,
            distrusted: false,
        }
    }

    /// The largest correction, servo rad.
    fn max_correction(&self) -> f64 {
        let (r, l) = self.params.reach;
        (self.params.max_correction * 0.5 * (l - r)).max(0.0)
    }

    /// How much of the gains applies at speed `v`.
    fn schedule(&self, v: f64) -> f64 {
        let m = self.params.min_speed.max(0.05);
        ((v - m) / m).clamp(0.0, 1.0) * (FAST / v).min(1.0)
    }

    /// One control cycle: the steering angle to send to the servo, rad.
    pub fn update(&mut self, i: &SteerInput) -> f64 {
        let dt = match self.last_t {
            Some(t0) if i.t > t0 => (i.t - t0).min(0.2),
            Some(_) => 0.0,
            None => 0.05,
        };
        self.last_t = Some(i.t);
        let asked = if i.asked.is_finite() { i.asked } else { 0.0 };
        if (asked - self.last_asked).abs() > STEP {
            self.hold_until = i.t + SETTLE;
        }
        self.last_asked = asked;
        // How the car would follow the command: a lag and a delay.
        self.lagged += (1.0 - (-dt / REF_TAU).exp()) * (asked - self.lagged);
        self.delayed.push_back(self.lagged);
        while self.delayed.len() > REF_DELAY + 1 {
            self.delayed.pop_front();
        }
        let reference = self.delayed.front().copied().unwrap_or(asked);

        let v = i.speed;
        self.state = if !i.feedback {
            LoopState::Off
        } else if self.distrusted {
            LoopState::Holding("the gyroscope turns against the steering; 'reset steering' after checking it")
        } else if i.yaw_rate.is_none_or(|r| !r.is_finite()) {
            LoopState::Holding("no gyroscope")
        } else if v < -0.05 {
            LoopState::Holding("reversing")
        } else if !(v >= self.params.min_speed) {
            LoopState::Holding("slow")
        } else if i.slipping {
            LoopState::Holding("wheels slipping")
        } else {
            LoopState::Active
        };
        let max = self.max_correction();
        let mut proportional = 0.0;
        self.error = f64::NAN;
        if self.state == LoopState::Active {
            let r = i.yaw_rate.unwrap_or(0.0);
            let measured = (self.params.wheelbase * r / v).atan();
            // Turning clearly one way, measured turning the other.
            if reference.abs() > AGAINST_ASKED && v >= LEARN_SPEED && measured * reference < 0.0 && measured.abs() > AGAINST_ASKED / 2.0 {
                self.against += dt;
            } else {
                self.against = (self.against - dt).max(0.0);
            }
            if self.against > AGAINST_TIME {
                self.distrusted = true;
                self.integral = 0.0;
                self.correction = 0.0;
                self.state = LoopState::Holding("the gyroscope turns against the steering; 'reset steering' after checking it");
                return ((asked - self.trim) / self.gain).clamp(self.params.reach.0, self.params.reach.1);
            }
            let e = reference - measured;
            self.error = e;
            let s = self.schedule(v);
            let e_servo = e / self.gain;
            proportional = s * self.params.kp * e_servo;
            let into_stop = (self.saturated > 0 && e_servo > 0.0) || (self.saturated < 0 && e_servo < 0.0);
            if i.t >= self.hold_until && !into_stop {
                self.integral = (self.integral + s * self.params.ki * e_servo * dt).clamp(-max, max);
            }
        }
        // Held: the correction stays as it is.
        if self.state == LoopState::Active {
            let target = (proportional + self.integral).clamp(-max, max);
            let step = self.params.rate * dt;
            self.correction += (target - self.correction).clamp(-step, step);
        }

        if self.state == LoopState::Active {
            self.learn(i, asked, dt);
        }
        let raw = (asked - self.trim) / self.gain + self.correction;
        let (lo, hi) = self.params.reach;
        self.saturated = if raw > hi {
            1
        } else if raw < lo {
            -1
        } else {
            0
        };
        raw.clamp(lo, hi)
    }

    /// Move the slow part of the correction into the trim and the gain. The servo command
    /// does not change by it: what goes into them comes out of the integral.
    fn learn(&mut self, i: &SteerInput, asked: f64, dt: f64) {
        let settled = i.t >= self.hold_until && self.error.abs() < SETTLED && self.saturated == 0;
        let level = i.side_slope.is_none_or(|s| s.abs() < SIDE_SLOPE);
        if !(settled && level && i.speed >= LEARN_SPEED) {
            return;
        }
        if i.learn_trim && asked.abs() < STRAIGHT {
            let max = self.params.max_trim.abs();
            let new = (self.trim - dt / TRIM_TAU * self.gain * self.integral).clamp(-max, max);
            let d = (new - self.trim) / self.gain;
            self.trim = new;
            self.integral += d;
            self.correction += d;
            self.trim_time += dt;
        }
        let trim_known = self.trim_time >= LEARNT || !i.learn_trim;
        let turn = asked - self.trim;
        if i.learn_gain && trim_known && turn.abs() > TURNING {
            let (lo, hi) = self.params.gain_range;
            let g = 1.0 / self.gain;
            let new = (g + dt / GAIN_TAU * self.integral / turn).clamp(1.0 / hi.max(0.01), 1.0 / lo.max(0.01));
            let d = turn * (new - g);
            self.gain = 1.0 / new;
            self.integral -= d;
            self.correction -= d;
            self.gain_time += dt;
        }
    }

    /// The angle the car effectively steers at for a servo angle `u` (the learnt trim and
    /// gain): for the odometry when the gyroscope is not there.
    pub fn effective(&self, u: f64) -> f64 {
        self.gain * u + self.trim
    }

    /// The steering angles the car can really drive (right, negative; left, positive), by
    /// the learnt trim and gain at the servo's stops.
    pub fn reach(&self) -> (f64, f64) {
        let (lo, hi) = self.params.reach;
        (self.effective(lo).min(0.0), self.effective(hi).max(0.0))
    }

    pub fn trim(&self) -> f64 {
        self.trim
    }

    pub fn gain(&self) -> f64 {
        self.gain
    }

    /// The correction applied now (servo rad).
    pub fn correction(&self) -> f64 {
        self.correction
    }

    /// The last error (asked less driven, rad); NaN when not active.
    pub fn error(&self) -> f64 {
        self.error
    }

    pub fn state(&self) -> LoopState {
        self.state
    }

    pub fn trim_learnt(&self) -> bool {
        self.trim_time >= LEARNT
    }

    pub fn gain_learnt(&self) -> bool {
        self.gain_time >= LEARNT
    }

    /// A trim and gain kept from before (the app's file): taken as learnt.
    pub fn set_learned(&mut self, trim: f64, gain: f64) {
        let max = self.params.max_trim.abs();
        let (lo, hi) = self.params.gain_range;
        if trim.is_finite() && gain.is_finite() {
            self.trim = trim.clamp(-max, max);
            self.gain = gain.clamp(lo, hi);
            self.trim_time = LEARNT;
            self.gain_time = if gain != 1.0 { LEARNT } else { 0.0 };
            self.saved = Some((self.trim, self.gain));
        }
    }

    /// Forget the trim and the gain and learn them again (the website's "reset steering").
    pub fn reset(&mut self) {
        self.trim = 0.0;
        self.gain = 1.0;
        self.integral = 0.0;
        self.correction = 0.0;
        self.trim_time = 0.0;
        self.gain_time = 0.0;
        self.reset = true;
        self.against = 0.0;
        self.distrusted = false;
    }

    /// The gyroscope has been given up on (it turned against the steering).
    pub fn distrusted(&self) -> bool {
        self.distrusted
    }

    /// The trim and gain to keep, when they have been learnt and changed since the last
    /// call (at most every 10 s), or were reset.
    pub fn take_learned(&mut self, t: f64) -> Option<(f64, f64)> {
        if std::mem::take(&mut self.reset) {
            self.saved = Some((self.trim, self.gain));
            self.saved_at = t;
            return Some((self.trim, self.gain));
        }
        if !self.trim_learnt() || t - self.saved_at < 10.0 {
            return None;
        }
        let changed = self.saved.is_none_or(|(a, b)| (a - self.trim).abs() > 0.2f64.to_radians() || (b - self.gain).abs() > 0.02);
        changed.then(|| {
            self.saved = Some((self.trim, self.gain));
            self.saved_at = t;
            (self.trim, self.gain)
        })
    }

    /// For the screen: "steering trim +1.8°, learnt, gain 0.91; gyro correction on".
    pub fn describe(&self) -> String {
        let learnt = if self.trim_learnt() { "learnt".to_string() } else { format!("learning ({:.0}%)", 100.0 * self.trim_time / LEARNT) };
        let gain = if self.gain_learnt() { format!(", gain {:.2}", self.gain) } else { String::new() };
        let state = match self.state {
            LoopState::Off => "gyro correction off".to_string(),
            LoopState::Holding(why) => format!("gyro correction held ({why})"),
            LoopState::Active => format!("gyro correction {:+.1}°", self.correction.to_degrees()),
        };
        format!("steering trim {:+.1}°, {learnt}{gain}; {state}", self.trim.to_degrees())
    }
}

/// Holding the heading while the controller's steering stick is centred: the car drives
/// straight on, whatever pulls it aside, until the stick moves.
#[derive(Clone, Debug, Default)]
pub struct HeadingHold {
    /// The gyroscope's heading, rad (arbitrary zero), and its last time.
    heading: f64,
    at: Option<f64>,
    /// The heading to keep, once the car drives straight with the stick centred.
    target: Option<f64>,
    straight_since: Option<f64>,
}

/// Heading hold: the yaw rate asked per radian off (1/s), the largest steering it adds
/// (rad), and how long the car must have been driving straight before it holds (s).
const HOLD_GAIN: f64 = 1.0;
const HOLD_MAX: f64 = 0.05;
const HOLD_AFTER: f64 = 0.3;
/// Straight: turning slower than this, rad/s.
const HOLD_STRAIGHT: f64 = 0.05;

impl HeadingHold {
    /// A gyroscope reading (rad/s, less its bias) at `t`.
    pub fn on_gyro(&mut self, t: f64, rate: f64) {
        if let Some(t0) = self.at {
            let dt = t - t0;
            if dt > 0.0 && dt < 0.2 && rate.is_finite() {
                self.heading += rate * dt;
            }
        }
        if self.at.is_none_or(|t0| t > t0) {
            self.at = Some(t);
        }
    }

    pub fn holding(&self) -> bool {
        self.target.is_some()
    }

    /// Let go: the next centred stick starts afresh.
    pub fn release(&mut self) {
        self.target = None;
        self.straight_since = None;
    }

    /// The steering angle to ask for, given the stick's (`stick`, rad; exactly 0 when
    /// centred), the speed, and the yaw rate now (None: no fresh gyroscope).
    pub fn steer(&mut self, t: f64, stick: f64, speed: f64, yaw_rate: Option<f64>, min_speed: f64, wheelbase: f64) -> f64 {
        let centred = stick == 0.0;
        let Some(rate) = yaw_rate.filter(|r| r.is_finite() && centred && speed >= min_speed) else {
            self.target = None;
            self.straight_since = None;
            return stick;
        };
        match self.target {
            None => {
                if rate.abs() < HOLD_STRAIGHT {
                    let since = *self.straight_since.get_or_insert(t);
                    if t - since >= HOLD_AFTER {
                        self.target = Some(self.heading);
                    }
                } else {
                    self.straight_since = None;
                }
                0.0
            }
            Some(h0) => {
                let wanted = -HOLD_GAIN * wrap_pi(self.heading - h0);
                (wheelbase * wanted / speed).atan().clamp(-HOLD_MAX, HOLD_MAX)
            }
        }
    }
}

/// The road's slope across the car, from the phone's roll: the roll less the phone's own
/// lean in its mount, which is the roll's mean over the last 50 m or so driven (roads lean
/// either way, about level on the whole). A car that sets off on a side slope and stays on
/// it takes the slope for the mount's lean: what it learns there as the servo's trim it
/// unlearns on level ground (and the trim is bounded).
#[derive(Clone, Debug, Default)]
pub struct SideSlope {
    roll: Option<(f64, f64)>,
    sum: (f64, f64),
    distance: f64,
}

/// The mount's lean is averaged over about this many metres, and known after this many.
const ROLL_AVERAGE: f64 = 50.0;
const ROLL_KNOWN: f64 = 10.0;

impl SideSlope {
    /// The phone's roll at `t` (rad, + left side up).
    pub fn on_roll(&mut self, t: f64, roll: f64) {
        if !roll.is_finite() {
            return;
        }
        self.roll = Some(match self.roll {
            Some((old, t0)) => (old + (1.0 - (-(t - t0).clamp(0.0, 1.0) / 0.5).exp()) * (roll - old), t),
            None => (roll, t),
        });
    }

    /// The car drove `ds` m. Once the mount's lean is known, a roll far from it (a side
    /// slope) counts a twentieth: a long slope does not become the mount's lean, and a
    /// phone moved in its mount is still followed, slowly (over a kilometre or so).
    pub fn on_travel(&mut self, ds: f64) {
        let (Some((roll, _)), true) = (self.roll, ds.is_finite() && ds != 0.0) else { return };
        let mean = (self.sum.1 > 0.0).then(|| self.sum.0 / self.sum.1);
        let slope = mean.is_some_and(|m| self.distance >= ROLL_KNOWN && (roll - m).abs() >= SIDE_SLOPE);
        let w = ds.abs() * if slope { 0.05 } else { 1.0 };
        let fade = (-w / ROLL_AVERAGE).exp();
        self.sum = (self.sum.0 * fade + roll * w, self.sum.1 * fade + w);
        self.distance += ds.abs();
    }

    /// The side slope at `t`, rad, once the mount's lean is known.
    pub fn slope(&self, t: f64) -> Option<f64> {
        let (roll, at) = self.roll?;
        (self.distance >= ROLL_KNOWN && t - at < 1.0 && self.sum.1 > 0.0).then(|| roll - self.sum.0 / self.sum.1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A car on simulated time at 20 Hz: the servo slews at 3 rad/s, the wheels sit at
    /// `gain`·servo + `trim` within `backlash`, the command takes 0.05 s to arrive and the
    /// gyroscope smooths over 0.04 s.
    struct Plant {
        trim: f64,
        gain: f64,
        backlash: f64,
        servo: f64,
        wheels: f64,
        pending: VecDeque<f64>,
        gyro: f64,
        wheelbase: f64,
    }

    impl Plant {
        fn new(trim: f64, gain: f64, backlash: f64) -> Plant {
            Plant { trim, gain, backlash, servo: 0.0, wheels: trim, pending: VecDeque::from(vec![0.0]), gyro: 0.0, wheelbase: 0.33 }
        }

        /// 50 ms with the command `u` at speed `v`: the gyroscope's reading after.
        fn step(&mut self, u: f64, v: f64) -> f64 {
            self.pending.push_back(u);
            let target = self.pending.pop_front().unwrap();
            for _ in 0..10 {
                let dt = 0.005;
                self.servo += (target - self.servo).clamp(-3.0 * dt, 3.0 * dt);
                let want = self.gain * self.servo + self.trim;
                let half = self.backlash / 2.0;
                self.wheels = self.wheels.clamp(want - half, want + half);
                let r = v * self.wheels.tan() / self.wheelbase;
                self.gyro += (1.0 - (-dt / 0.04f64).exp()) * (r - self.gyro);
            }
            self.gyro
        }
    }

    fn input(t: f64, asked: f64, v: f64, r: f64) -> SteerInput {
        SteerInput { t, asked, speed: v, yaw_rate: Some(r), slipping: false, side_slope: Some(0.0), feedback: true, learn_trim: true, learn_gain: true }
    }

    /// Drive `secs` at `v` asking `asked(t)`: (time, asked, effective angle driven) each cycle.
    fn drive(l: &mut SteeringLoop, p: &mut Plant, t0: f64, secs: f64, v: f64, asked: impl Fn(f64) -> f64) -> Vec<(f64, f64, f64)> {
        let mut out = Vec::new();
        let mut r = p.gyro;
        let n = (secs / 0.05).round() as usize;
        for k in 0..n {
            let t = t0 + k as f64 * 0.05;
            let a = asked(t);
            let u = l.update(&input(t, a, v, r));
            r = p.step(u, v);
            out.push((t, a, (p.wheelbase * r / v).atan()));
        }
        out
    }

    #[test]
    fn a_trimmed_servo_drives_straight_and_the_trim_is_learnt() {
        let mut l = SteeringLoop::new(SteeringParams::default());
        let mut p = Plant::new(3f64.to_radians(), 1.0, 0.0);
        let run = drive(&mut l, &mut p, 0.0, 40.0, 1.2, |_| 0.0);
        // Within 2 s the car drives straight to a tenth of a degree.
        let late = run.iter().filter(|s| s.0 > 2.0).map(|s| s.2.abs()).fold(0.0, f64::max);
        assert!(late < 0.15f64.to_radians(), "{}", late.to_degrees());
        // The trim has taken over the correction.
        assert!(l.trim_learnt());
        assert!((l.trim() - 3f64.to_radians()).abs() < 0.2f64.to_radians(), "trim {}", l.trim().to_degrees());
        assert!(l.correction().abs() < 0.1f64.to_radians());
        assert!(l.describe().contains("°, learnt;"), "{}", l.describe());
        // Kept: handed out once, then not again until it changes.
        let (trim, gain) = l.take_learned(40.0).unwrap();
        assert!(l.take_learned(60.0).is_none());
        // A new loop with it drives straight from the first moment.
        let mut l2 = SteeringLoop::new(SteeringParams::default());
        l2.set_learned(trim, gain);
        let mut p = Plant::new(3f64.to_radians(), 1.0, 0.0);
        let run = drive(&mut l2, &mut p, 0.0, 2.0, 1.2, |_| 0.0);
        // (The first quarter second is the plant starting with its wheels at 3°.)
        assert!(run.iter().skip(5).all(|s| s.2.abs() < 0.2f64.to_radians()));
        l2.reset();
        assert_eq!(l2.take_learned(2.0), Some((0.0, 1.0)));
    }

    #[test]
    fn understeer_is_corrected_and_the_gain_learnt() {
        let mut l = SteeringLoop::new(SteeringParams::default());
        let mut p = Plant::new(0.0, 0.8, 0.0);
        // Straight for the trim, then left and right curves of 8° in turn.
        let asked = |t: f64| if t < 25.0 { 0.0 } else if ((t - 25.0) / 10.0) as i64 % 2 == 0 { 0.14 } else { -0.14 };
        let run = drive(&mut l, &mut p, 0.0, 145.0, 1.5, asked);
        // In each curve, after two seconds, the car turns as asked within 0.3°.
        let worst = run.iter().filter(|s| s.0 > 26.0 && ((s.0 - 25.0) % 10.0) > 2.0).map(|s| (s.2 - s.1).abs()).fold(0.0, f64::max);
        assert!(worst < 0.3f64.to_radians(), "{}", worst.to_degrees());
        assert!(l.gain_learnt() && (l.gain() - 0.8).abs() < 0.03, "gain {}", l.gain());
        let (lo, hi) = l.reach();
        assert!((hi - 0.8 * 0.313).abs() < 0.01 && (lo + 0.8 * 0.263).abs() < 0.01, "{lo} {hi}");
    }

    #[test]
    fn backlash_does_not_make_it_hunt() {
        let mut l = SteeringLoop::new(SteeringParams::default());
        let mut p = Plant::new(2f64.to_radians(), 1.0, 2f64.to_radians());
        let run = drive(&mut l, &mut p, 0.0, 30.0, 1.2, |_| 0.0);
        // Straight within half the backlash, and the servo does not swing back and forth:
        // after the first seconds the correction changes sign rarely and stays small.
        let late: Vec<_> = run.iter().filter(|s| s.0 > 5.0).collect();
        let worst = late.iter().map(|s| s.2.abs()).fold(0.0, f64::max);
        assert!(worst < 1f64.to_radians(), "{}", worst.to_degrees());
        let mean = late.iter().map(|s| s.2).sum::<f64>() / late.len() as f64;
        assert!(mean.abs() < 0.3f64.to_radians(), "drifts {}", mean.to_degrees());
    }

    #[test]
    fn bounded_rate_limited_and_no_windup() {
        let params = SteeringParams::default();
        let max = params.max_correction * 0.5 * (params.reach.1 - params.reach.0);
        let mut l = SteeringLoop::new(params);
        // A gyroscope that says the car turns hard right whatever it does (a wrong sign, a
        // broken sensor): the correction goes to its bound, no further, at its rate.
        let mut last = 0.0;
        for k in 0..200 {
            let t = k as f64 * 0.05;
            l.update(&SteerInput { learn_trim: false, learn_gain: false, ..input(t, 0.0, 1.2, -1.0) });
            assert!((l.correction() - last).abs() <= 0.5 * 0.05 + 1e-9);
            assert!(l.correction() <= max + 1e-9);
            last = l.correction();
        }
        assert!((l.correction() - max).abs() < 1e-9);
        // At full lock left for 10 s with the car unable to turn more: the integral does
        // not grow while the servo is at its stop, so coming back is immediate.
        let mut l = SteeringLoop::new(SteeringParams::default());
        let mut p = Plant::new(0.0, 0.7, 0.0);
        drive(&mut l, &mut p, 0.0, 10.0, 1.2, |_| 0.4);
        let run = drive(&mut l, &mut p, 10.0, 3.0, 1.2, |_| 0.1);
        let after = run.iter().filter(|s| s.0 > 11.5).map(|s| (s.2 - 0.1).abs()).fold(0.0, f64::max);
        assert!(after < 0.5f64.to_radians(), "{}", after.to_degrees());
    }

    #[test]
    fn held_while_slipping_slow_reversing_or_without_a_gyroscope() {
        let mut l = SteeringLoop::new(SteeringParams::default());
        let mut p = Plant::new(3f64.to_radians(), 1.0, 0.0);
        drive(&mut l, &mut p, 0.0, 3.0, 1.2, |_| 0.0);
        let c = l.correction();
        assert!(c.abs() > 1f64.to_radians());
        for (i, why) in [
            (SteerInput { slipping: true, ..input(3.0, 0.0, 1.2, 1.0) }, LoopState::Holding("wheels slipping")),
            (input(3.05, 0.0, 0.3, 1.0), LoopState::Holding("slow")),
            (input(3.1, 0.0, -0.8, 1.0), LoopState::Holding("reversing")),
            (SteerInput { yaw_rate: None, ..input(3.15, 0.0, 1.2, 0.0) }, LoopState::Holding("no gyroscope")),
            (SteerInput { feedback: false, ..input(3.2, 0.0, 1.2, 1.0) }, LoopState::Off),
        ] {
            let u = l.update(&i);
            assert_eq!(l.state(), why);
            // A gyroscope reading of 1 rad/s did not move the correction.
            assert!((l.correction() - c).abs() < 1e-12);
            assert!((u - (c - l.trim())).abs() < 1e-9);
        }
    }

    /// The phone's yaw rate the wrong way round: the correction would steer further off.
    /// It is bounded until the loop sees the car turning against a clear turn, then off.
    #[test]
    fn a_gyroscope_of_the_wrong_sign_is_given_up_on() {
        let mut l = SteeringLoop::new(SteeringParams::default());
        let mut p = Plant::new(0.0, 1.0, 0.0);
        let mut r = 0.0;
        let mut off_at = None;
        for k in 0..200 {
            let t = k as f64 * 0.05;
            let u = l.update(&input(t, 0.15, 1.2, -r));
            r = p.step(u, 1.2);
            if l.distrusted() && off_at.is_none() {
                off_at = Some(t);
            }
        }
        let off_at = off_at.expect("given up on");
        assert!(off_at < 2.5, "{off_at}");
        assert_eq!(l.correction(), 0.0);
        assert!(l.describe().contains("turns against the steering"), "{}", l.describe());
        // The car turns as the servo is told, uncorrected.
        assert!(((1.2 * 0.33f64.recip() * 0.15f64.tan()) - r).abs() < 0.01);
        l.reset();
        assert!(!l.distrusted());
    }

    #[test]
    fn no_learning_on_a_side_slope() {
        let mut l = SteeringLoop::new(SteeringParams::default());
        let mut p = Plant::new(2f64.to_radians(), 1.0, 0.0);
        let mut r = 0.0;
        for k in 0..600 {
            let t = k as f64 * 0.05;
            let u = l.update(&SteerInput { side_slope: Some(0.1), ..input(t, 0.0, 1.2, r) });
            r = p.step(u, 1.2);
        }
        // Corrected, but nothing learnt from it.
        assert!(r.abs() < 0.005);
        assert_eq!(l.trim(), 0.0);
        assert!(!l.trim_learnt());
    }

    /// The loop's margins over the speed range: L(jω) = C(jω)·P(jω), with the PI scaled by
    /// the schedule, the plant a gain with a first-order lag (the servo and the gyroscope's
    /// smoothing, 0.06 s) and a delay (the cycle's half, the command's way, 0.1 s), and the
    /// plant's gain as low as understeer (0.6) and as high as an over-eager servo (1.3).
    #[test]
    fn margins_over_the_speed_range() {
        let p = SteeringParams::default();
        let l = SteeringLoop::new(p.clone());
        for v in [0.6, 0.8, 1.0, 1.5, 2.0, 3.0, 4.0] {
            for k in [0.6, 1.0, 1.3] {
                let s = l.schedule(v);
                let (tau, delay) = (0.06, 0.1);
                let open = |w: f64| {
                    // C = s (Kp + Ki/(jw)); P = k e^{-jw delay} / (1 + jw tau); as (gain, phase).
                    let c = (s * p.kp, -s * p.ki / w);
                    let (cm, cp) = (c.0.hypot(c.1), c.1.atan2(c.0));
                    let pm = k / (1.0 + (w * tau).powi(2)).sqrt();
                    let pp = -(w * tau).atan() - w * delay;
                    (cm * pm, cp + pp)
                };
                // Gain crossover and the phase margin there; phase crossover and the gain
                // margin there.
                let ws: Vec<f64> = (0..4000).map(|i| 0.01 * 1.003f64.powi(i)).collect();
                let wc = ws.iter().copied().find(|&w| open(w).0 < 1.0).unwrap();
                let pm = 180.0 + open(wc).1.to_degrees();
                let w180 = ws.iter().copied().find(|&w| open(w).1 < -std::f64::consts::PI).unwrap();
                let gm = -20.0 * open(w180).0.log10();
                println!("v {v} m/s, plant gain {k}: crossover {wc:.1} rad/s, phase margin {pm:.0}°, gain margin {gm:.1} dB");
                assert!(pm > 45.0 && gm > 6.0, "v {v} k {k}: phase margin {pm:.0}°, gain margin {gm:.1} dB");
                // Faster than the navigator's 0.3-0.6 rad/s: several times at the usual
                // speeds (1-2.5 m/s), at least twice at full speed with strong understeer.
                if v >= 1.0 {
                    let need = if v <= 2.5 { 1.5 } else { 1.0 };
                    assert!(wc > need, "v {v} k {k}: crossover {wc:.2} rad/s");
                }
            }
        }
    }

    #[test]
    fn heading_hold() {
        let mut h = HeadingHold::default();
        let mut t = 0.0;
        // Centred, straight, 0.3 s: holding from then on.
        for _ in 0..8 {
            h.on_gyro(t, 0.0);
            assert_eq!(h.steer(t, 0.0, 1.0, Some(0.0), 0.5, 0.33), 0.0);
            t += 0.05;
        }
        assert!(h.holding());
        // Pulled left by 2°: it steers right, a little.
        for _ in 0..4 {
            h.on_gyro(t, 0.1745);
            t += 0.05;
        }
        h.on_gyro(t, 0.0);
        let s = h.steer(t, 0.0, 1.0, Some(0.0), 0.5, 0.33);
        assert!(s < 0.0 && s > -HOLD_MAX, "{s}");
        // The stick moves: released, the stick's angle passes through.
        assert_eq!(h.steer(t, 0.1, 1.0, Some(0.0), 0.5, 0.33), 0.1);
        assert!(!h.holding());
        // Slow: no hold.
        assert_eq!(h.steer(t, 0.0, 0.2, Some(0.0), 0.5, 0.33), 0.0);
    }

    #[test]
    fn side_slope_is_the_roll_less_the_mount() {
        let mut s = SideSlope::default();
        // The phone leans 4° in its mount; 20 m on level ground, then a 5° side slope.
        let mut t = 0.0;
        for _ in 0..200 {
            s.on_roll(t, 4f64.to_radians());
            s.on_travel(0.1);
            t += 0.1;
        }
        assert!(s.slope(t - 0.1).unwrap().abs() < 1e-6);
        for _ in 0..20 {
            s.on_roll(t, 9f64.to_radians());
            s.on_travel(0.1);
            t += 0.1;
        }
        assert!((s.slope(t - 0.1).unwrap().to_degrees() - 5.0).abs() < 0.2);
        // 50 m along the slope: still a slope (a twentieth of it has gone into the mean).
        for _ in 0..500 {
            s.on_roll(t, 9f64.to_radians());
            s.on_travel(0.1);
            t += 0.1;
        }
        assert!((s.slope(t - 0.1).unwrap().to_degrees() - 5.0).abs() < 1.0);
        assert!(SideSlope::default().slope(0.0).is_none());
    }

    // ---------------------------------------------------------------------------------
    // Edges (TEST-NAV's matrix).

    /// Not-a-number and infinite inputs: the servo command stays a number within reach,
    /// and the loop works on afterwards.
    #[test]
    fn numbers_that_are_not_numbers() {
        let mut l = SteeringLoop::new(SteeringParams::default());
        let (lo, hi) = l.params.reach;
        let mut p = Plant::new(3f64.to_radians(), 1.0, 0.0);
        drive(&mut l, &mut p, 0.0, 5.0, 1.2, |_| 0.0);
        let (n, i) = (f64::NAN, f64::INFINITY);
        for inp in [
            input(5.0, n, 1.2, 0.0),
            input(5.05, i, 1.2, 0.0),
            input(5.1, -i, 1.2, 0.0),
            input(5.15, 0.0, n, 0.0),
            input(5.2, 0.0, i, 0.0),
            input(5.25, 0.0, -i, 0.0),
            input(5.3, 0.0, 1.2, n),
            input(5.35, 0.0, 1.2, i),
            input(5.4, 0.0, 1.2, -i),
            SteerInput { side_slope: Some(n), ..input(5.45, 0.0, 1.2, 0.0) },
            SteerInput { side_slope: Some(i), ..input(5.5, 0.0, 1.2, 0.0) },
            input(n, 0.0, 1.2, 0.0),
            input(i, 0.0, 1.2, 0.0),
        ] {
            let u = l.update(&inp);
            assert!(u.is_finite() && u >= lo && u <= hi, "{inp:?}: {u}");
            assert!(l.correction().is_finite() && l.trim().is_finite() && l.gain().is_finite(), "{inp:?}");
        }
        // A time that was not a number (or infinite) does not stop the clock for good: the
        // loop learns on.
        let mut l = SteeringLoop::new(SteeringParams::default());
        let mut p = Plant::new(3f64.to_radians(), 1.0, 0.0);
        l.update(&input(f64::NAN, 0.3, 1.2, 0.0));
        let run = drive(&mut l, &mut p, 0.0, 30.0, 1.2, |_| 0.0);
        let late = run.iter().filter(|s| s.0 > 5.0).map(|s| s.2.abs()).fold(0.0, f64::max);
        assert!(late < 0.3f64.to_radians(), "{}", late.to_degrees());
        assert!(l.trim() > 2f64.to_radians(), "{}", l.trim().to_degrees());
        // A clock that goes back: no time passes, nothing breaks.
        let u = l.update(&input(10.0, 0.0, 1.2, 0.0));
        assert!(u.is_finite());
        let run = drive(&mut l, &mut p, 10.05, 5.0, 1.2, |_| 0.0);
        assert!(run.iter().all(|s| s.2.abs() < 0.5f64.to_radians()));
    }

    /// The trim kept in a file that is corrupt or from another car.
    #[test]
    fn a_bad_saved_trim() {
        let p = SteeringParams::default();
        let mut l = SteeringLoop::new(p.clone());
        l.set_learned(f64::NAN, 1.0);
        l.set_learned(0.01, f64::INFINITY);
        assert_eq!((l.trim(), l.gain(), l.trim_learnt()), (0.0, 1.0, false));
        l.set_learned(5.0, 0.0);
        assert_eq!((l.trim(), l.gain()), (p.max_trim, p.gain_range.0));
        l.set_learned(-5.0, 100.0);
        assert_eq!((l.trim(), l.gain()), (-p.max_trim, p.gain_range.1));
        let (r, left) = l.reach();
        assert!(r < 0.0 && left > 0.0, "{r} {left}");
        // learn_trim off: no trim learnt, whatever the car does.
        let mut l = SteeringLoop::new(p);
        let mut plant = Plant::new(3f64.to_radians(), 1.0, 0.0);
        let mut r = 0.0;
        for k in 0..400 {
            let t = k as f64 * 0.05;
            let u = l.update(&SteerInput { learn_trim: false, learn_gain: false, ..input(t, 0.0, 1.2, r) });
            r = plant.step(u, 1.2);
        }
        assert_eq!(l.trim(), 0.0);
        // The correction does the work (the wheels sit 3° left: the servo 3° right).
        assert!((l.correction() + 3f64.to_radians()).abs() < 0.3f64.to_radians(), "{}", l.correction().to_degrees());
        assert!(l.take_learned(100.0).is_none());
    }

    /// Low speed and reversing: the correction is held, the learnt trim still applies (it
    /// is the wheels' offset whichever way the car goes), and nothing is learnt.
    #[test]
    fn slow_and_reversing_hold_and_learn_nothing() {
        let mut l = SteeringLoop::new(SteeringParams::default());
        l.set_learned(0.03, 1.0);
        for (k, v) in [0.0, 0.1, 0.49, -0.04, -0.5, -2.0].into_iter().enumerate() {
            let u = l.update(&input(k as f64 * 0.05, 0.1, v, 1.0));
            assert!((u - 0.07).abs() < 1e-9, "{v}: {u}");
            assert_eq!(l.trim(), 0.03);
        }
        // Between min_speed and twice it the gains ramp up: at 0.5 m/s nothing yet.
        let mut l = SteeringLoop::new(SteeringParams::default());
        for k in 0..100 {
            l.update(&input(k as f64 * 0.05, 0.0, 0.5, 0.2));
        }
        assert_eq!(l.correction(), 0.0);
        // The trim is not learnt below LEARN_SPEED either.
        let mut l = SteeringLoop::new(SteeringParams::default());
        let mut p = Plant::new(3f64.to_radians(), 1.0, 0.0);
        drive(&mut l, &mut p, 0.0, 30.0, 0.7, |_| 0.0);
        assert!(!l.trim_learnt() && l.trim() == 0.0, "{}", l.trim());
    }

    /// The gyroscope's sign: a car turning the way it is asked is never given up on, at
    /// any speed or turn (also with a large trim to correct first).
    #[test]
    fn a_good_gyroscope_is_never_distrusted() {
        for (v, a, trim) in [(0.6, 0.25, 0.0), (1.2, -0.25, 0.05), (3.0, 0.1, -0.05), (1.5, 0.0, 0.08)] {
            let mut l = SteeringLoop::new(SteeringParams::default());
            let mut p = Plant::new(trim, 1.0, 0.0);
            drive(&mut l, &mut p, 0.0, 20.0, v, move |t| if t < 10.0 { a } else { -a });
            assert!(!l.distrusted(), "{v} {a} {trim}");
        }
    }
}
