//! Where the car is and which way it points: a small extended Kalman filter over the
//! odometry, the gyroscope, the GPS and the compass.
//!
//! The state is the position (x east, y north, m, in a local plane), the heading (rad,
//! counter-clockwise from east), the gyroscope's bias (rad/s), the odometry's scale (true
//! speed / VESC speed) and the GPS error that wanders slowly (east, north, m).
//!
//! * Prediction: the VESC's speed times the scale along the heading, the gyroscope's yaw
//!   rate less its bias (or the steering angle's, much less trusted, without a gyroscope).
//! * A GPS position measures position plus the wandering GPS error. A phone's fix is off by
//!   a few metres in a direction that changes over tens of seconds, not from fix to fix:
//!   with that error in the state the filter knows that ten fixes in a row are not ten
//!   independent looks, never trusts the position more than the GPS can give, and follows
//!   the GPS slowly instead of being pulled about by each fix. Half of the variance the
//!   receiver reports is taken as the fix's own noise, the rest as the wandering part.
//! * A GPS course (Doppler, not the direction between two fixes) measures the heading when
//!   the car drives fast enough; the GPS speed measures the odometry's scale (wheel size,
//!   slip on grass).
//! * The compass measures the heading, mainly when slow or standing (see `compass`).
//! * Standing still, the gyroscope measures its own bias.
//!
//! Each measurement is applied at the time it was made: the filter keeps the last few
//! seconds of odometry and measurements, goes back to the measurement's time and replays
//! what came after. A phone's fix is 0.3-1 s old; applied on arrival it would put a car
//! doing 1.2 m/s up to a metre behind where it is, along the route and, in turns, beside it.
//!
//! A fix that does not fit the estimate within its uncertainty (the Mahalanobis distance of
//! its innovation, 99.9 % for two degrees of freedom) is not used: a multipath fix 20 m off
//! does not move the car's position, and the car does not steer towards it. Only when the
//! fixes have disagreed with the estimate for `reacquire_time` seconds in a row, and agree
//! with each other, is the estimate the one that is wrong (the car was carried, the wheels
//! slipped for a long time): it is moved to them. Seconds, not fixes: multipath lasts
//! seconds whatever the fix rate, and four fixes in the same wrong place happen at 1 Hz.
//! Multipath that stays in one place for longer (parked beside a glass wall) does move the
//! estimate; the good fixes after it move it back after the same time.

use crate::wrap_pi;

const N: usize = 7;
type V = [f64; N];
type M = [[f64; N]; N];

const X: usize = 0;
const Y: usize = 1;
const YAW: usize = 2;
const BG: usize = 3;
const SCALE: usize = 4;
const BX: usize = 5;
const BY: usize = 6;

/// χ² for 99.9 % with one and two degrees of freedom.
const GATE_1: f64 = 10.83;
const GATE_2: f64 = 13.82;
/// A heading less certain than this (σ, rad) is no heading.
const HEADING_LOST: f64 = std::f64::consts::FRAC_PI_2;
/// How much history is kept for measurements that arrive late, s.
const HISTORY: f64 = 3.0;
/// Android's accuracy is the radius of 68 % confidence: 1.51 sigma per axis for a round
/// two-dimensional normal error.
pub const ACCURACY_PER_SIGMA: f64 = 1.51;

/// What the filter assumes about its sensors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EstimatorParams {
    /// Standard deviation (per axis) and correlation time of the GPS error that wanders
    /// slowly, m and s. The standard deviation is the least assumed: when the receiver
    /// reports a worse accuracy (under trees, beside buildings), half of its variance is
    /// taken as this wandering error instead, at once, so that a stretch of bad fixes
    /// moves the estimate little and the odometry carries the car through it.
    pub gps_bias: f64,
    pub gps_bias_time: f64,
    /// How long fixes must agree with each other and not with the estimate before the
    /// estimate is moved to them, s (at least three fixes).
    pub reacquire_time: f64,
    /// The GPS course is used above this speed (m/s), and above 2.5 times its own error.
    pub course_min_speed: f64,
    /// Relative error of the odometry's speed (wheel size, slip), 1 sigma.
    pub odometry_noise: f64,
    /// White noise of the gyroscope's yaw rate, rad/s per root Hz.
    pub gyro_noise: f64,
}

impl Default for EstimatorParams {
    fn default() -> Self {
        EstimatorParams { gps_bias: 2.0, gps_bias_time: 45.0, reacquire_time: 8.0, course_min_speed: 0.5, odometry_noise: 0.05, gyro_noise: 0.003 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Ev {
    /// The car moved since the time before at `v` (VESC, m/s) turning at `w` (rad/s).
    Odom { v: f64, w: f64, gyro: bool, slip: bool },
    /// Measurements; `use_it` is the gate's verdict, decided once when it arrived.
    Position { z: (f64, f64), var: f64, use_it: bool },
    Course { z: f64, var: f64 },
    Speed { z: f64, var: f64 },
    Heading { z: f64, var: f64 },
    /// The heading is this, whatever it was (courses in a row disagreed with it): set in
    /// the replay too, where the states before still knew the old one.
    ResetHeading { z: f64, var: f64 },
    ZeroRate { z: f64, var: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct State {
    t: f64,
    x: V,
    p: M,
    pos_known: bool,
    yaw_known: bool,
    /// The last odometry input, held until the next.
    v: f64,
    w: f64,
    gyro: bool,
    slip: bool,
    /// The variance the wandering GPS error has in the long run, m² per axis: at least
    /// `gps_bias`², more after the receiver reported a poor accuracy (the worst since the
    /// accuracy last got four times better).
    bias_var: f64,
}

/// What the last GPS fix did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FixVerdict {
    /// Used.
    Used,
    /// Too far from the estimate for its accuracy: not used.
    Rejected,
    /// The estimate was moved to this fix and the ones before it.
    Reacquired,
    /// Older than the history kept: not used.
    TooOld,
}

/// The filter. Times are seconds on the caller's clock.
#[derive(Clone, Debug)]
pub struct Estimator {
    pub params: EstimatorParams,
    s: State,
    /// Events of the last `HISTORY` seconds, with the state after each, in time order.
    history: Vec<(f64, Ev, State)>,
    /// Innovations of the fixes rejected in a row (time, east, north, variance).
    rejected: Vec<(f64, f64, f64, f64)>,
    /// Fixes used in a row, and the worst accuracy among them (68 %, m).
    used_in_a_row: u32,
    reacquired: u32,
    course_rejected: u32,
}

fn zero() -> M {
    [[0.0; N]; N]
}

fn eye() -> M {
    let mut m = zero();
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// F P Fᵀ.
fn fpft(f: &M, p: &M) -> M {
    let mut fp = zero();
    for i in 0..N {
        for j in 0..N {
            fp[i][j] = (0..N).map(|k| f[i][k] * p[k][j]).sum();
        }
    }
    let mut r = zero();
    for i in 0..N {
        for j in 0..N {
            r[i][j] = (0..N).map(|k| fp[i][k] * f[j][k]).sum();
        }
    }
    r
}

impl State {
    fn new() -> State {
        let mut p = zero();
        p[X][X] = 1e6;
        p[Y][Y] = 1e6;
        p[YAW][YAW] = 10.0;
        p[BG][BG] = 0.006f64.powi(2);
        p[SCALE][SCALE] = 0.05f64.powi(2);
        let mut x = [0.0; N];
        x[SCALE] = 1.0;
        State { t: f64::NAN, x, p, pos_known: false, yaw_known: false, v: 0.0, w: 0.0, gyro: false, slip: false, bias_var: 0.0 }
    }
}

impl Estimator {
    pub fn new(params: EstimatorParams) -> Estimator {
        let mut e = Estimator { params, s: State::new(), history: Vec::new(), rejected: Vec::new(), used_in_a_row: 0, reacquired: 0, course_rejected: 0 };
        e.set_bias_prior();
        e
    }

    fn set_bias_prior(&mut self) {
        let b = self.params.gps_bias.powi(2);
        self.s.p[BX][BX] = b;
        self.s.p[BY][BY] = b;
    }

    /// Forget everything (a new start of the app's clock, or a test).
    pub fn reset(&mut self) {
        *self = Estimator::new(self.params);
    }

    /// Forget the heading only (the car was carried or turned by hand).
    pub fn forget_heading(&mut self) {
        self.s.yaw_known = false;
        for i in 0..N {
            self.s.p[YAW][i] = 0.0;
            self.s.p[i][YAW] = 0.0;
        }
        self.s.p[YAW][YAW] = 10.0;
        self.history.clear();
    }

    // ---------------------------------------------------------------------------------
    // Inputs.

    /// Odometry at `t`: the VESC's speed (m/s) and the yaw rate (rad/s), from the
    /// gyroscope (`gyro`) or else from the steering angle. `slip`: the wheels are known to
    /// slip now (their speed is not the car's).
    pub fn odometry(&mut self, t: f64, v: f64, w: f64, gyro: bool, slip: bool) {
        if !(v.is_finite() && w.is_finite() && t.is_finite()) {
            return;
        }
        self.push(t, Ev::Odom { v, w, gyro, slip });
    }

    /// A GPS position (local metres) measured at `t`, with the receiver's accuracy (68 %,
    /// m; NaN: unknown, taken as 10 m).
    pub fn gps_position(&mut self, t: f64, z: (f64, f64), accuracy: f64) -> FixVerdict {
        if !(z.0.is_finite() && z.1.is_finite() && t.is_finite()) {
            return FixVerdict::Rejected;
        }
        if self.too_old(t) {
            return FixVerdict::TooOld;
        }
        // Bounded: an absurd accuracy (1e300 m) squared is infinite, and an infinite variance
        // made the reacquisition's covariance infinite and then NaN.
        let acc = if accuracy.is_finite() && accuracy > 0.0 { accuracy.min(1e4) } else { 10.0 };
        let sigma = acc / ACCURACY_PER_SIGMA;
        // Half of what the receiver reports is the fix's own noise; the rest wanders
        // slowly and is the filter's bias states.
        let var = (0.5 * sigma * sigma).max(0.3 * 0.3);
        let mut probe = self.state_at(t);
        if !probe.pos_known {
            self.push(t, Ev::Position { z, var, use_it: true });
            self.used_in_a_row = 1;
            return FixVerdict::Used;
        }
        let (nu, s) = position_innovation(&probe.x, &probe.p, z, var);
        let d2 = mahalanobis2(nu, s);
        if d2 <= GATE_2 {
            self.rejected.clear();
            self.used_in_a_row += 1;
            self.push(t, Ev::Position { z, var, use_it: true });
            return FixVerdict::Used;
        }
        self.used_in_a_row = 0;
        self.rejected.push((t, nu.0, nu.1, var));
        let window = self.params.reacquire_time.max(0.5);
        // The rejected run is long enough: those of the last `window` seconds decide, and
        // at least the last three. (Only those of the window: with a window shorter than
        // three fixes' spacing, reacquire_time 1 s at 1 Hz, there were never three of them
        // and an estimate that was off stayed off for good.)
        let three = self.rejected.len().saturating_sub(3);
        let old = self.rejected.iter().position(|r| r.0 >= t - 2.0 * window).unwrap_or(self.rejected.len()).min(three);
        self.rejected.drain(..old);
        let long = t - self.rejected[0].0 >= window;
        let from = self.rejected.iter().position(|r| r.0 >= t - window).unwrap_or(0).min(self.rejected.len().saturating_sub(3));
        let n = self.rejected.len() - from;
        if long && n >= 3 {
            let last = &self.rejected[from..];
            let (mx, my) = (last.iter().map(|r| r.1).sum::<f64>() / n as f64, last.iter().map(|r| r.2).sum::<f64>() / n as f64);
            let var_mean = last.iter().map(|r| r.3).sum::<f64>() / n as f64;
            // They agree with each other: each within 3 sigma (and 3 m) of their mean.
            let spread = last.iter().map(|r| (r.1 - mx).hypot(r.2 - my)).fold(0.0, f64::max);
            if spread <= 3.0 * var_mean.sqrt() + 3.0 {
                self.history.clear();
                self.s = self.state_at_now();
                let s = &mut self.s;
                // The fixes are at position plus wandering error plus the innovation.
                s.x[X] += mx + s.x[BX];
                s.x[Y] += my + s.x[BY];
                s.x[BX] = 0.0;
                s.x[BY] = 0.0;
                for i in [X, Y, BX, BY] {
                    for j in 0..N {
                        s.p[i][j] = 0.0;
                        s.p[j][i] = 0.0;
                    }
                }
                let b = self.params.gps_bias.powi(2);
                s.p[X][X] = b + var_mean;
                s.p[Y][Y] = b + var_mean;
                s.p[BX][BX] = b;
                s.p[BY][BY] = b;
                s.p[X][BX] = -b;
                s.p[BX][X] = -b;
                s.p[Y][BY] = -b;
                s.p[BY][Y] = -b;
                self.rejected.clear();
                self.reacquired += 1;
                self.used_in_a_row = 1;
                probe = self.s;
                let _ = probe;
                return FixVerdict::Reacquired;
            }
        }
        FixVerdict::Rejected
    }

    /// A GPS velocity measured at `t`: east and north (m/s) with the speed's and the
    /// course's accuracy (68 %, m/s and rad; NaN: unknown). The course is used while the
    /// car drives faster than `course_min_speed` by the odometry (forwards or backwards),
    /// the speed for the odometry's scale above 0.5 m/s.
    pub fn gps_velocity(&mut self, t: f64, east: f64, north: f64, speed_accuracy: f64, course_accuracy: f64) {
        if !(east.is_finite() && north.is_finite()) || self.too_old(t) {
            return;
        }
        let speed = east.hypot(north);
        let sacc = if speed_accuracy.is_finite() && speed_accuracy > 0.0 { speed_accuracy } else { 0.3 };
        let st = self.state_at(t);
        let v_odo = st.v;
        let min = self.params.course_min_speed.max(2.5 * sacc);
        if speed >= min && v_odo.abs() >= self.params.course_min_speed && !st.slip {
            let course = if v_odo < 0.0 { wrap_pi(north.atan2(east) + std::f64::consts::PI) } else { north.atan2(east) };
            let cacc = if course_accuracy.is_finite() && course_accuracy > 0.0 { course_accuracy } else { (sacc / speed).atan() };
            let var = cacc.max(2f64.to_radians()).powi(2);
            if !st.yaw_known {
                self.push(t, Ev::Heading { z: course, var });
            } else {
                let nu = wrap_pi(course - st.x[YAW]);
                if nu * nu / (st.p[YAW][YAW] + var) <= GATE_1 {
                    self.course_rejected = 0;
                    self.push(t, Ev::Course { z: course, var });
                } else {
                    // Courses in a row that disagree: the heading is what is wrong.
                    self.course_rejected += 1;
                    if self.course_rejected >= 3 {
                        self.course_rejected = 0;
                        self.push(t, Ev::ResetHeading { z: course, var });
                    }
                }
            }
        }
        if speed > 0.5 && v_odo.abs() > 0.5 && !st.slip {
            let var = sacc * sacc + 0.05 * 0.05;
            let pred = st.x[SCALE] * v_odo.abs();
            if (speed - pred).powi(2) / (v_odo * v_odo * st.p[SCALE][SCALE] + var) <= GATE_1 {
                self.push(t, Ev::Speed { z: speed, var });
            }
        }
    }

    /// A heading from the compass at `t` (rad, counter-clockwise from east, true north)
    /// with its variance. Starts the heading when there is none yet and it is good to 15°.
    /// Returns whether it was used.
    ///
    /// Only while the heading is less certain than the reading: the compass's errors (hard
    /// iron left over, the car's own iron, the phone's yaw in its mount, the declination)
    /// are the same from one reading to the next, so five readings a second must not be
    /// averaged to a heading better than one of them. Standing or slow the heading stays
    /// about as good as the compass; driving, the GPS course and the gyroscope make it
    /// better and the compass is no longer used, until the course goes (slow again).
    pub fn compass(&mut self, t: f64, yaw: f64, var: f64) -> bool {
        if !(yaw.is_finite() && var.is_finite() && var > 0.0) || self.too_old(t) {
            return false;
        }
        let st = self.state_at(t);
        if !st.yaw_known {
            if var <= 15f64.to_radians().powi(2) {
                self.push(t, Ev::Heading { z: yaw, var });
                return true;
            }
            return false;
        }
        if st.p[YAW][YAW] < var {
            return false;
        }
        let nu = wrap_pi(yaw - st.x[YAW]);
        if nu * nu / (st.p[YAW][YAW] + var) > GATE_1 {
            return false;
        }
        self.push(t, Ev::Course { z: yaw, var });
        true
    }

    /// Standing still at `t`: the gyroscope's mean yaw rate (rad/s) over the time it stood
    /// is its bias, with the given variance.
    pub fn standing(&mut self, t: f64, mean_rate: f64, var: f64) {
        if mean_rate.is_finite() && var.is_finite() && var > 0.0 && !self.too_old(t) {
            self.push(t, Ev::ZeroRate { z: mean_rate, var });
        }
    }

    // ---------------------------------------------------------------------------------
    // Outputs (at the time of the latest input).

    pub fn position(&self) -> Option<(f64, f64)> {
        self.s.pos_known.then_some((self.s.x[X], self.s.x[Y]))
    }

    pub fn yaw(&self) -> Option<f64> {
        self.s.yaw_known.then_some(self.s.x[YAW])
    }

    /// The position's uncertainty as a 68 % radius (m), like a receiver's accuracy:
    /// infinite before the first fix.
    pub fn position_error(&self) -> f64 {
        if !self.s.pos_known {
            return f64::INFINITY;
        }
        ACCURACY_PER_SIGMA * ((self.s.p[X][X] + self.s.p[Y][Y]) / 2.0).max(0.0).sqrt()
    }

    /// The heading's standard deviation, rad (infinite while unknown).
    pub fn yaw_sigma(&self) -> f64 {
        if self.s.yaw_known {
            self.s.p[YAW][YAW].max(0.0).sqrt()
        } else {
            f64::INFINITY
        }
    }

    pub fn gyro_bias(&self) -> f64 {
        self.s.x[BG]
    }

    pub fn odometry_scale(&self) -> f64 {
        self.s.x[SCALE]
    }

    /// GPS fixes used in a row (0 after one was rejected).
    pub fn fixes_in_a_row(&self) -> u32 {
        self.used_in_a_row
    }

    /// How often the estimate was moved to the GPS since the start.
    pub fn reacquisitions(&self) -> u32 {
        self.reacquired
    }

    // ---------------------------------------------------------------------------------

    fn too_old(&self, t: f64) -> bool {
        self.s.t.is_finite() && t < self.s.t - HISTORY
    }

    /// The state at time `t` (going back in the history if need be), for gating.
    fn state_at(&self, t: f64) -> State {
        let mut st = match self.history.iter().rposition(|h| h.0 <= t) {
            Some(i) => self.history[i].2,
            None if !self.s.t.is_finite() || t >= self.s.t => self.s,
            None => self.history.first().map_or(self.s, |h| h.2),
        };
        propagate(&mut st, t, &self.params);
        st
    }

    fn state_at_now(&self) -> State {
        self.s
    }

    /// Insert an event at its time and replay what came after it.
    fn push(&mut self, t: f64, ev: Ev) {
        let at = self.history.iter().rposition(|h| h.0 <= t).map_or(0, |i| i + 1);
        let mut st = if at == 0 {
            // Before everything kept: the oldest state we have (or the current one).
            if self.history.is_empty() {
                self.s
            } else {
                self.history[0].2
            }
        } else {
            self.history[at - 1].2
        };
        // An event before the oldest kept state is applied at that state's time.
        let t = if st.t.is_finite() { t.max(st.t.min(t)) } else { t };
        self.history.insert(at, (t, ev, st));
        for k in at..self.history.len() {
            let (tk, evk, _) = self.history[k];
            apply(&mut st, tk, evk, &self.params);
            self.history[k].2 = st;
        }
        self.s = st;
        let newest = self.history.last().map_or(t, |h| h.0);
        let keep_from = newest - HISTORY;
        let drop = self.history.iter().take_while(|h| h.0 < keep_from).count();
        // Keep one before the window as the state to replay from.
        if drop > 1 {
            self.history.drain(..drop - 1);
        }
    }
}

fn position_innovation(x: &V, p: &M, z: (f64, f64), var: f64) -> ((f64, f64), [[f64; 2]; 2]) {
    let nu = (z.0 - x[X] - x[BX], z.1 - x[Y] - x[BY]);
    // H = [e_x + e_bx; e_y + e_by]
    let s00 = p[X][X] + 2.0 * p[X][BX] + p[BX][BX] + var;
    let s11 = p[Y][Y] + 2.0 * p[Y][BY] + p[BY][BY] + var;
    let s01 = p[X][Y] + p[X][BY] + p[BX][Y] + p[BX][BY];
    (nu, [[s00, s01], [s01, s11]])
}

fn mahalanobis2(nu: (f64, f64), s: [[f64; 2]; 2]) -> f64 {
    let det = s[0][0] * s[1][1] - s[0][1] * s[1][0];
    if !(det > 0.0) {
        return f64::INFINITY;
    }
    (nu.0 * nu.0 * s[1][1] - 2.0 * nu.0 * nu.1 * s[0][1] + nu.1 * nu.1 * s[0][0]) / det
}

/// Carry the state to `t` with the odometry input it holds.
fn propagate(st: &mut State, t: f64, prm: &EstimatorParams) {
    if !st.t.is_finite() {
        st.t = t;
        return;
    }
    let dt = t - st.t;
    if !(dt > 0.0) {
        return;
    }
    st.t = t;
    let dt = dt.min(1.0);
    let (v_odo, w) = (st.v, st.w);
    let x = &mut st.x;
    let v = x[SCALE] * v_odo;
    let (c, s) = (x[YAW].cos(), x[YAW].sin());
    let mut f = eye();
    if st.yaw_known {
        x[X] += v * c * dt;
        x[Y] += v * s * dt;
        f[X][YAW] = -v * s * dt;
        f[Y][YAW] = v * c * dt;
        f[X][SCALE] = v_odo * c * dt;
        f[Y][SCALE] = v_odo * s * dt;
    }
    let rate = if st.gyro { w - x[BG] } else { w };
    x[YAW] = wrap_pi(x[YAW] + rate * dt);
    if st.gyro {
        f[YAW][BG] = -dt;
    }
    let a = (-dt / prm.gps_bias_time.max(1.0)).exp();
    x[BX] *= a;
    x[BY] *= a;
    f[BX][BX] = a;
    f[BY][BY] = a;
    let mut p = fpft(&f, &st.p);
    // Along the way: the odometry's error (more while slipping); without a heading the
    // car may have gone anywhere it could in the time.
    let moving = if v.abs() > 0.01 { 0.02 } else { 0.0 };
    let sv = prm.odometry_noise * v.abs() + moving + if st.slip { 0.5 * v.abs() } else { 0.0 };
    // As a random walk (per root second): the error of each short stretch adds up.
    let mut q_pos = sv * sv * dt;
    if !st.yaw_known {
        q_pos += (v * dt).powi(2);
    }
    p[X][X] += q_pos;
    p[Y][Y] += q_pos;
    // The steering angle's yaw rate is off by the trim (a few degrees of wheel angle
    // turn the car by 0.1 rad/s at speed): much less trusted than a gyroscope.
    p[YAW][YAW] += if st.gyro { prm.gyro_noise.powi(2) * dt } else { (0.03 + 0.1 * v.abs()).powi(2) * dt };
    if st.yaw_known && p[YAW][YAW] > HEADING_LOST * HEADING_LOST {
        // The heading is no longer known at all: a σ of more than a right angle is no
        // heading, and linearised it gives the position an uncertainty that is long across
        // the heading and thin along it, which rejected the true fixes after an hour by
        // controller in a garage (6 km "error", the fixes 4 km along the thin side), and
        // showed "heading ±354°". From here on it is not known, and the position may be
        // anywhere around (the largest of its uncertainties, every way).
        st.yaw_known = false;
        p[YAW] = [0.0; N];
        for row in p.iter_mut() {
            row[YAW] = 0.0;
        }
        p[YAW][YAW] = 10.0;
        let (a, b, c) = (p[X][X], p[Y][Y], p[X][Y]);
        let largest = 0.5 * (a + b) + (0.25 * (a - b).powi(2) + c * c).sqrt();
        // Adding λI - P_pos (positive semi-definite) keeps P positive.
        p[X][X] = largest;
        p[Y][Y] = largest;
        p[X][Y] = 0.0;
        p[Y][X] = 0.0;
    }
    p[BG][BG] += 1e-5f64.powi(2) * dt;
    p[SCALE][SCALE] += 1e-3f64.powi(2) * dt;
    let qb = st.bias_var.max(prm.gps_bias.powi(2)) * (1.0 - a * a);
    p[BX][BX] += qb;
    p[BY][BY] += qb;
    st.p = p;
}

fn apply(st: &mut State, t: f64, ev: Ev, prm: &EstimatorParams) {
    if let Ev::Odom { v, w, gyro, slip } = ev {
        // The motion since the state's time is the one this sample reports.
        st.v = v;
        st.w = w;
        st.gyro = gyro;
        st.slip = slip;
        propagate(st, t, prm);
        return;
    }
    propagate(st, t, prm);
    match ev {
        Ev::Odom { .. } => {}
        Ev::Position { z, var, use_it } => {
            if !use_it {
                return;
            }
            if !st.pos_known {
                let b = prm.gps_bias.powi(2);
                st.x[X] = z.0;
                st.x[Y] = z.1;
                st.x[BX] = 0.0;
                st.x[BY] = 0.0;
                for i in [X, Y, BX, BY] {
                    for j in 0..N {
                        st.p[i][j] = 0.0;
                        st.p[j][i] = 0.0;
                    }
                }
                st.p[X][X] = b + var;
                st.p[Y][Y] = b + var;
                st.p[BX][BX] = b;
                st.p[BY][BY] = b;
                st.p[X][BX] = -b;
                st.p[BX][X] = -b;
                st.p[Y][BY] = -b;
                st.p[BY][Y] = -b;
                st.pos_known = true;
                return;
            }
            // The receiver's accuracy says how large its wandering error is now. Worse than
            // before (under trees): larger from now on. Four times better (in the open
            // again): the error measured under the trees is gone, it is not carried over
            // (it would put every good fix tens of metres from position plus error).
            let b = var.max(prm.gps_bias.powi(2));
            let before = st.bias_var.max(prm.gps_bias.powi(2));
            if b > before {
                st.p[BX][BX] += b - before;
                st.p[BY][BY] += b - before;
                st.bias_var = b;
            } else if b < before / 4.0 {
                for i in [BX, BY] {
                    st.x[i] = 0.0;
                    for j in 0..N {
                        st.p[i][j] = 0.0;
                        st.p[j][i] = 0.0;
                    }
                    st.p[i][i] = b;
                }
                st.bias_var = b;
            }
            let mut h0 = [0.0; N];
            h0[X] = 1.0;
            h0[BX] = 1.0;
            update(st, &h0, z.0 - st.x[X] - st.x[BX], var);
            let mut h1 = [0.0; N];
            h1[Y] = 1.0;
            h1[BY] = 1.0;
            update(st, &h1, z.1 - st.x[Y] - st.x[BY], var);
        }
        Ev::ResetHeading { z, var } => {
            st.x[YAW] = wrap_pi(z);
            for j in 0..N {
                st.p[YAW][j] = 0.0;
                st.p[j][YAW] = 0.0;
            }
            st.p[YAW][YAW] = var;
            st.yaw_known = true;
        }
        Ev::Heading { z, var } if !st.yaw_known => {
            st.x[YAW] = wrap_pi(z);
            for j in 0..N {
                st.p[YAW][j] = 0.0;
                st.p[j][YAW] = 0.0;
            }
            st.p[YAW][YAW] = var;
            st.yaw_known = true;
        }
        Ev::Heading { z, var } | Ev::Course { z, var } => {
            let mut h = [0.0; N];
            h[YAW] = 1.0;
            update(st, &h, wrap_pi(z - st.x[YAW]), var);
            st.x[YAW] = wrap_pi(st.x[YAW]);
        }
        Ev::Speed { z, var } => {
            let mut h = [0.0; N];
            h[SCALE] = st.v.abs();
            update(st, &h, z - st.x[SCALE] * st.v.abs(), var);
            st.x[SCALE] = st.x[SCALE].clamp(0.5, 2.0);
        }
        Ev::ZeroRate { z, var } => {
            let mut h = [0.0; N];
            h[BG] = 1.0;
            update(st, &h, z - st.x[BG], var);
        }
    }
}

/// One scalar Kalman update with row `h`, innovation `nu` and variance `r` (Joseph form,
/// which keeps P symmetric and positive).
fn update(st: &mut State, h: &V, nu: f64, r: f64) {
    let p = &st.p;
    let ph: V = std::array::from_fn(|i| (0..N).map(|k| p[i][k] * h[k]).sum());
    let s: f64 = (0..N).map(|k| h[k] * ph[k]).sum::<f64>() + r;
    // An infinite variance (a measurement worth nothing) is no update either: its gain is
    // 0, and 0 times infinity put NaN into P, and from there everywhere.
    if !(s > 0.0 && s.is_finite()) || !nu.is_finite() {
        return;
    }
    let k: V = std::array::from_fn(|i| ph[i] / s);
    for (x, k) in st.x.iter_mut().zip(&k) {
        *x += k * nu;
    }
    // P = (I - K H) P (I - K H)ᵀ + K r Kᵀ
    let mut a = eye();
    for i in 0..N {
        for j in 0..N {
            a[i][j] -= k[i] * h[j];
        }
    }
    let mut np = fpft(&a, &st.p);
    for (row, ki) in np.iter_mut().zip(&k) {
        for (v, kj) in row.iter_mut().zip(&k) {
            *v += ki * r * kj;
        }
    }
    // Symmetric to the last bit.
    st.p = std::array::from_fn(|i| std::array::from_fn(|j| 0.5 * (np[i][j] + np[j][i])));
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    /// A small deterministic generator for the tests' noise.
    struct Lcg(u64);
    impl Lcg {
        fn uniform(&mut self) -> f64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
        }
        fn gauss(&mut self) -> f64 {
            let (u, v) = (self.uniform().max(1e-12), self.uniform());
            (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
        }
    }

    /// Drive east at 1 m/s for `secs`, odometry and gyro at 20 Hz, a fix every second
    /// from `fix(t)`, measured `lag` s before it is given to the filter.
    fn drive(e: &mut Estimator, secs: f64, lag: f64, mut fix: impl FnMut(f64) -> Option<(f64, f64)>) {
        let mut pending: Vec<(f64, f64, (f64, f64))> = Vec::new();
        for k in 1..=(secs * 20.0) as u64 {
            let t = k as f64 * 0.05;
            e.odometry(t, 1.0, 0.0, true, false);
            if k % 20 == 0 {
                // No fix: no velocity either (the receiver has lost the sky).
                if let Some(z) = fix(t) {
                    pending.push((t + lag, t, z));
                    e.gps_velocity(t, 1.0, 0.0, 0.1, f64::NAN);
                }
            }
            while pending.first().is_some_and(|p| p.0 <= t) {
                let (_, tm, z) = pending.remove(0);
                e.gps_position(tm, z, 3.0);
            }
        }
    }

    #[test]
    fn follows_noisy_fixes_and_knows_how_well() {
        let mut e = Estimator::new(EstimatorParams::default());
        assert_eq!(e.position(), None);
        assert!(e.position_error().is_infinite());
        let mut rng = Lcg(7);
        drive(&mut e, 30.0, 0.0, |t| Some((t + 1.5 * rng.gauss(), 1.5 * rng.gauss())));
        let (x, y) = e.position().unwrap();
        assert!((x - 30.0).abs() < 2.0 && y.abs() < 2.0, "{x} {y}");
        assert!(e.yaw().unwrap().abs() < 0.1);
        // Never surer than the GPS's wandering error allows.
        let err = e.position_error();
        assert!(err > 1.0 && err < 4.0, "{err}");
    }

    #[test]
    fn a_multipath_fix_is_not_used() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 20.0, 0.0, |t| Some((t, 0.0)));
        let before = e.position().unwrap();
        assert_eq!(e.gps_position(20.0, (20.0, 25.0), 3.0), FixVerdict::Rejected);
        e.odometry(20.05, 1.0, 0.0, true, false);
        let after = e.position().unwrap();
        assert!((after.1 - before.1).abs() < 0.01, "{before:?} {after:?}");
        // More such fixes, for less than reacquire_time, still change nothing.
        for k in 1..=6 {
            let t = 20.0 + k as f64;
            for j in 1..=20 {
                e.odometry(t - 1.0 + j as f64 * 0.05, 1.0, 0.0, true, false);
            }
            assert_eq!(e.gps_position(t, (t + 15.0, 25.0), 3.0), FixVerdict::Rejected);
        }
        assert_eq!(e.reacquisitions(), 0);
    }

    #[test]
    fn fixes_that_agree_with_each_other_win_in_the_end() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 20.0, 0.0, |t| Some((t, 0.0)));
        // The car was carried 15 m north: every fix from now on says so.
        let mut verdicts = Vec::new();
        for k in 1..=10 {
            let t = 20.0 + k as f64;
            for j in 1..=20 {
                e.odometry(t - 1.0 + j as f64 * 0.05, 1.0, 0.0, true, false);
            }
            verdicts.push(e.gps_position(t, (t, 15.0), 3.0));
        }
        // 8 s (reacquire_time) from the first: the ninth.
        assert_eq!(verdicts[..8], [FixVerdict::Rejected; 8]);
        assert_eq!(verdicts[8], FixVerdict::Reacquired);
        assert_eq!(verdicts[9], FixVerdict::Used);
        let (_, y) = e.position().unwrap();
        assert!((y - 15.0).abs() < 1.5, "{y}");
    }

    #[test]
    fn late_fixes_are_put_where_the_car_was() {
        // Fixes exactly on the true track, 0.8 s late. Applied at their own time the
        // estimate stays on the car; applied on arrival it would lag 0.8 m behind.
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 30.0, 0.8, |t| Some((t, 0.0)));
        let (x, _) = e.position().unwrap();
        assert!((x - 30.0).abs() < 0.3, "{x}");
    }

    #[test]
    fn heading_from_the_course_and_the_bias_from_standing() {
        let mut e = Estimator::new(EstimatorParams::default());
        // No course below the minimum speed: no heading.
        e.odometry(0.05, 0.2, 0.0, true, false);
        e.gps_velocity(0.05, 0.0, 0.2, 0.1, f64::NAN);
        assert_eq!(e.yaw(), None);
        // Driving north: the first course gives the heading.
        e.odometry(0.1, 1.0, 0.0, true, false);
        e.gps_velocity(0.1, 0.0, 1.0, 0.1, 0.05);
        assert!((e.yaw().unwrap() - FRAC_PI_2).abs() < 1e-9);
        // Standing with a gyro that reads 0.01 rad/s: that is its bias.
        let mut t = 0.1;
        for _ in 0..200 {
            t += 0.05;
            e.odometry(t, 0.0, 0.01, true, false);
        }
        e.standing(t, 0.01, 0.001f64.powi(2));
        assert!((e.gyro_bias() - 0.01).abs() < 0.002, "{}", e.gyro_bias());
        // ...and the heading no longer turns with it.
        let y0 = e.yaw().unwrap();
        for _ in 0..200 {
            t += 0.05;
            e.odometry(t, 0.0, 0.01, true, false);
        }
        assert!((e.yaw().unwrap() - y0).abs() < 0.02);
    }

    #[test]
    fn the_compass_starts_the_heading_and_the_course_corrects_it() {
        let mut e = Estimator::new(EstimatorParams::default());
        assert!(!e.compass(0.0, 0.3, 30f64.to_radians().powi(2)), "too poor to start with");
        assert!(e.compass(0.0, 0.3, 5f64.to_radians().powi(2)));
        assert!((e.yaw().unwrap() - 0.3).abs() < 1e-9);
        // A course 0.1 rad off pulls it most of the way.
        e.odometry(0.05, 1.0, 0.0, true, false);
        e.gps_velocity(0.05, 0.4f64.cos(), 0.4f64.sin(), 0.05, 1f64.to_radians());
        assert!((e.yaw().unwrap() - 0.4).abs() < 0.02, "{}", e.yaw().unwrap());
        // A compass reading 90° off is not used.
        assert!(!e.compass(0.1, 0.4 + FRAC_PI_2, 5f64.to_radians().powi(2)));
    }

    #[test]
    fn the_uncertainty_grows_without_fixes() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 20.0, 0.0, |t| Some((t, 0.0)));
        let good = e.position_error();
        drive(&mut e, 60.0, 0.0, |_| None);
        let later = e.position_error();
        assert!(later > good + 0.5, "{good} {later}");
    }

    #[test]
    fn the_gps_speed_finds_the_odometry_scale() {
        let mut e = Estimator::new(EstimatorParams::default());
        // The VESC says 1.0 m/s, the car does 1.1.
        for k in 1..=1200 {
            let t = k as f64 * 0.05;
            e.odometry(t, 1.0, 0.0, true, false);
            if k % 20 == 0 {
                e.gps_velocity(t, 1.1, 0.0, 0.1, f64::NAN);
                e.gps_position(t, (1.1 * t, 0.0), 3.0);
            }
        }
        assert!((e.odometry_scale() - 1.1).abs() < 0.02, "{}", e.odometry_scale());
    }

    // ---------------------------------------------------------------------------------
    // Edges (TEST-NAV's matrix).

    fn finite(e: &Estimator) -> bool {
        e.s.x.iter().all(|v| v.is_finite()) && e.s.p.iter().flatten().all(|v| v.is_finite()) && e.history.iter().all(|h| h.2.x.iter().all(|v| v.is_finite()))
    }

    /// Not-a-number and infinite inputs, everywhere: nothing of them reaches the state.
    #[test]
    fn numbers_that_are_not_numbers_never_reach_the_state() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 10.0, 0.0, |t| Some((t, 0.0)));
        let before = e.position().unwrap();
        let (n, i) = (f64::NAN, f64::INFINITY);
        e.odometry(n, 1.0, 0.0, true, false);
        e.odometry(10.05, n, 0.0, true, false);
        e.odometry(10.05, 1.0, i, true, false);
        e.odometry(10.05, -i, 0.0, true, false);
        assert_eq!(e.gps_position(n, (10.0, 0.0), 3.0), FixVerdict::Rejected);
        assert_eq!(e.gps_position(10.0, (n, 0.0), 3.0), FixVerdict::Rejected);
        assert_eq!(e.gps_position(10.0, (10.0, i), 3.0), FixVerdict::Rejected);
        // An accuracy that is not a number, none, below zero or absurd: the fix still
        // counts, as a poor one.
        for acc in [n, i, -3.0, 0.0, 1e300, f64::MAX, f64::MIN_POSITIVE] {
            let v = e.gps_position(10.0, (10.0, 0.0), acc);
            assert_ne!(v, FixVerdict::TooOld, "{acc}");
        }
        e.gps_velocity(10.0, n, 0.0, 0.1, 0.1);
        e.gps_velocity(10.0, 1.0, i, 0.1, 0.1);
        e.gps_velocity(10.0, 1.0, 0.0, n, n);
        e.gps_velocity(10.0, 1.0, 0.0, i, i);
        e.gps_velocity(10.0, 1.0, 0.0, -1.0, 0.0);
        e.gps_velocity(n, 1.0, 0.0, 0.1, 0.1);
        for (yaw, var) in [(n, 0.01), (0.0, n), (0.0, i), (i, 0.01), (0.0, 0.0), (0.0, -1.0)] {
            assert!(!e.compass(10.0, yaw, var), "{yaw} {var}");
        }
        e.compass(n, 0.0, 0.01);
        for (mean, var) in [(n, 1e-6), (i, 1e-6), (0.0, n), (0.0, i), (0.0, 0.0), (0.0, -1.0)] {
            e.standing(10.0, mean, var);
        }
        e.standing(n, 0.0, 1e-6);
        assert!(finite(&e), "{:?}", e.s);
        e.odometry(10.1, 1.0, 0.0, true, false);
        let after = e.position().unwrap();
        assert!((after.0 - before.0).abs() < 1.0 && (after.1 - before.1).abs() < 1.0, "{before:?} {after:?}");
        assert!(e.position_error().is_finite() && e.yaw_sigma().is_finite() && e.gyro_bias().is_finite() && e.odometry_scale().is_finite());
        // And it goes on working.
        let mut t = 10.1;
        for k in 1..=200 {
            t = 10.1 + k as f64 * 0.05;
            e.odometry(t, 1.0, 0.0, true, false);
            if k % 20 == 0 {
                e.gps_velocity(t, 1.0, 0.0, 0.1, f64::NAN);
                e.gps_position(t, (t, 0.0), 3.0);
            }
        }
        let (x, y) = e.position().unwrap();
        assert!((x - t).abs() < 1.5 && y.abs() < 1.5, "{x} {y} at {t}");
    }

    /// Fixes that arrive out of order (a slow fix overtaken by a newer one) are each put
    /// where the car was when they were measured.
    #[test]
    fn fixes_out_of_order() {
        let mut e = Estimator::new(EstimatorParams::default());
        let mut held = None;
        for k in 1..=600 {
            let t = k as f64 * 0.05;
            e.odometry(t, 1.0, 0.0, true, false);
            if k % 20 == 0 {
                e.gps_velocity(t, 1.0, 0.0, 0.1, f64::NAN);
                // Every other fix is held back and given after the next one.
                if (k / 20) % 2 == 1 {
                    held = Some(t);
                } else {
                    assert_eq!(e.gps_position(t, (t, 0.0), 3.0), FixVerdict::Used);
                    if let Some(tm) = held.take() {
                        assert_eq!(e.gps_position(tm, (tm, 0.0), 3.0), FixVerdict::Used, "{tm}");
                    }
                }
            }
        }
        let (x, y) = e.position().unwrap();
        assert!((x - 30.0).abs() < 0.3 && y.abs() < 0.3, "{x} {y}");
    }

    /// The history kept for late measurements: 3 s. Later than that is not used.
    #[test]
    fn late_fixes_at_the_edge_of_the_history() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 20.0, 0.0, |t| Some((t, 0.0)));
        assert_eq!(e.gps_position(20.0 - HISTORY, (20.0 - HISTORY, 0.0), 3.0), FixVerdict::Used);
        assert_eq!(e.gps_position(20.0 - HISTORY - 0.01, (17.0, 0.0), 3.0), FixVerdict::TooOld);
        assert_eq!(e.gps_position(-1e9, (17.0, 0.0), 3.0), FixVerdict::TooOld);
        // A late velocity or compass reading is dropped the same way, without effect.
        let before = e.s;
        e.gps_velocity(10.0, 0.0, 1.0, 0.1, 0.05);
        assert!(!e.compass(10.0, 1.5, 0.01));
        e.standing(10.0, 0.2, 1e-8);
        assert_eq!(e.s, before);
        // A fix measured exactly when the last odometry came.
        assert_eq!(e.gps_position(20.0, (20.0, 0.0), 3.0), FixVerdict::Used);
    }

    /// A fix stamped later than anything else (a clock that jumped): applied then, and
    /// the next fixes, which are older than it, are still used if within the history.
    #[test]
    fn a_fix_from_the_future() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 10.0, 0.0, |t| Some((t, 0.0)));
        assert_eq!(e.gps_position(11.0, (11.0, 0.0), 3.0), FixVerdict::Used);
        // The odometry of 10.05 .. 11 comes after it, inserted before it in time.
        for k in 1..=40 {
            let t = 10.0 + k as f64 * 0.05;
            e.odometry(t, 1.0, 0.0, true, false);
        }
        assert!(finite(&e));
        let (x, _) = e.position().unwrap();
        assert!((x - 12.0).abs() < 0.5, "{x}");
    }

    /// Multipath that jumps about (left, right, left) never agrees with itself: never a
    /// reacquisition, however long it lasts. The same offset for less than
    /// `reacquire_time` is not one either.
    #[test]
    fn multipath_that_jumps_about_is_never_followed() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 20.0, 0.0, |t| Some((t, 0.0)));
        let mut k = 0;
        drive_from(&mut e, 20.0, 30.0, |t| {
            k += 1;
            Some((t, if k % 2 == 0 { 25.0 } else { -25.0 }))
        });
        assert_eq!(e.reacquisitions(), 0);
        assert!(e.position().unwrap().1.abs() < 1.0, "{:?}", e.position());
        // 7 s of the same offset: still not.
        drive_from(&mut e, 50.0, 7.0, |t| Some((t, 20.0)));
        assert_eq!(e.reacquisitions(), 0);
        // Good fixes again: used at once.
        drive_from(&mut e, 57.0, 2.0, |t| Some((t, 0.0)));
        assert_eq!(e.fixes_in_a_row(), 2);
        // reacquire_time 0 still needs three fixes and half a second.
        let mut e = Estimator::new(EstimatorParams { reacquire_time: 0.0, ..EstimatorParams::default() });
        drive(&mut e, 20.0, 0.0, |t| Some((t, 0.0)));
        let v: Vec<FixVerdict> = (1..=3).map(|k| {
            let t = 20.0 + 0.3 * k as f64;
            e.odometry(t, 1.0, 0.0, true, false);
            e.gps_position(t, (t, 30.0), 3.0)
        }).collect();
        assert_eq!(v, [FixVerdict::Rejected, FixVerdict::Rejected, FixVerdict::Reacquired]);
        // A receiver at 1 Hz with reacquire_time 1 s: the third fix in a row.
        let mut e = Estimator::new(EstimatorParams { reacquire_time: 1.0, ..EstimatorParams::default() });
        drive(&mut e, 20.0, 0.0, |t| Some((t, 0.0)));
        let mut v = Vec::new();
        drive_from(&mut e, 20.0, 4.0, |t| {
            v.push(t);
            Some((t, 30.0))
        });
        assert_eq!(e.reacquisitions(), 1, "{v:?}");
        assert!((e.position().unwrap().1 - 30.0).abs() < 2.0, "{:?}", e.position());
    }

    /// Drive on from `t0` for `secs` (as `drive`, at a clock that goes on).
    fn drive_from(e: &mut Estimator, t0: f64, secs: f64, mut fix: impl FnMut(f64) -> Option<(f64, f64)>) {
        for k in 1..=(secs * 20.0) as u64 {
            let t = t0 + k as f64 * 0.05;
            e.odometry(t, 1.0, 0.0, true, false);
            if k % 20 == 0 {
                if let Some(z) = fix(t) {
                    e.gps_velocity(t, 1.0, 0.0, 0.1, f64::NAN);
                    e.gps_position(t, z, 3.0);
                }
            }
        }
    }

    /// Under trees (accuracy 20 m) the wandering error grows; out in the open again
    /// (accuracy four times better) it is forgotten, so good fixes are used at once.
    #[test]
    fn the_gps_error_is_forgotten_when_the_sky_opens() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 10.0, 0.0, |t| Some((t, 0.0)));
        // Under trees: fixes 12 m north, saying ±20 m.
        for k in 1..=20 {
            let t = 10.0 + k as f64;
            for j in 1..=20 {
                e.odometry(t - 1.0 + j as f64 * 0.05, 1.0, 0.0, true, false);
            }
            e.gps_position(t, (t, 12.0), 20.0);
        }
        assert!(e.position_error() > 3.0, "{}", e.position_error());
        // In the open: the first good fix is used, and the estimate is on it soon.
        let mut verdicts = Vec::new();
        for k in 1..=5 {
            let t = 30.0 + k as f64;
            for j in 1..=20 {
                e.odometry(t - 1.0 + j as f64 * 0.05, 1.0, 0.0, true, false);
            }
            verdicts.push(e.gps_position(t, (t, 0.0), 3.0));
        }
        assert!(verdicts.iter().all(|v| *v == FixVerdict::Used), "{verdicts:?}");
        assert!(e.position().unwrap().1.abs() < 2.5, "{:?}", e.position());
        assert!(e.position_error() < 4.0, "{}", e.position_error());
    }

    /// Reversing: the GPS course points backwards, the heading does not turn round.
    #[test]
    fn reversing_does_not_turn_the_heading() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 10.0, 0.0, |t| Some((t, 0.0)));
        let mut t = 10.0;
        for k in 1..=200 {
            t = 10.0 + k as f64 * 0.05;
            e.odometry(t, -1.0, 0.0, true, false);
            if k % 20 == 0 {
                e.gps_velocity(t, -1.0, 0.0, 0.1, 0.1);
                e.gps_position(t, (20.0 - t, 0.0), 3.0);
            }
        }
        assert!(e.yaw().unwrap().abs() < 0.1, "{:?}", e.yaw());
        assert!((e.position().unwrap().0 - (20.0 - t)).abs() < 1.0, "{:?}", e.position());
    }

    /// Three courses in a row that disagree with the heading: the heading is what is
    /// wrong (it was set by a disturbed compass), and it is set to the course.
    #[test]
    fn a_wrong_heading_is_reset_by_the_course() {
        let mut e = Estimator::new(EstimatorParams::default());
        assert!(e.compass(0.0, FRAC_PI_2, 3f64.to_radians().powi(2)));
        let mut t = 0.0;
        for k in 1..=100 {
            t = k as f64 * 0.05;
            e.odometry(t, 1.0, 0.0, true, false);
            if k % 20 == 0 {
                e.gps_velocity(t, 1.0, 0.0, 0.1, 0.05);
            }
        }
        assert!(e.yaw().unwrap().abs() < 0.1, "{:?} at {t}", e.yaw());
    }

    /// The odometry's scale stays within 0.5..2 whatever the GPS speed says (a GPS that
    /// says 0 while the wheels spin on a stand).
    #[test]
    fn the_scale_is_bounded() {
        let mut e = Estimator::new(EstimatorParams::default());
        for k in 1..=4000 {
            let t = k as f64 * 0.05;
            e.odometry(t, 1.0, 0.0, true, false);
            if k % 20 == 0 {
                e.gps_velocity(t, 0.6, 0.0, 0.01, f64::NAN);
            }
        }
        let s = e.odometry_scale();
        assert!((0.5..=2.0).contains(&s), "{s}");
        // Standing (no odometry speed) the GPS speed is not used for it.
        let mut e = Estimator::new(EstimatorParams::default());
        e.odometry(0.05, 0.0, 0.0, true, false);
        e.gps_velocity(0.05, 3.0, 0.0, 0.1, f64::NAN);
        assert_eq!(e.odometry_scale(), 1.0);
    }

    /// Without the gyroscope the heading follows the steering's yaw rate, with an
    /// uncertainty that grows much faster than with it.
    #[test]
    fn without_the_gyroscope_the_heading_is_less_sure() {
        let run = |gyro: bool| {
            let mut e = Estimator::new(EstimatorParams::default());
            e.compass(0.0, 0.0, 2f64.to_radians().powi(2));
            for k in 1..=200 {
                e.odometry(k as f64 * 0.05, 1.0, 0.1, gyro, false);
            }
            (e.yaw().unwrap(), e.yaw_sigma())
        };
        let (with, s_with) = run(true);
        let (without, s_without) = run(false);
        assert!((with - 1.0).abs() < 0.05 && (without - 1.0).abs() < 0.05, "{with} {without}");
        assert!(s_without > 3.0 * s_with, "{s_with} {s_without}");
    }

    /// The heading forgotten (the car was carried): unknown, the position kept, and the
    /// next course or compass reading starts it again.
    #[test]
    fn forgetting_the_heading() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 10.0, 0.0, |t| Some((t, 0.0)));
        let p = e.position().unwrap();
        e.forget_heading();
        assert_eq!(e.yaw(), None);
        assert!(e.yaw_sigma().is_infinite());
        assert_eq!(e.position(), Some(p));
        e.odometry(10.05, 1.0, 0.0, true, false);
        let q = e.position().unwrap();
        assert!((q.0 - p.0).abs() < 1e-9 && (q.1 - p.1).abs() < 1e-9, "without a heading the position does not move along one");
        assert!(e.position_error() > 0.0);
        e.gps_velocity(10.05, 0.0, -1.0, 0.1, 0.05);
        assert!((e.yaw().unwrap() + FRAC_PI_2).abs() < 1e-9);
        e.reset();
        assert_eq!((e.position(), e.yaw()), (None, None));
    }

    /// A long gap in the odometry (the VESC unplugged): the car is not carried on for more
    /// than a second of it at the last speed.
    #[test]
    fn a_gap_in_the_odometry() {
        let mut e = Estimator::new(EstimatorParams::default());
        drive(&mut e, 10.0, 0.0, |t| Some((t, 0.0)));
        let x0 = e.position().unwrap().0;
        e.odometry(40.0, 0.0, 0.0, true, false);
        let x1 = e.position().unwrap().0;
        assert!(x1 - x0 < 1.1, "{x0} -> {x1}");
        assert!(finite(&e));
    }
}
