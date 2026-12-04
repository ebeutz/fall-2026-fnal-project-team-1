//! A GNSS receiver as seen from its serial port: NMEA 0183 sentences once per epoch, as a
//! Quectel LG69T sends them on the port of its CP2105 bridge that carries NMEA only, and
//! optionally binary RTCM3 frames in between, as on the other port.
//!
//! Written from the protocol descriptions, NOT from the repo's `robocar_hw::nmea`:
//!
//! * Sentence formats (GGA, RMC, GSA, GSV, VTG, GLL, with the NMEA 4.10 system and signal
//!   id fields) and the checksum: <https://gpsd.gitlab.io/gpsd/NMEA.html> (Quectel's own
//!   protocol specification is not publicly downloadable; the sentences are standard).
//!   `$--GGA,hhmmss.ss,ddmm.mm,a,dddmm.mm,a,q,ss,h.h,a.a,M,g.g,M,age,stn*hh` with quality
//!   0 none, 1 GPS, 2 DGPS, 4 RTK fixed, 5 RTK float;
//!   `$--RMC,hhmmss.ss,A|V,ddmm.mm,a,dddmm.mm,a,knots,course,ddmmyy,,,mode,navstatus*hh`.
//!   The checksum is the XOR of the characters between `$` and `*`, as two hex digits.
//!   "Empty fields" are how a receiver without a fix reports: commas with nothing between.
//! * RTCM3 framing (preamble 0xD3, 6 reserved bits, 10-bit length, payload, CRC-24Q with
//!   polynomial 0x1864CFB): <https://raw.githubusercontent.com/tomojitakasu/RTKLIB/master/src/rtcm.c>
//!   and `rtk_crc24q` in <https://raw.githubusercontent.com/tomojitakasu/RTKLIB/master/src/rtkcmn.c>.
//!
//! The error model is the usual one for a receiver in the open: white noise per epoch plus
//! a slowly wandering bias (first-order Gauss-Markov), independent Doppler velocity noise
//! (so course over ground is meaningless at standstill), and outages.

use crate::geo::{course_deg, GeoAnchor};
use crate::geom::Vec2;
use crate::rng::Rng;
use std::collections::VecDeque;

/// XOR of the characters of a sentence body (between `$` and `*`).
pub fn checksum(body: &str) -> u8 {
    body.bytes().fold(0, |a, b| a ^ b)
}

/// A complete sentence: `$body*hh\r\n`.
pub fn sentence(body: &str) -> String {
    format!("${body}*{:02X}\r\n", checksum(body))
}

/// CRC-24Q as RTCM3 uses it (polynomial 0x1864CFB, initial value 0, not reflected).
pub fn crc24q(data: &[u8]) -> u32 {
    let mut crc: u32 = 0;
    for &b in data {
        crc ^= (b as u32) << 16;
        for _ in 0..8 {
            crc <<= 1;
            if crc & 0x100_0000 != 0 {
                crc ^= 0x186_4CFB;
            }
        }
    }
    crc & 0xFF_FFFF
}

/// An RTCM3 frame around `payload` (at most 1023 bytes).
pub fn rtcm3_frame(payload: &[u8]) -> Vec<u8> {
    let len = payload.len().min(1023);
    let mut f = vec![0xD3, (len >> 8) as u8 & 0x03, len as u8];
    f.extend_from_slice(&payload[..len]);
    let crc = crc24q(&f);
    f.extend_from_slice(&[(crc >> 16) as u8, (crc >> 8) as u8, crc as u8]);
    f
}

/// `ddmm.mmmm` (or `dddmm.mmmm`) and the hemisphere letter for an angle in degrees.
pub fn nmea_angle(deg: f64, deg_digits: usize, decimals: usize, positive: char, negative: char) -> (String, char) {
    let hemi = if deg < 0.0 { negative } else { positive };
    let a = deg.abs();
    let mut d = a.floor();
    // Round the minutes first, so that 59.99999996 becomes the next degree and not "60.0".
    let scale = 10f64.powi(decimals as i32);
    let mut m = ((a - d) * 60.0 * scale).round() / scale;
    if m >= 60.0 {
        m -= 60.0;
        d += 1.0;
    }
    (format!("{:0dw$}{:0mw$.decimals$}", d as u32, m, dw = deg_digits, mw = decimals + 3), hemi)
}

/// Calendar date `(year, month, day)` of a count of days since 1970-01-01 (the proleptic
/// Gregorian calendar; the era arithmetic is the standard civil-from-days algorithm).
pub fn civil_from_days(days: i64) -> (i64, u32, u32) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = (if mp < 10 { mp + 3 } else { mp - 9 }) as u32;
    (yoe + era * 400 + (month <= 2) as i64, month, day)
}

/// What the receiver reports for course over ground when it is not moving.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CogAtRest {
    /// Whatever the noisy velocity gives: any direction.
    Noisy,
    /// The field is left empty below the speed threshold.
    Empty,
    /// The last course measured while moving is repeated.
    Frozen,
}

#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct GnssConfig {
    /// Navigation rate, 1 to 10 Hz.
    pub rate_hz: f64,
    /// Antenna position on the car: ahead of the rear axle and to the left, m.
    pub antenna_x: f64,
    pub antenna_y: f64,
    /// White position noise per axis per epoch, m.
    pub noise_m: f64,
    /// The wandering bias: its standard deviation per axis (m) and correlation time (s).
    pub bias_m: f64,
    pub bias_tau_s: f64,
    /// Altitude errors are about this much larger than the horizontal ones.
    pub vertical_factor: f64,
    /// Doppler velocity noise per axis, m/s.
    pub speed_noise: f64,
    pub cog_at_rest: CogAtRest,
    /// Below this measured speed (m/s) the receiver counts as at rest for `cog_at_rest`.
    pub cog_min_speed: f64,
    /// GGA fix quality while there is a fix: 1 autonomous, 2 differential, 4 RTK fixed,
    /// 5 RTK float.
    pub quality: u8,
    /// Satellites used and horizontal dilution of precision reported.
    pub satellites: u8,
    pub hdop: f64,
    /// Time from an epoch to its sentences leaving the receiver, s.
    pub latency_s: f64,
    /// Decimals of the minutes in latitude and longitude.
    pub decimals: usize,
    /// Send GSA, GSV, VTG and GLL besides RMC and GGA.
    pub all_sentences: bool,
    /// Interleave binary RTCM3 frames (the CP2105's other port carries these as well).
    pub rtcm: bool,
    /// UTC at simulation time 0, seconds since 1970.
    pub start_unix: f64,
    /// After an outage the bias starts anew, this many times larger than usual.
    pub reacquire_factor: f64,
}

impl Default for GnssConfig {
    fn default() -> Self {
        GnssConfig {
            rate_hz: 10.0,
            antenna_x: 0.10,
            antenna_y: 0.0,
            noise_m: 0.15,
            bias_m: 0.6,
            bias_tau_s: 60.0,
            vertical_factor: 1.6,
            speed_noise: 0.05,
            cog_at_rest: CogAtRest::Frozen,
            cog_min_speed: 0.2,
            quality: 1,
            satellites: 18,
            hdop: 0.7,
            latency_s: 0.06,
            decimals: 6,
            all_sentences: true,
            rtcm: false,
            // 2026-12-04 18:00:00 UTC.
            start_unix: 1_796_407_200.0,
            reacquire_factor: 2.5,
        }
    }
}

/// What one epoch reported, for the ground-truth log.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Epoch {
    /// Simulation time of the epoch, s, and when its sentences left the receiver.
    pub t: f64,
    pub sent_at: f64,
    pub has_fix: bool,
    /// True antenna position (world, m) and the reported one.
    pub truth: Vec2,
    pub reported: Vec2,
    pub lat: f64,
    pub lon: f64,
    /// Reported speed (m/s) and course (degrees), if any.
    pub speed: f64,
    pub course: Option<f64>,
}

/// A satellite in view: PRN, elevation and azimuth in degrees, signal strength in dB-Hz.
type Sat = (u8, u8, u16, u8);

/// A fixed sky: (talker, NMEA system id, signal id, satellites).
const SKY: [(&str, u8, u8, &[Sat]); 3] = [
    ("GP", 1, 1, &[(5, 62, 48, 47), (13, 51, 301, 45), (15, 44, 211, 44), (18, 70, 120, 48), (23, 28, 85, 40), (24, 17, 162, 37), (29, 35, 250, 42), (10, 9, 330, 31)]),
    ("GA", 3, 7, &[(2, 55, 75, 45), (11, 40, 290, 43), (12, 66, 190, 46), (24, 22, 130, 38), (25, 31, 40, 41), (36, 12, 310, 33)]),
    ("GB", 4, 1, &[(19, 58, 140, 45), (20, 37, 60, 42), (29, 46, 255, 43), (35, 25, 310, 39), (44, 14, 200, 34), (30, 68, 20, 46)]),
];

#[derive(Debug, Clone)]
pub struct Gnss {
    pub cfg: GnssConfig,
    anchor: GeoAnchor,
    rng: Rng,
    bias: Vec2,
    bias_alt: f64,
    next_epoch: u64,
    outage: bool,
    last_course: f64,
    /// Sentences waiting for their release time.
    queue: VecDeque<(f64, Vec<u8>)>,
    last: Option<Epoch>,
    pub epochs: u64,
}

impl Gnss {
    pub fn new(cfg: GnssConfig, anchor: GeoAnchor, mut rng: Rng) -> Gnss {
        let bias = Vec2 { x: rng.normal(cfg.bias_m), y: rng.normal(cfg.bias_m) };
        let bias_alt = rng.normal(cfg.bias_m * cfg.vertical_factor);
        Gnss { cfg, anchor, rng, bias, bias_alt, next_epoch: 1, outage: false, last_course: 0.0, queue: VecDeque::new(), last: None, epochs: 0 }
    }

    /// Start or end an outage (a tunnel, a building in the way, the antenna cable).
    pub fn set_outage(&mut self, on: bool) {
        if self.outage && !on {
            // The solution starts over, at first worse than before.
            let s = self.cfg.bias_m * self.cfg.reacquire_factor;
            self.bias = Vec2 { x: self.rng.normal(s), y: self.rng.normal(s) };
        }
        self.outage = on;
    }

    pub fn in_outage(&self) -> bool {
        self.outage
    }

    /// The most recent epoch.
    pub fn last_epoch(&self) -> Option<Epoch> {
        self.last
    }

    /// Advance to simulation time `t`. `pos` and `vel` are the antenna's true position and
    /// velocity in the world. Returns the bytes that leave the receiver by `t`.
    pub fn step(&mut self, t: f64, pos: Vec2, vel: Vec2) -> Vec<u8> {
        let period = 1.0 / self.cfg.rate_hz.clamp(0.1, 50.0);
        while self.next_epoch as f64 * period <= t + 1e-9 {
            let epoch_t = self.next_epoch as f64 * period;
            self.next_epoch += 1;
            let bytes = self.epoch(epoch_t, period, pos, vel);
            self.queue.push_back((epoch_t + self.cfg.latency_s, bytes));
        }
        let mut out = Vec::new();
        while self.queue.front().is_some_and(|(due, _)| *due <= t + 1e-9) {
            out.extend(self.queue.pop_front().unwrap().1);
        }
        out
    }

    fn epoch(&mut self, t: f64, period: f64, pos: Vec2, vel: Vec2) -> Vec<u8> {
        let cfg = self.cfg.clone();
        self.epochs += 1;

        // The bias wanders whether or not anyone is looking.
        let phi = if cfg.bias_tau_s > 0.0 { (-period / cfg.bias_tau_s).exp() } else { 0.0 };
        let drive = (1.0 - phi * phi).sqrt();
        self.bias.x = phi * self.bias.x + drive * self.rng.normal(cfg.bias_m);
        self.bias.y = phi * self.bias.y + drive * self.rng.normal(cfg.bias_m);
        self.bias_alt = phi * self.bias_alt + drive * self.rng.normal(cfg.bias_m * cfg.vertical_factor);

        let unix = cfg.start_unix + t;
        // Whole milliseconds since 1970: the epochs are on a millisecond grid.
        let unix_ms = (unix * 1000.0).round() as i64;
        let (days, ms) = (unix_ms.div_euclid(86_400_000), unix_ms.rem_euclid(86_400_000));
        let time = format!("{:02}{:02}{:02}.{:03}", ms / 3_600_000, ms / 60_000 % 60, ms / 1000 % 60, ms % 1000);
        let (year, month, day) = civil_from_days(days);
        let date = format!("{day:02}{month:02}{:02}", year % 100);

        let mut s = String::new();
        if self.outage {
            s += &sentence(&format!("GNRMC,{time},V,,,,,,,{date},,,N,V"));
            s += &sentence(&format!("GNGGA,{time},,,,,0,00,99.99,,,,,,"));
            if cfg.all_sentences {
                for (_, system, _, _) in SKY {
                    s += &sentence(&format!("GNGSA,A,1,,,,,,,,,,,,,99.99,99.99,99.99,{system}"));
                }
                // A few weak satellites are still tracked.
                s += &self.gsv(2);
                s += &sentence("GNVTG,,T,,M,,N,,K,N");
                s += &sentence(&format!("GNGLL,,,,,{time},V,N"));
            }
            self.last = Some(Epoch { t, sent_at: t + cfg.latency_s, has_fix: false, truth: pos, reported: pos, lat: f64::NAN, lon: f64::NAN, speed: f64::NAN, course: None });
            let mut bytes = s.into_bytes();
            if cfg.rtcm {
                bytes.extend(self.rtcm_burst());
            }
            return bytes;
        }

        let reported = pos + self.bias + Vec2 { x: self.rng.normal(cfg.noise_m), y: self.rng.normal(cfg.noise_m) };
        let (lat, lon) = self.anchor.to_latlon(reported.x, reported.y);
        let alt = self.anchor.alt_msl + self.bias_alt + self.rng.normal(cfg.noise_m * cfg.vertical_factor);
        let v = vel + Vec2 { x: self.rng.normal(cfg.speed_noise), y: self.rng.normal(cfg.speed_noise) };
        let speed = v.norm();
        let knots = speed / 0.514_444;
        let course = if speed >= cfg.cog_min_speed {
            self.last_course = course_deg(v.x, v.y);
            Some(self.last_course)
        } else {
            match cfg.cog_at_rest {
                CogAtRest::Noisy => Some(course_deg(v.x, v.y)),
                CogAtRest::Empty => None,
                CogAtRest::Frozen => Some(self.last_course),
            }
        };
        // 359.996 must not be printed as 360.00.
        let cog = course.map(|c| format!("{:.2}", if c >= 359.995 { 0.0 } else { c })).unwrap_or_default();
        let (lat_s, ns) = nmea_angle(lat, 2, cfg.decimals, 'N', 'S');
        let (lon_s, ew) = nmea_angle(lon, 3, cfg.decimals, 'E', 'W');
        let mode = match cfg.quality {
            2 => 'D',
            4 => 'R',
            5 => 'F',
            _ => 'A',
        };
        // Age of the corrections and the reference station, only with corrections.
        let (age, station) = if matches!(cfg.quality, 2 | 4 | 5) { ("1.0", "0000") } else { ("", "") };
        let (hdop, sats) = (cfg.hdop, cfg.satellites);

        s += &sentence(&format!("GNRMC,{time},A,{lat_s},{ns},{lon_s},{ew},{knots:.3},{cog},{date},,,{mode},V"));
        s += &sentence(&format!("GNGGA,{time},{lat_s},{ns},{lon_s},{ew},{},{sats:02},{hdop:.2},{alt:.2},M,{:.1},M,{age},{station}", cfg.quality, self.anchor.geoid_sep));
        if cfg.all_sentences {
            // One GSA per constellation, the satellites used shared out among them.
            let mut left = sats as usize;
            for (_, system, _, sky) in SKY {
                let n = left.min(sky.len()).min(12);
                left -= n;
                let mut ids: Vec<String> = sky[..n].iter().map(|sat| format!("{:02}", sat.0)).collect();
                ids.resize(12, String::new());
                s += &sentence(&format!("GNGSA,A,3,{},{:.2},{hdop:.2},{:.2},{system}", ids.join(","), hdop * 1.8, hdop * 1.5));
            }
            s += &self.gsv(usize::MAX);
            s += &sentence(&format!("GNVTG,{cog},T,,M,{knots:.3},N,{:.3},K,{mode}", speed * 3.6));
            s += &sentence(&format!("GNGLL,{lat_s},{ns},{lon_s},{ew},{time},A,{mode}"));
        }
        self.last = Some(Epoch { t, sent_at: t + cfg.latency_s, has_fix: true, truth: pos, reported, lat, lon, speed, course });
        let mut bytes = s.into_bytes();
        if cfg.rtcm {
            bytes.extend(self.rtcm_burst());
        }
        bytes
    }

    /// The satellites-in-view sentences, at most `limit` satellites per constellation.
    fn gsv(&mut self, limit: usize) -> String {
        let mut s = String::new();
        for (talker, _, signal, sky) in SKY {
            let sky = &sky[..sky.len().min(limit)];
            let total = sky.len().div_ceil(4).max(1);
            for (i, group) in sky.chunks(4).enumerate() {
                let mut body = format!("{talker}GSV,{total},{},{:02}", i + 1, sky.len());
                for &(prn, el, az, snr) in group {
                    // Signal strengths flicker by a dB or so.
                    let snr = (snr as i32 + self.rng.below(3) as i32 - 1).clamp(0, 99);
                    body += &format!(",{prn:02},{el:02},{az:03},{snr:02}");
                }
                body += &format!(",{signal}");
                s += &sentence(&body);
            }
        }
        s
    }

    /// Two RTCM3 frames with message number 999 (which Quectel uses for its proprietary
    /// messages). The payload is noise that deliberately contains the characters an NMEA
    /// parser reacts to.
    fn rtcm_burst(&mut self) -> Vec<u8> {
        let mut out = Vec::new();
        for len in [37usize, 142] {
            // 12 bits of message number: 999 = 0x3E7.
            let mut payload = vec![0x3E, 0x70];
            payload.extend((2..len).map(|_| self.rng.below(256) as u8));
            payload[5] = b'$';
            payload[11] = b'\n';
            payload[17] = b'*';
            payload[23] = b'\r';
            out.extend(rtcm3_frame(&payload));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::v2;
    use robocar_hw::nmea as repo;

    fn exact() -> GnssConfig {
        GnssConfig { noise_m: 0.0, bias_m: 0.0, speed_noise: 0.0, latency_s: 0.0, ..Default::default() }
    }

    /// Run the receiver for `secs` with a fixed position and velocity; return what the
    /// repo's framer and parser make of the stream, and the framer.
    fn run(gnss: &mut Gnss, t0: f64, secs: f64, pos: Vec2, vel: Vec2) -> (Vec<repo::Sentence>, repo::Framer) {
        let mut framer = repo::Framer::default();
        let mut out = Vec::new();
        let dt = 0.002;
        for i in 1..=(secs / dt).round() as usize {
            let bytes = gnss.step(t0 + i as f64 * dt, pos, vel);
            // Deliver in pieces, as a serial port does.
            for chunk in bytes.chunks(23) {
                for line in framer.push(chunk) {
                    out.push(repo::parse(&line).unwrap_or_else(|| panic!("the repo's parser rejects {line:?}")));
                }
            }
        }
        (out, framer)
    }

    fn ggas(s: &[repo::Sentence]) -> Vec<&repo::Gga> {
        s.iter().filter_map(|s| if let repo::Sentence::Gga(g) = s { Some(g) } else { None }).collect()
    }

    fn rmcs(s: &[repo::Sentence]) -> Vec<&repo::Rmc> {
        s.iter().filter_map(|s| if let repo::Sentence::Rmc(r) = s { Some(r) } else { None }).collect()
    }

    #[test]
    fn checksums_and_crc_match_published_values() {
        // The GGA example found in every description of NMEA.
        assert_eq!(checksum("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"), 0x47);
        assert_eq!(sentence("GPGLL,4916.45,N,12311.12,W,225444,A"), "$GPGLL,4916.45,N,12311.12,W,225444,A*31\r\n");
        // CRC-24Q of "123456789" (the catalogue's check value for CRC-24/OPENPGP is with a
        // different initial value; with initial value 0, as RTCM uses it, it is 0xCDE703).
        assert_eq!(crc24q(b"123456789"), 0xCDE703);
        let f = rtcm3_frame(&[0x3E, 0x70, 1, 2, 3]);
        assert_eq!(&f[..3], &[0xD3, 0x00, 0x05]);
        assert_eq!(f.len(), 3 + 5 + 3);
        // A frame followed by its own CRC has CRC 0.
        assert_eq!(crc24q(&f), 0);
    }

    #[test]
    fn angles_are_formatted_as_degrees_and_minutes() {
        assert_eq!(nmea_angle(48.1173, 2, 3, 'N', 'S'), ("4807.038".to_string(), 'N'));
        assert_eq!(nmea_angle(-117.2354, 3, 6, 'E', 'W'), ("11714.124000".to_string(), 'W'));
        assert_eq!(nmea_angle(11.516_666_666_7, 3, 3, 'E', 'W'), ("01131.000".to_string(), 'E'));
        assert_eq!(nmea_angle(-0.5, 2, 4, 'N', 'S'), ("0030.0000".to_string(), 'S'));
        // Minutes that round up to 60 carry into the degrees.
        assert_eq!(nmea_angle(32.999_999_999, 2, 4, 'N', 'S'), ("3300.0000".to_string(), 'N'));
    }

    #[test]
    fn dates() {
        assert_eq!(civil_from_days(0), (1970, 1, 1));
        assert_eq!(civil_from_days(19_782), (2024, 2, 29));
        assert_eq!(civil_from_days(1_796_407_200 / 86_400), (2026, 12, 4));
    }

    /// Without noise, what the repo's parser reads is where the antenna is.
    #[test]
    fn the_repos_parser_reads_position_velocity_and_time() {
        let anchor = GeoAnchor::default();
        let mut gnss = Gnss::new(exact(), anchor, Rng::new(1));
        // 30 m east and 40 m north of the anchor, moving north-east at 1.2 m/s.
        let (pos, vel) = (v2(30.0, 40.0), v2(0.6 * 2f64.sqrt(), 0.6 * 2f64.sqrt()));
        let (s, framer) = run(&mut gnss, 0.0, 1.0, pos, vel);
        assert_eq!(framer.checksum_errors, 0);
        let (g, r) = (ggas(&s), rmcs(&s));
        assert_eq!((g.len(), r.len()), (10, 10), "10 Hz");
        for (i, (g, r)) in g.iter().zip(&r).enumerate() {
            let (x, y) = anchor.to_local(g.latitude.unwrap(), g.longitude.unwrap());
            assert!((x - 30.0).abs() < 0.003 && (y - 40.0).abs() < 0.003, "({x}, {y})");
            assert_eq!((g.latitude, g.longitude), (r.latitude, r.longitude));
            assert_eq!((g.quality, g.satellites, g.hdop), (1, 18, Some(0.7)));
            assert_eq!((g.altitude_msl, g.geoid_separation), (Some(110.0), Some(-34.5)));
            assert_eq!(g.talker, "GN");
            assert!(r.valid);
            assert!((r.speed_mps().unwrap() - 1.2).abs() < 0.001);
            assert_eq!(r.course_deg, Some(45.0));
            // 2026-12-04 18:00:00 UTC plus 0.1 s per epoch.
            let want = 1_796_407_200.0 + 0.1 * (i + 1) as f64;
            assert!((r.unix_time().unwrap() - want).abs() < 1e-6, "{} vs {want}", r.unix_time().unwrap());
            assert_eq!(g.time, r.time);
        }
        // The navigator's own frame agrees on where that is.
        let frame = robocar_autonomy::geo::LocalFrame::new(robocar_autonomy::geo::LatLon::new(anchor.lat, anchor.lon));
        let (nx, ny) = frame.to_local(robocar_autonomy::geo::LatLon::new(g[0].latitude.unwrap(), g[0].longitude.unwrap()));
        assert!((nx - 30.0).abs() < 0.1 && (ny - 40.0).abs() < 0.1, "({nx}, {ny})");
    }

    #[test]
    fn every_epoch_carries_the_full_set_of_sentences() {
        let mut gnss = Gnss::new(GnssConfig { rate_hz: 1.0, ..exact() }, GeoAnchor::default(), Rng::new(2));
        let mut text = String::new();
        for i in 1..=1000 {
            text += std::str::from_utf8(&gnss.step(i as f64 * 0.002, v2(0.0, 0.0), v2(0.0, 0.0))).unwrap();
        }
        let lines: Vec<&str> = text.split("\r\n").filter(|l| !l.is_empty()).collect();
        let kinds: Vec<&str> = lines.iter().map(|l| &l[1..6]).collect();
        // 2 epochs in 2 s at 1 Hz: RMC, GGA, three GSA, GSV for three constellations
        // (8, 6 and 6 satellites: 2 + 2 + 2 sentences), VTG, GLL.
        let one = ["GNRMC", "GNGGA", "GNGSA", "GNGSA", "GNGSA", "GPGSV", "GPGSV", "GAGSV", "GAGSV", "GBGSV", "GBGSV", "GNVTG", "GNGLL"];
        assert_eq!(kinds, [one, one].concat());
        for l in &lines {
            assert!(l.len() + 2 <= 82, "NMEA limits a sentence to 82 characters with its CR LF: {l}");
            assert!(repo::checked_body(l).is_some(), "{l}");
            // The number of fields each sentence type has (the type itself included).
            let fields = l.split(',').count();
            let want = match &l[3..6] {
                "RMC" => 14,
                "GGA" => 15,
                "GSA" => 19,
                "VTG" => 10,
                "GLL" => 8,
                _ => fields,
            };
            assert_eq!(fields, want, "{l}");
        }
        // Without a fix the sentences keep their shape, with the fields empty.
        gnss.set_outage(true);
        let text = String::from_utf8(gnss.step(3.0, v2(0.0, 0.0), v2(0.0, 0.0))).unwrap();
        let counts: Vec<(String, usize)> = text.lines().filter(|l| !l.contains("GSV")).map(|l| (l[3..6].to_string(), l.split(',').count())).collect();
        let want = [("RMC", 14), ("GGA", 15), ("GSA", 19), ("GSA", 19), ("GSA", 19), ("VTG", 10), ("GLL", 8)].map(|(k, n)| (k.to_string(), n));
        assert_eq!(counts, want);
        // 18 satellites used: 8 GPS, 6 Galileo, 4 BeiDou.
        assert!(lines[2].starts_with("$GNGSA,A,3,05,13,15,18,23,24,29,10,,,,,1.26,0.70,1.05,1*"), "{}", lines[2]);
        assert!(lines[4].starts_with("$GNGSA,A,3,19,20,29,35,,,,,,,,,1.26,0.70,1.05,4*"), "{}", lines[4]);
        assert!(lines[5].starts_with("$GPGSV,2,1,08,05,62,048,"), "{}", lines[5]);
        assert!(lines[11].starts_with("$GNVTG,0.00,T,,M,0.000,N,0.000,K,A*"), "{}", lines[11]);
        // Only RMC and GGA when the rest is switched off.
        let mut gnss = Gnss::new(GnssConfig { all_sentences: false, ..exact() }, GeoAnchor::default(), Rng::new(2));
        let (s, _) = run(&mut gnss, 0.0, 1.0, v2(0.0, 0.0), v2(0.0, 0.0));
        assert_eq!(s.len(), 20);
    }

    #[test]
    fn sentences_leave_after_the_latency() {
        let mut gnss = Gnss::new(GnssConfig { latency_s: 0.06, rate_hz: 5.0, ..exact() }, GeoAnchor::default(), Rng::new(3));
        let mut arrivals = Vec::new();
        for i in 1..=500 {
            let t = i as f64 * 0.002;
            if !gnss.step(t, v2(0.0, 0.0), v2(0.0, 0.0)).is_empty() {
                arrivals.push(t);
            }
        }
        assert_eq!(arrivals.len(), 4);
        for (k, t) in arrivals.iter().enumerate() {
            assert!((t - (0.2 * (k + 1) as f64 + 0.06)).abs() < 0.0021, "{t}");
        }
        // The fifth epoch has been measured and is on its way.
        let e = gnss.last_epoch().unwrap();
        assert!((e.t - 1.0).abs() < 1e-9 && (e.sent_at - 1.06).abs() < 1e-9);
    }

    #[test]
    fn errors_have_the_configured_statistics() {
        let cfg = GnssConfig { noise_m: 0.2, bias_m: 0.8, bias_tau_s: 30.0, all_sentences: false, latency_s: 0.0, ..Default::default() };
        let mut gnss = Gnss::new(cfg, GeoAnchor::default(), Rng::new(4));
        // An hour at 10 Hz, standing still at the origin.
        let mut errs = Vec::new();
        for i in 1..=36_000 {
            gnss.step(i as f64 * 0.1, v2(0.0, 0.0), v2(0.0, 0.0));
            let e = gnss.last_epoch().unwrap();
            errs.push(e.reported - e.truth);
        }
        let n = errs.len() as f64;
        let var = errs.iter().map(|e| e.x * e.x).sum::<f64>() / n;
        // White and bias variances add: 0.04 + 0.64. An hour holds 120 correlation times,
        // so the estimate is loose.
        assert!((var - 0.68).abs() < 0.3, "{var}");
        // Epoch to epoch the bias barely moves: the difference is almost only the white part.
        let d = errs.windows(2).map(|w| (w[1].x - w[0].x).powi(2)).sum::<f64>() / (n - 1.0);
        assert!((d - (2.0 * 0.04 + 2.0 * 0.64 * 0.1 / 30.0)).abs() < 0.01, "{d}");
        // 60 s apart (two correlation times) the bias has mostly been forgotten.
        let lag = 600;
        let c = errs.windows(lag + 1).map(|w| w[0].x * w[lag].x).sum::<f64>() / (n - lag as f64);
        assert!(c < 0.64 * 0.4 && c > -0.2, "{c}");
        // What the sentence says is what the log says, to the printed precision.
        let (s, _) = run(&mut gnss, 3600.0, 0.1, v2(5.0, 5.0), v2(0.0, 0.0));
        let g = ggas(&s);
        let e = gnss.last_epoch().unwrap();
        assert!((g[0].latitude.unwrap() - e.lat).abs() < 1e-7 && (g[0].longitude.unwrap() - e.lon).abs() < 1e-7);
    }

    #[test]
    fn course_over_ground_at_rest() {
        let run_rest = |mode: CogAtRest| {
            let cfg = GnssConfig { cog_at_rest: mode, noise_m: 0.0, bias_m: 0.0, latency_s: 0.0, ..Default::default() };
            let mut gnss = Gnss::new(cfg, GeoAnchor::default(), Rng::new(5));
            // Two seconds driving east, then standing.
            let (moving, _) = run(&mut gnss, 0.0, 2.0, v2(0.0, 0.0), v2(1.5, 0.0));
            let (rest, _) = run(&mut gnss, 2.0, 5.0, v2(3.0, 0.0), v2(0.0, 0.0));
            let courses = |s: &[repo::Sentence]| rmcs(s).iter().map(|r| r.course_deg).collect::<Vec<_>>();
            (courses(&moving), courses(&rest), rmcs(&rest).iter().map(|r| r.speed_mps().unwrap()).collect::<Vec<_>>())
        };
        // Moving at 1.5 m/s with 0.05 m/s of velocity noise: east within a few degrees.
        let (moving, rest, speeds) = run_rest(CogAtRest::Frozen);
        assert!(moving.iter().all(|c| (c.unwrap() - 90.0).abs() < 8.0), "{moving:?}");
        let sd = (moving.iter().map(|c| (c.unwrap() - 90.0).powi(2)).sum::<f64>() / moving.len() as f64).sqrt();
        assert!(sd > 0.8 && sd < 3.5, "{sd}"); // atan(0.05 / 1.5) is 1.9 degrees
        // At rest the speed is the noise (0.06 m/s on average), never exactly zero.
        assert!(speeds.iter().all(|&v| v < 0.25) && speeds.iter().sum::<f64>() / speeds.len() as f64 > 0.03);
        // Frozen: the course stays where it was, except for noise spikes over the threshold.
        let held = rest.iter().filter(|c| (c.unwrap() - 90.0).abs() < 8.0).count();
        assert!(held as f64 > 0.8 * rest.len() as f64, "{held} of {}", rest.len());
        // Empty: mostly no course at all, and then robocar-gps publishes no velocity.
        let (_, rest, _) = run_rest(CogAtRest::Empty);
        assert!(rest.iter().filter(|c| c.is_none()).count() as f64 > 0.8 * rest.len() as f64);
        // Noisy: courses all around the compass.
        let (_, rest, _) = run_rest(CogAtRest::Noisy);
        assert!(rest.iter().all(|c| c.is_some()));
        let quadrants: std::collections::BTreeSet<u32> = rest.iter().map(|c| (c.unwrap() / 90.0) as u32).collect();
        assert_eq!(quadrants.len(), 4);
    }

    #[test]
    fn an_outage_sends_empty_fields_and_recovery_starts_worse() {
        let cfg = GnssConfig { noise_m: 0.0, bias_m: 0.5, bias_tau_s: 1e9, latency_s: 0.0, ..Default::default() };
        let mut gnss = Gnss::new(cfg, GeoAnchor::default(), Rng::new(6));
        let (before, _) = run(&mut gnss, 0.0, 1.0, v2(0.0, 0.0), v2(1.0, 0.0));
        assert!(ggas(&before).iter().all(|g| g.quality == 1 && g.latitude.is_some()));
        let bias_before = gnss.last_epoch().unwrap().reported;
        gnss.set_outage(true);
        let (during, framer) = run(&mut gnss, 1.0, 1.0, v2(1.0, 0.0), v2(1.0, 0.0));
        assert_eq!(framer.checksum_errors, 0);
        let (g, r) = (ggas(&during), rmcs(&during));
        assert_eq!((g.len(), r.len()), (10, 10), "the receiver keeps talking");
        for (g, r) in g.iter().zip(&r) {
            assert_eq!((g.quality, g.satellites, g.latitude, g.longitude, g.altitude_msl), (0, 0, None, None, None));
            assert!(g.time.is_some(), "the clock keeps running");
            assert!(!r.valid);
            assert_eq!((r.latitude, r.speed_knots, r.course_deg), (None, None, None));
            assert!(r.date.is_some());
        }
        assert!(!gnss.last_epoch().unwrap().has_fix);
        // The raw sentences are the well-known "no fix" shapes.
        let raw = String::from_utf8(gnss.step(2.1, v2(1.0, 0.0), v2(0.0, 0.0))).unwrap();
        assert!(raw.contains(",V,,,,,,,041226,,,N,V*"), "{raw}");
        assert!(raw.contains(",,,,,0,00,99.99,,,,,,*"), "{raw}");
        assert!(raw.contains("$GNGSA,A,1,,,,,,,,,,,,,99.99,99.99,99.99,1*"));
        gnss.set_outage(false);
        let (after, _) = run(&mut gnss, 2.1, 0.5, v2(0.0, 0.0), v2(0.0, 0.0));
        assert!(ggas(&after).iter().all(|g| g.quality == 1));
        // The solution has started over somewhere else.
        let bias_after = gnss.last_epoch().unwrap().reported;
        assert!(bias_after.dist(bias_before) > 0.05, "{bias_before:?} {bias_after:?}");
    }

    #[test]
    fn rtk_is_reported_as_such() {
        let mut gnss = Gnss::new(GnssConfig { quality: 4, hdop: 0.5, satellites: 20, ..exact() }, GeoAnchor::default(), Rng::new(7));
        let raw = String::from_utf8(gnss.step(0.1, v2(0.0, 0.0), v2(0.0, 0.0))).unwrap();
        let gga = raw.lines().find(|l| l.starts_with("$GNGGA")).unwrap();
        assert!(gga.contains(",4,20,0.50,110.00,M,-34.5,M,1.0,0000*"), "{gga}");
        assert!(raw.lines().find(|l| l.starts_with("$GNRMC")).unwrap().contains(",,,R,V*"));
        let Some(repo::Sentence::Gga(g)) = repo::parse(gga) else { panic!() };
        assert_eq!(g.quality, 4);
    }

    /// The other port of the receiver's USB bridge carries binary RTCM3 between the
    /// sentences. The repo's framer has to find every sentence all the same.
    #[test]
    fn the_repos_framer_survives_interleaved_rtcm() {
        let mut gnss = Gnss::new(GnssConfig { rtcm: true, ..exact() }, GeoAnchor::default(), Rng::new(8));
        let mut plain = Gnss::new(exact(), GeoAnchor::default(), Rng::new(8));
        let (with, framer) = run(&mut gnss, 0.0, 3.0, v2(1.0, 2.0), v2(0.0, 0.0));
        let (without, _) = run(&mut plain, 0.0, 3.0, v2(1.0, 2.0), v2(0.0, 0.0));
        assert_eq!(with.len(), without.len(), "no sentence lost or invented ({} checksum errors counted)", framer.checksum_errors);
        assert_eq!(ggas(&with).len(), 30);
        for (a, b) in ggas(&with).iter().zip(ggas(&without)) {
            assert_eq!((a.latitude, a.longitude), (b.latitude, b.longitude));
        }
        // The frames are well-formed RTCM3 with message number 999.
        let raw = gnss.step(3.1, v2(1.0, 2.0), v2(0.0, 0.0));
        let at = raw.iter().position(|&b| b == 0xD3).unwrap();
        let len = ((raw[at + 1] as usize & 3) << 8) | raw[at + 2] as usize;
        assert_eq!(len, 37);
        assert_eq!(crc24q(&raw[at..at + 3 + len + 3]), 0);
        assert_eq!(((raw[at + 3] as u16) << 4) | (raw[at + 4] as u16 >> 4), 999);
    }
}
