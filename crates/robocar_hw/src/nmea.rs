//! NMEA 0183 parsing for the GNSS receiver (GGA and RMC; any talker: GP, GN, GL, GA, GB).
//!
//! Port 0 of the CP2105 interleaves binary RTCM3 with the NMEA text, so framing works on
//! raw bytes and only keeps `$...*hh` sentences whose checksum is correct.

/// Extracts checksum-valid sentences from a byte stream.
#[derive(Debug, Default)]
pub struct Framer {
    buf: Vec<u8>,
    pub checksum_errors: u64,
}

const MAX_SENTENCE: usize = 120;

impl Framer {
    pub fn push(&mut self, bytes: &[u8]) -> Vec<String> {
        self.buf.extend_from_slice(bytes);
        let mut out = Vec::new();
        loop {
            let Some(start) = self.buf.iter().position(|&b| b == b'$') else {
                self.buf.clear();
                break;
            };
            self.buf.drain(..start);
            // Sentence ends at CR/LF. Another '$' first means the previous one was cut.
            let end = self.buf[1..]
                .iter()
                .position(|&b| b == b'\r' || b == b'\n' || b == b'$')
                .map(|i| i + 1);
            match end {
                Some(e) => {
                    let candidate = &self.buf[..e];
                    if let Ok(s) = std::str::from_utf8(candidate) {
                        if checked_body(s).is_some() {
                            out.push(s.to_string());
                        } else {
                            self.checksum_errors += 1;
                        }
                    }
                    self.buf.drain(..e);
                }
                None => {
                    if self.buf.len() > MAX_SENTENCE {
                        self.buf.drain(..1);
                        continue;
                    }
                    break;
                }
            }
        }
        out
    }
}

/// The text between `$` and `*` if the checksum is valid.
pub fn checked_body(sentence: &str) -> Option<&str> {
    let s = sentence.trim_end().strip_prefix('$')?;
    let (body, sum) = s.rsplit_once('*')?;
    let want = u8::from_str_radix(sum.get(..2)?, 16).ok()?;
    let got = body.bytes().fold(0u8, |a, b| a ^ b);
    (got == want).then_some(body)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UtcTime {
    pub hour: u8,
    pub minute: u8,
    pub second: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Date {
    pub day: u8,
    pub month: u8,
    pub year: u16,
}

/// GGA: fix data.
#[derive(Debug, Clone, PartialEq)]
pub struct Gga {
    pub talker: String,
    pub time: Option<UtcTime>,
    pub latitude: Option<f64>,
    pub longitude: Option<f64>,
    /// 0 invalid, 1 GPS, 2 DGPS/SBAS, 4 RTK fixed, 5 RTK float, 6 dead reckoning.
    pub quality: u8,
    pub satellites: u8,
    pub hdop: Option<f64>,
    /// Altitude above mean sea level (m).
    pub altitude_msl: Option<f64>,
    /// Geoid separation (m): ellipsoid height = MSL altitude + separation.
    pub geoid_separation: Option<f64>,
}

impl Gga {
    /// Height above the WGS84 ellipsoid, as `sensor_msgs/NavSatFix` wants.
    pub fn altitude_ellipsoid(&self) -> Option<f64> {
        Some(self.altitude_msl? + self.geoid_separation.unwrap_or(0.0))
    }

    /// Whether this is a position measured from satellites: quality 1 (GPS), 2
    /// (differential/SBAS), 3 (PPS), 4 or 5 (RTK), or 9 (SBAS on some receivers), with a
    /// latitude and a longitude. Quality 6 is dead reckoning (the receiver extrapolating
    /// after it lost the satellites, drifting by the second), 7 a manually entered
    /// position and 8 a simulator: none of them is where the antenna is.
    pub fn is_fix(&self) -> bool {
        matches!(self.quality, 1..=5 | 9) && self.latitude.is_some() && self.longitude.is_some()
    }
}

/// RMC: recommended minimum data.
#[derive(Debug, Clone, PartialEq)]
pub struct Rmc {
    pub talker: String,
    pub time: Option<UtcTime>,
    pub valid: bool,
    pub latitude: Option<f64>,
    pub longitude: Option<f64>,
    pub speed_knots: Option<f64>,
    /// Course over ground, degrees true.
    pub course_deg: Option<f64>,
    pub date: Option<Date>,
}

impl Rmc {
    pub fn speed_mps(&self) -> Option<f64> {
        self.speed_knots.map(|k| k * 1852.0 / 3600.0)
    }

    /// Seconds since the Unix epoch, if date and time are present.
    pub fn unix_time(&self) -> Option<f64> {
        let (d, t) = (self.date?, self.time?);
        let days = days_from_civil(d.year as i64, d.month as i64, d.day as i64);
        Some(days as f64 * 86_400.0 + t.hour as f64 * 3600.0 + t.minute as f64 * 60.0 + t.second)
    }
}

/// Days since 1970-01-01 (proleptic Gregorian), H. Hinnant's algorithm.
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

#[derive(Debug, Clone, PartialEq)]
pub enum Sentence {
    Gga(Gga),
    Rmc(Rmc),
    /// Any other valid sentence: its type, e.g. `GNGSA`.
    Other(String),
}

fn num<T: std::str::FromStr>(s: Option<&&str>) -> Option<T> {
    s.filter(|s| !s.is_empty()).and_then(|s| s.parse().ok())
}

fn parse_time(s: Option<&&str>) -> Option<UtcTime> {
    let s = s.filter(|s| s.len() >= 6)?;
    Some(UtcTime {
        hour: s.get(0..2)?.parse().ok()?,
        minute: s.get(2..4)?.parse().ok()?,
        second: s.get(4..)?.parse().ok()?,
    })
}

fn parse_date(s: Option<&&str>) -> Option<Date> {
    let s = s.filter(|s| s.len() == 6)?;
    Some(Date {
        day: s.get(0..2)?.parse().ok()?,
        month: s.get(2..4)?.parse().ok()?,
        year: 2000 + s.get(4..6)?.parse::<u16>().ok()?,
    })
}

/// `ddmm.mmmm` / `dddmm.mmmm` plus hemisphere to signed decimal degrees.
fn parse_coord(value: Option<&&str>, hemi: Option<&&str>) -> Option<f64> {
    let v: f64 = num(value)?;
    let deg = (v / 100.0).trunc();
    let dec = deg + (v - deg * 100.0) / 60.0;
    match *hemi? {
        "N" | "E" => Some(dec),
        "S" | "W" => Some(-dec),
        _ => None,
    }
}

/// Parse a sentence (with or without `$`/checksum: the checksum is verified if present).
pub fn parse(sentence: &str) -> Option<Sentence> {
    let body = if sentence.contains('*') {
        checked_body(sentence)?
    } else {
        sentence.trim().trim_start_matches('$')
    };
    let f: Vec<&str> = body.split(',').collect();
    let kind = *f.first()?;
    // NMEA is 7-bit ASCII. Bytes that only look like a sentence (RTCM on the same port)
    // may not be, and `split_at` panics inside a multi-byte character.
    if kind.len() < 5 || !kind.is_ascii() {
        return None;
    }
    let (talker, ty) = kind.split_at(kind.len() - 3);
    match ty {
        "GGA" => Some(Sentence::Gga(Gga {
            talker: talker.into(),
            time: parse_time(f.get(1)),
            latitude: parse_coord(f.get(2), f.get(3)),
            longitude: parse_coord(f.get(4), f.get(5)),
            quality: num(f.get(6)).unwrap_or(0),
            satellites: num(f.get(7)).unwrap_or(0),
            hdop: num(f.get(8)),
            altitude_msl: num(f.get(9)),
            geoid_separation: num(f.get(11)),
        })),
        "RMC" => Some(Sentence::Rmc(Rmc {
            talker: talker.into(),
            time: parse_time(f.get(1)),
            valid: f.get(2) == Some(&"A"),
            latitude: parse_coord(f.get(3), f.get(4)),
            longitude: parse_coord(f.get(5), f.get(6)),
            speed_knots: num(f.get(7)),
            course_deg: num(f.get(8)),
            date: parse_date(f.get(9)),
        })),
        _ => Some(Sentence::Other(kind.into())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GGA: &str = "$GNGGA,203015.00,3252.70212,N,11714.10598,W,1,12,0.84,112.3,M,-34.5,M,,*73";
    const GGA_NOFIX: &str = "$GNGGA,,,,,,0,00,99.99,,,,,,*56";
    const RMC: &str = "$GNRMC,203015.00,A,3252.70212,N,11714.10598,W,0.519,77.52,031226,,,A,V*24";

    fn with_sum(body: &str) -> String {
        let sum = body.bytes().fold(0u8, |a, b| a ^ b);
        format!("${body}*{sum:02X}")
    }

    #[test]
    fn checksums() {
        for s in [GGA, GGA_NOFIX, RMC] {
            let body = s[1..s.rfind('*').unwrap()].to_string();
            assert_eq!(with_sum(&body), s, "fixture checksum");
            assert!(checked_body(s).is_some());
        }
        assert!(checked_body("$GNGGA,1*00").is_none());
    }

    #[test]
    fn parses_gga() {
        let Some(Sentence::Gga(g)) = parse(GGA) else { panic!() };
        assert_eq!(g.talker, "GN");
        assert!((g.latitude.unwrap() - 32.878_368_7).abs() < 1e-6);
        assert!((g.longitude.unwrap() + 117.235_099_7).abs() < 1e-6);
        assert_eq!((g.quality, g.satellites), (1, 12));
        assert_eq!(g.hdop, Some(0.84));
        assert!((g.altitude_ellipsoid().unwrap() - 77.8).abs() < 1e-9);
        assert_eq!(g.time.unwrap().hour, 20);
    }

    #[test]
    fn parses_indoor_no_fix() {
        let Some(Sentence::Gga(g)) = parse(GGA_NOFIX) else { panic!() };
        assert_eq!((g.quality, g.satellites), (0, 0));
        assert_eq!(g.latitude, None);
        assert!(!g.is_fix());
    }

    #[test]
    fn only_satellite_positions_are_fixes() {
        let gga = |quality: &str| {
            let s = format!("GNGGA,203015.00,3252.70212,N,11714.10598,W,{quality},12,0.84,112.3,M,-34.5,M,,");
            let Some(Sentence::Gga(g)) = parse(&s) else { panic!("{s}") };
            g
        };
        for q in ["1", "2", "3", "4", "5", "9"] {
            assert!(gga(q).is_fix(), "quality {q}");
        }
        // 6 dead reckoning, 7 manual input, 8 simulator; anything else is unknown.
        for q in ["0", "6", "7", "8", "10", "255", ""] {
            assert!(!gga(q).is_fix(), "quality {q:?}");
        }
        // A quality without a position (seen while a receiver starts) is not a fix either.
        let Some(Sentence::Gga(g)) = parse("GNGGA,203015.00,,,,,1,04,2.5,,,,,,") else { panic!() };
        assert!(!g.is_fix());
    }

    #[test]
    fn parses_rmc_and_time() {
        let Some(Sentence::Rmc(r)) = parse(RMC) else { panic!() };
        assert!(r.valid);
        assert!((r.speed_mps().unwrap() - 0.267).abs() < 1e-3);
        assert_eq!(r.course_deg, Some(77.52));
        // 2026-12-03T20:30:15Z
        assert_eq!(r.unix_time().unwrap(), 1_796_329_815.0);
    }

    #[test]
    fn framer_ignores_binary_rtcm() {
        let mut stream: Vec<u8> = vec![0xD3, 0x00, 0x13, 0x3E, 0xD7, b'$', 0x24, 0xFF];
        stream.extend(GGA.as_bytes());
        stream.extend(b"\r\n");
        stream.extend([0xD3, 0x00, 0x05, b'$', b'G', 0x00, 0x01]); // RTCM containing '$'
        stream.extend(RMC.as_bytes());
        stream.extend(b"\r\n$GNGSA,A,1*1F\r\n"); // bad checksum
        let mut f = Framer::default();
        let mut got = Vec::new();
        for c in stream.chunks(9) {
            got.extend(f.push(c));
        }
        assert_eq!(got, vec![GGA.to_string(), RMC.to_string()]);
    }

    #[test]
    fn non_ascii_sentence_type_does_not_panic() {
        // In "GNéAA" the last three bytes do not start on a character boundary. Binary
        // RTCM on port 0 can produce such a "sentence" with a matching checksum.
        for kind in ["GN\u{e9}AA", "\u{e9}\u{e9}\u{e9}", "GNGG\u{20ac}", "\u{1f600}A"] {
            let s = with_sum(&format!("{kind},1,2,3"));
            assert!(checked_body(&s).is_some());
            assert_eq!(parse(&s), None, "{kind}");
            assert_eq!(parse(&format!("{kind},1,2,3")), None, "{kind}");
        }
    }

    #[test]
    fn fuzz_never_panics() {
        use crate::fuzz::XorShift;
        let mut rng = XorShift(0x6e6d_6561_3031_3833);
        // Bytes that make up sentences, plus some that do not belong in one.
        let alphabet: &[u8] =
            b"$$$**,,,,..\r\n\r\nGNPRMCGAVSLB0123456789ABCDEFNSEWM-+\xD3\x00\xFF\xC3\xA9\xE2\x82";
        let mut framer = Framer::default();
        let mut sentences = 0usize;
        for round in 0..4000 {
            let len = rng.below(300);
            let mut data = rng.bytes(len, if round % 3 == 0 { None } else { Some(alphabet) });
            if round % 5 == 0 {
                // A real sentence, sometimes with one byte damaged or cut short.
                let mut s = [GGA, GGA_NOFIX, RMC][rng.below(3)].as_bytes().to_vec();
                match rng.below(3) {
                    0 => {
                        let i = rng.below(s.len());
                        s[i] = rng.byte();
                    }
                    1 => s.truncate(rng.below(s.len())),
                    _ => {}
                }
                data.extend(s);
                data.extend(b"\r\n");
            }
            for chunk in rng.chunks(&data, 40) {
                for s in framer.push(chunk) {
                    sentences += 1;
                    assert!(checked_body(&s).is_some());
                    let _ = parse(&s);
                }
                assert!(framer.buf.len() <= MAX_SENTENCE + 40, "buffer grows: {}", framer.buf.len());
            }
            // Every line, checksummed or not, goes through the field parsers.
            let text = String::from_utf8_lossy(&data);
            for line in text.split(['\r', '\n']) {
                let _ = parse(line);
                let _ = checked_body(line);
                if let Some(Sentence::Rmc(r)) = parse(&with_sum(line.trim_start_matches('$'))) {
                    let _ = (r.speed_mps(), r.unix_time());
                }
            }
        }
        assert!(sentences > 100, "the fuzz input should contain valid sentences: {sentences}");
    }
}
