//! The emergency stop bar at the bottom of the phone's screen.
//!
//! The same rule as the website's buttons: a tap engages; once engaged the bar says
//! RELEASE, and a release goes through only 3 s after the last tap (a refused release
//! counts as a tap), so hammering the bar never undoes the stop.
//!
//! The screen and the website each keep their own last tap (the website's is private to
//! robocar_audio::web): a tap on one does not hold back a release on the other.

use std::time::{Duration, Instant};

/// As robocar_audio::web::ESTOP_RELEASE_HOLD.
pub const RELEASE_HOLD: Duration = Duration::from_secs(3);

#[derive(Debug, PartialEq, Eq)]
pub enum Tap {
    Engage,
    Release,
    /// Released too soon after the last tap: shown on the bar for a moment.
    TooSoon,
}

#[derive(Debug, Default)]
pub struct ScreenEstop {
    last_tap: Option<Instant>,
    /// When the last refused release happened (for the hint on the bar).
    refused: Option<Instant>,
}

impl ScreenEstop {
    /// A tap on the bar while the stop is `engaged` (or not).
    pub fn tap(&mut self, engaged: bool, now: Instant) -> Tap {
        let recent = self.last_tap.is_some_and(|t| now.saturating_duration_since(t) < RELEASE_HOLD);
        self.last_tap = Some(now);
        if !engaged {
            return Tap::Engage;
        }
        if recent {
            self.refused = Some(now);
            return Tap::TooSoon;
        }
        Tap::Release
    }

    /// Whether to show "wait 3 s" on the bar.
    pub fn show_hint(&self, now: Instant) -> bool {
        self.refused.is_some_and(|t| now.saturating_duration_since(t) < RELEASE_HOLD)
    }
}

/// The bar's height for a screen `height` pixels high.
pub fn bar_height(height: i32) -> i32 {
    (height / 7).max(48)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn release_needs_three_quiet_seconds() {
        let t0 = Instant::now();
        let ms = |m| t0 + Duration::from_millis(m);
        let mut e = ScreenEstop::default();
        assert_eq!(e.tap(false, ms(0)), Tap::Engage);
        assert_eq!(e.tap(true, ms(500)), Tap::TooSoon);
        assert!(e.show_hint(ms(600)));
        // The refused release counted as a tap: 3 s from 500 ms.
        assert_eq!(e.tap(true, ms(3200)), Tap::TooSoon);
        assert_eq!(e.tap(true, ms(6300)), Tap::Release);
        assert!(!e.show_hint(ms(9300)));
    }

    #[test]
    fn engaged_elsewhere_releases_at_first_tap() {
        // Engaged by the website or by the app going to the background: the screen has
        // seen no tap, so the first tap releases.
        let mut e = ScreenEstop::default();
        assert_eq!(e.tap(true, Instant::now()), Tap::Release);
    }

    #[test]
    fn bar_height_has_a_minimum() {
        assert_eq!(bar_height(2400), 342);
        assert_eq!(bar_height(100), 48);
    }
}
