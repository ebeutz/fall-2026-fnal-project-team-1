//! The emergency stop bar at the bottom of the phone's screen.
//!
//! The same rule as the website's buttons, and the same memory of taps: a tap engages;
//! once engaged the bar says RELEASE, and a release goes through only 3 s after the last
//! tap on the bar or on the website (a refused release counts as a tap), so hammering
//! either never undoes the stop. On the phone the memory is robocar_audio's
//! `web::EstopTaps`, shared with the website ([`TapMemory`]).

use std::sync::Mutex;
use std::time::{Duration, Instant};

/// As robocar_audio::web::ESTOP_RELEASE_HOLD.
pub const RELEASE_HOLD: Duration = Duration::from_secs(3);

/// The last tap on any emergency stop button, kept by whoever shares it.
pub trait TapMemory {
    /// The stop was engaged (a tap) at `now`.
    fn engaged(&self, now: Instant);
    /// Whether a release at `now` may go through; a refused one counts as a tap.
    fn may_release(&self, now: Instant) -> bool;
}

/// The rule on its own, as robocar_audio::web::EstopTaps applies it (for the tests, and
/// any build without the website).
#[derive(Debug, Default)]
pub struct LocalTaps(Mutex<Option<Instant>>);

impl TapMemory for LocalTaps {
    fn engaged(&self, now: Instant) {
        *self.0.lock().unwrap_or_else(|p| p.into_inner()) = Some(now);
    }

    fn may_release(&self, now: Instant) -> bool {
        let mut last = self.0.lock().unwrap_or_else(|p| p.into_inner());
        if last.is_some_and(|t| now.saturating_duration_since(t) < RELEASE_HOLD) {
            *last = Some(now);
            return false;
        }
        true
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum Tap {
    Engage,
    Release,
    /// Released too soon after the last tap: shown on the bar for a moment.
    TooSoon,
}

/// The bar's own state: only the hint after a refused release.
#[derive(Debug, Default)]
pub struct ScreenEstop {
    refused: Option<Instant>,
}

impl ScreenEstop {
    /// A tap on the bar while the stop is `engaged` (or not).
    pub fn tap(&mut self, taps: &dyn TapMemory, engaged: bool, now: Instant) -> Tap {
        if !engaged {
            taps.engaged(now);
            return Tap::Engage;
        }
        if taps.may_release(now) {
            return Tap::Release;
        }
        self.refused = Some(now);
        Tap::TooSoon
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
        let taps = LocalTaps::default();
        let mut e = ScreenEstop::default();
        assert_eq!(e.tap(&taps, false, ms(0)), Tap::Engage);
        assert_eq!(e.tap(&taps, true, ms(500)), Tap::TooSoon);
        assert!(e.show_hint(ms(600)));
        // The refused release counted as a tap: 3 s from 500 ms.
        assert_eq!(e.tap(&taps, true, ms(3200)), Tap::TooSoon);
        assert_eq!(e.tap(&taps, true, ms(6300)), Tap::Release);
        assert!(!e.show_hint(ms(9300)));
    }

    #[test]
    fn a_tap_elsewhere_holds_back_the_release() {
        // The website engaged the stop (its tap goes into the shared memory): the
        // screen's release waits 3 s from it, and the other way round.
        let t0 = Instant::now();
        let ms = |m| t0 + Duration::from_millis(m);
        let taps = LocalTaps::default();
        let mut e = ScreenEstop::default();
        taps.engaged(ms(0));
        assert_eq!(e.tap(&taps, true, ms(1000)), Tap::TooSoon);
        assert!(!taps.may_release(ms(2000)), "the screen's refused release held back the website");
        assert_eq!(e.tap(&taps, true, ms(5100)), Tap::Release);
    }

    #[test]
    fn engaged_without_a_tap_releases_at_first_tap() {
        // Engaged by the app going to the background: nobody tapped, the first tap releases.
        let mut e = ScreenEstop::default();
        assert_eq!(e.tap(&LocalTaps::default(), true, Instant::now()), Tap::Release);
    }

    #[test]
    fn bar_height_has_a_minimum() {
        assert_eq!(bar_height(2400), 342);
        assert_eq!(bar_height(100), 48);
    }

    #[test]
    fn the_hold_to_the_millisecond() {
        let t0 = Instant::now();
        let taps = LocalTaps::default();
        let mut e = ScreenEstop::default();
        assert_eq!(e.tap(&taps, false, t0), Tap::Engage);
        assert_eq!(e.tap(&taps, true, t0 + RELEASE_HOLD - Duration::from_millis(1)), Tap::TooSoon);
        // The refused one counted: exactly 3 s after it goes through.
        let t1 = t0 + RELEASE_HOLD - Duration::from_millis(1);
        assert_eq!(e.tap(&taps, true, t1 + RELEASE_HOLD), Tap::Release);
        // The hint shows for 3 s after the refusal, not longer.
        assert!(e.show_hint(t1 + RELEASE_HOLD - Duration::from_millis(1)));
        assert!(!e.show_hint(t1 + RELEASE_HOLD));
    }

    #[test]
    fn hammering_never_releases() {
        // Tapping every half second for a minute while engaged: refused every time.
        let t0 = Instant::now();
        let taps = LocalTaps::default();
        let mut e = ScreenEstop::default();
        assert_eq!(e.tap(&taps, false, t0), Tap::Engage);
        for i in 1..120 {
            assert_eq!(e.tap(&taps, true, t0 + Duration::from_millis(500 * i)), Tap::TooSoon, "tap {i}");
        }
    }

    #[test]
    fn a_tap_while_released_always_engages() {
        // Engaging is never held back, however recent the last tap.
        let t0 = Instant::now();
        let taps = LocalTaps::default();
        let mut e = ScreenEstop::default();
        for i in 0..10 {
            assert_eq!(e.tap(&taps, false, t0 + Duration::from_millis(i)), Tap::Engage);
        }
        // A clock reading older than the last tap (two threads) counts as "just now".
        taps.engaged(t0 + Duration::from_secs(10));
        assert!(!taps.may_release(t0));
    }

    #[test]
    fn bar_heights() {
        for h in [0, 1, 47, 48, 335, 336, 540, 1080, 1200, 2400, 100_000] {
            let b = bar_height(h);
            assert!(b >= 48 && b >= h / 7 && b <= (h / 7).max(48), "{h}: {b}");
        }
        assert_eq!(bar_height(-10), 48);
    }
}
