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
///
/// The check and the effect happen under the memory's one lock (as robocar_audio's
/// `EstopTaps::engage_with` / `release_with`): with the check and the release apart, a
/// stop tapped on the website between them was undone by the screen's release.
pub trait TapMemory {
    /// A tap that engages at `now`: noted, and `engage` run under the lock.
    fn engage_with(&self, now: Instant, engage: &mut dyn FnMut());
    /// A tap that releases at `now`: `release` runs under the lock only if allowed;
    /// false (a refused one, which counts as a tap) if not.
    fn release_with(&self, now: Instant, release: &mut dyn FnMut()) -> bool;

    /// The stop was engaged (a tap) at `now`, with nothing else to do.
    fn engaged(&self, now: Instant) {
        self.engage_with(now, &mut || {});
    }

    /// Whether a release at `now` may go through (with nothing to do under the lock).
    fn may_release(&self, now: Instant) -> bool {
        self.release_with(now, &mut || {})
    }
}

/// The rule on its own, as robocar_audio::web::EstopTaps applies it (for the tests, and
/// any build without the website).
#[derive(Debug, Default)]
pub struct LocalTaps(Mutex<Option<Instant>>);

impl TapMemory for LocalTaps {
    fn engage_with(&self, now: Instant, engage: &mut dyn FnMut()) {
        let mut last = self.0.lock().unwrap_or_else(|p| p.into_inner());
        *last = Some(now);
        engage();
    }

    fn release_with(&self, now: Instant, release: &mut dyn FnMut()) -> bool {
        let mut last = self.0.lock().unwrap_or_else(|p| p.into_inner());
        if last.is_some_and(|t| now.saturating_duration_since(t) < RELEASE_HOLD) {
            *last = Some(now);
            return false;
        }
        release();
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
    /// A tap on the bar while the stop is `engaged` (or not): `engage` or `release` is
    /// run, under the tap memory's lock, when the tap does that.
    pub fn tap(&mut self, taps: &dyn TapMemory, engaged: bool, now: Instant, engage: impl FnOnce(), release: impl FnOnce()) -> Tap {
        if !engaged {
            let mut engage = Some(engage);
            taps.engage_with(now, &mut || engage.take().into_iter().for_each(|f| f()));
            return Tap::Engage;
        }
        let mut release = Some(release);
        if taps.release_with(now, &mut || release.take().into_iter().for_each(|f| f())) {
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

/// The bar's height for a screen `height` pixels high with `px_per_dp` pixels per dp: a
/// seventh of it, and at least `screen::BAR_MIN_DP` and 48 pixels (more than the screen
/// when that is tiny: then the bar is all there is).
pub fn bar_height(height: i32, px_per_dp: f32) -> i32 {
    (height / 7).max(48).max(super::screen::dp(px_per_dp, super::screen::BAR_MIN_DP))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;

    /// A tap with nothing to run.
    fn tap(e: &mut ScreenEstop, taps: &dyn TapMemory, engaged: bool, now: Instant) -> Tap {
        e.tap(taps, engaged, now, || {}, || {})
    }

    #[test]
    fn a_stop_elsewhere_during_the_release_stays_engaged() {
        // Regression: the screen checked the 3 s rule, then released in a second step, so
        // a stop tapped on the website between the two was undone. Now the release runs
        // under the tap memory's lock: the website's engage waits for it and lands after.
        let t0 = Instant::now();
        let taps = Arc::new(LocalTaps::default());
        let car = Arc::new(AtomicBool::new(true)); // engaged, nobody tapped for 3 s
        let mut e = ScreenEstop::default();
        let mut website = None;
        let tap = e.tap(&*taps, true, t0 + RELEASE_HOLD, || panic!("not an engage"), || {
            // The website's stop arrives right after the check, before the release.
            let (web_taps, web_car) = (taps.clone(), car.clone());
            website = Some(std::thread::spawn(move || {
                web_taps.engage_with(t0 + RELEASE_HOLD, &mut || web_car.store(true, Ordering::SeqCst));
            }));
            std::thread::sleep(Duration::from_millis(50));
            car.store(false, Ordering::SeqCst);
        });
        assert_eq!(tap, Tap::Release);
        website.expect("released").join().unwrap();
        assert!(car.load(Ordering::SeqCst), "the website's stop was undone by the screen's release");
        // And the website's tap holds back the next release.
        assert_eq!(tap_released(&mut e, &taps, t0 + RELEASE_HOLD + Duration::from_secs(1)), Tap::TooSoon);
    }

    fn tap_released(e: &mut ScreenEstop, taps: &LocalTaps, now: Instant) -> Tap {
        e.tap(taps, true, now, || {}, || panic!("released too soon"))
    }

    #[test]
    fn the_closures_run_only_for_their_tap() {
        let t0 = Instant::now();
        let taps = LocalTaps::default();
        let mut e = ScreenEstop::default();
        let (mut engaged, mut released) = (0, 0);
        assert_eq!(e.tap(&taps, false, t0, || engaged += 1, || released += 1), Tap::Engage);
        assert_eq!((engaged, released), (1, 0));
        assert_eq!(e.tap(&taps, true, t0 + Duration::from_secs(1), || engaged += 1, || released += 1), Tap::TooSoon);
        assert_eq!((engaged, released), (1, 0), "a refused release runs nothing");
        assert_eq!(e.tap(&taps, true, t0 + Duration::from_secs(5), || engaged += 1, || released += 1), Tap::Release);
        assert_eq!((engaged, released), (1, 1));
    }

    #[test]
    fn release_needs_three_quiet_seconds() {
        let t0 = Instant::now();
        let ms = |m| t0 + Duration::from_millis(m);
        let taps = LocalTaps::default();
        let mut e = ScreenEstop::default();
        assert_eq!(tap(&mut e, &taps, false, ms(0)), Tap::Engage);
        assert_eq!(tap(&mut e, &taps, true, ms(500)), Tap::TooSoon);
        assert!(e.show_hint(ms(600)));
        // The refused release counted as a tap: 3 s from 500 ms.
        assert_eq!(tap(&mut e, &taps, true, ms(3200)), Tap::TooSoon);
        assert_eq!(tap(&mut e, &taps, true, ms(6300)), Tap::Release);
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
        assert_eq!(tap(&mut e, &taps, true, ms(1000)), Tap::TooSoon);
        assert!(!taps.may_release(ms(2000)), "the screen's refused release held back the website");
        assert_eq!(tap(&mut e, &taps, true, ms(5100)), Tap::Release);
    }

    #[test]
    fn engaged_without_a_tap_releases_at_first_tap() {
        // Engaged by the app going to the background: nobody tapped, the first tap releases.
        let mut e = ScreenEstop::default();
        assert_eq!(tap(&mut e, &LocalTaps::default(), true, Instant::now()), Tap::Release);
    }

    #[test]
    fn bar_height_has_a_minimum() {
        assert_eq!(bar_height(2400, 0.5), 342);
        assert_eq!(bar_height(100, 0.5), 48);
    }

    #[test]
    fn the_hold_to_the_millisecond() {
        let t0 = Instant::now();
        let taps = LocalTaps::default();
        let mut e = ScreenEstop::default();
        assert_eq!(tap(&mut e, &taps, false, t0), Tap::Engage);
        assert_eq!(tap(&mut e, &taps, true, t0 + RELEASE_HOLD - Duration::from_millis(1)), Tap::TooSoon);
        // The refused one counted: exactly 3 s after it goes through.
        let t1 = t0 + RELEASE_HOLD - Duration::from_millis(1);
        assert_eq!(tap(&mut e, &taps, true, t1 + RELEASE_HOLD), Tap::Release);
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
        assert_eq!(tap(&mut e, &taps, false, t0), Tap::Engage);
        for i in 1..120 {
            assert_eq!(tap(&mut e, &taps, true, t0 + Duration::from_millis(500 * i)), Tap::TooSoon, "tap {i}");
        }
    }

    #[test]
    fn a_tap_while_released_always_engages() {
        // Engaging is never held back, however recent the last tap.
        let t0 = Instant::now();
        let taps = LocalTaps::default();
        let mut e = ScreenEstop::default();
        for i in 0..10 {
            assert_eq!(tap(&mut e, &taps, false, t0 + Duration::from_millis(i)), Tap::Engage);
        }
        // A clock reading older than the last tap (two threads) counts as "just now".
        taps.engaged(t0 + Duration::from_secs(10));
        assert!(!taps.may_release(t0));
    }

    #[test]
    fn bar_heights() {
        for h in [0, 1, 47, 48, 335, 336, 540, 1080, 1200, 2400, 100_000] {
            let b = bar_height(h, 0.5);
            assert!(b >= 48 && b >= h / 7 && b <= (h / 7).max(48), "{h}: {b}");
        }
        assert_eq!(bar_height(-10, 0.5), 48);
    }

    #[test]
    fn the_bar_is_64_dp_on_any_screen() {
        // Regression: the minimum was 48 pixels of the half-size picture, 96 of the
        // screen: 24 dp on a 640 dpi phone, and in split screen (a short window, where a
        // seventh is little) that was the bar.
        for dpi in [120u32, 160, 240, 320, 420, 480, 560, 640] {
            // Drawn at half size: half a canvas pixel per screen pixel.
            let px_per_dp = dpi as f32 / 160.0 / 2.0;
            for h in [0, 100, 300, 500, 540, 800, 1200] {
                let b = bar_height(h, px_per_dp);
                assert!(b as f32 >= 64.0 * px_per_dp && b >= h / 7 && b >= 48, "{dpi} dpi, {h}: {b}");
                assert!((b as f32) < (64.0 * px_per_dp + 1.0).max((h / 7).max(48) as f32 + 1.0), "{dpi} dpi, {h}: {b} more than needed");
            }
        }
        assert_eq!(bar_height(500, 4.0 / 2.0), 128, "640 dpi: 64 dp is 256 screen pixels");
        assert_eq!(bar_height(500, f32::NAN), 71);
    }
}
