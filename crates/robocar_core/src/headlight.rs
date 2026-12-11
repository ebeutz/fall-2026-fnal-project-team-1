//! The phone's flashlight as the car's headlight: the switch (Auto / On / Off) that the
//! website, the controller, the screen and the Settings page share, when "auto" lights it
//! ([`TorchPolicy`]), and what is really lit.
//!
//! [`Headlight`] is the one shared handle (the car holds it, see `Car::headlight`): who
//! switches writes the mode into it, the camera reads the mode and its thresholds from it
//! about four times a second, applies them through its open capture session (no reopening)
//! and reports back what the camera really does ([`CameraReport`]); everyone who shows the
//! state reads [`HeadlightView`]. The camera lives in the app (`robocar_android`'s
//! `media::camera`), the website in `robocar_audio`: neither needs the other, nor Android.
//!
//! The mode starts as `[camera] torch` at every start of the app; a switch while running
//! is not saved (the Settings page changes the start mode, and applying it switches too).

use serde::{Deserialize, Serialize};
use std::sync::{Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// `[camera] torch`, and the switch while running.
#[derive(Deserialize, Serialize, Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[serde(rename_all = "lowercase")]
pub enum TorchMode {
    /// Lit when the scene is dark ([`TorchPolicy`]).
    #[default]
    Auto,
    /// Lit while the camera streams.
    On,
    /// Never lit.
    Off,
}

impl TorchMode {
    pub const ALL: [TorchMode; 3] = [TorchMode::Auto, TorchMode::On, TorchMode::Off];

    /// As in robocar.toml and the website's forms: "auto", "on", "off".
    pub fn name(self) -> &'static str {
        match self {
            TorchMode::Auto => "auto",
            TorchMode::On => "on",
            TorchMode::Off => "off",
        }
    }

    /// As shown: "Auto", "On", "Off".
    pub fn label(self) -> &'static str {
        match self {
            TorchMode::Auto => "Auto",
            TorchMode::On => "On",
            TorchMode::Off => "Off",
        }
    }

    /// A name, in any case, with spaces around; None for anything else.
    pub fn parse(text: &str) -> Option<TorchMode> {
        let t = text.trim();
        TorchMode::ALL.into_iter().find(|m| m.name().eq_ignore_ascii_case(t))
    }

    /// The next one of a button that steps through them: Auto, On, Off, Auto.
    pub fn next(self) -> TorchMode {
        match self {
            TorchMode::Auto => TorchMode::On,
            TorchMode::On => TorchMode::Off,
            TorchMode::Off => TorchMode::Auto,
        }
    }
}

/// The switch and the thresholds of "auto" (`[camera] torch`, `torch_on_lux`,
/// `torch_off_lux`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeadlightSettings {
    pub mode: TorchMode,
    pub on_lux: f32,
    pub off_lux: f32,
}

impl Default for HeadlightSettings {
    fn default() -> Self {
        HeadlightSettings { mode: TorchMode::Auto, on_lux: 5.0, off_lux: 50.0 }
    }
}

/// What the camera does with the torch, as it last reported (`Headlight::report`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CameraReport {
    /// The camera has a flash (FLASH_INFO_AVAILABLE).
    pub flash: bool,
    /// The settings' generation (`Headlight::settings`) the camera has applied.
    pub generation: u64,
    /// Its capture request asks for the torch.
    pub asked: bool,
    /// The torch is lit: as the capture results report (FLASH_STATE), else as asked.
    pub lit: bool,
    /// The request has not changed for a second or more: a torch asked for and still not
    /// lit has been put out by Android (a hot phone), not just not lit yet.
    pub settled: bool,
}

/// Whether the light is lit, and if not, why.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lamp {
    /// The camera is not open (not started yet, no permission, the app in the background,
    /// reopening): the torch is out.
    CameraClosed,
    /// The phone's back camera has no flash.
    NoFlash,
    /// The camera is applying a switch (a moment).
    Switching,
    Lit,
    Out,
    /// Asked for, but not lit: Android put it out (usually because the phone is hot).
    PutOut,
}

/// The headlight as everyone shows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HeadlightView {
    pub mode: TorchMode,
    pub lamp: Lamp,
}

impl HeadlightView {
    /// Whether the light is lit now (as the camera reports it, not as asked).
    pub fn lit(&self) -> bool {
        self.lamp == Lamp::Lit
    }

    /// A word or two for the lamp: "lit", "out", "this phone has no flashlight", ...
    pub fn state_text(&self) -> &'static str {
        match (self.lamp, self.mode) {
            (Lamp::CameraClosed, _) => "the camera is not open, so it is out",
            (Lamp::NoFlash, _) => "this phone has no flashlight",
            (Lamp::Switching, _) => "switching",
            (Lamp::Lit, _) => "lit",
            (Lamp::Out, TorchMode::Auto) => "out (light enough)",
            (Lamp::Out, _) => "out",
            (Lamp::PutOut, _) => "out: Android put it out (the phone may be too hot)",
        }
    }

    /// "Auto: out (light enough)", "On: lit", "On: this phone has no flashlight".
    pub fn text(&self) -> String {
        format!("{}: {}", self.mode.label(), self.state_text())
    }

    /// For the screen's light line: "headlight auto: lit".
    pub fn line(&self) -> String {
        format!("headlight {}: {}", self.mode.name(), self.state_text())
    }

    /// What the car says when the switch is turned to this: never that it is lit when it
    /// cannot be.
    pub fn sentence(&self) -> &'static str {
        match (self.mode, self.lamp) {
            (TorchMode::Off, _) => HEADLIGHT_OFF,
            (TorchMode::On, Lamp::CameraClosed) => "Headlight on, but the camera is not open.",
            (TorchMode::On, Lamp::NoFlash) => "Headlight on, but this phone has no flashlight.",
            (TorchMode::On, _) => HEADLIGHT_ON,
            (TorchMode::Auto, Lamp::CameraClosed) => "Headlight automatic, but the camera is not open.",
            (TorchMode::Auto, Lamp::NoFlash) => "Headlight automatic, but this phone has no flashlight.",
            (TorchMode::Auto, _) => HEADLIGHT_AUTO,
        }
    }
}

const HEADLIGHT_ON: &str = "Headlight on.";
const HEADLIGHT_OFF: &str = "Headlight off.";
const HEADLIGHT_AUTO: &str = "Headlight automatic.";

/// Every sentence [`HeadlightView::sentence`] can say.
#[cfg(test)]
pub(crate) fn every_sentence() -> Vec<&'static str> {
    let lamps = [Lamp::CameraClosed, Lamp::NoFlash, Lamp::Switching, Lamp::Lit, Lamp::Out, Lamp::PutOut];
    let mut all: Vec<&'static str> = TorchMode::ALL.into_iter().flat_map(|mode| lamps.map(|lamp| HeadlightView { mode, lamp }.sentence())).collect();
    all.sort();
    all.dedup();
    all
}

#[derive(Debug)]
struct Inner {
    settings: HeadlightSettings,
    /// Counts every change of the settings, so the camera sees a switch even when it was
    /// switched back before it looked, and the view knows when it has caught up.
    generation: u64,
    camera: Option<CameraReport>,
}

/// The switch and what the camera reports, shared by the car, the camera and the website.
#[derive(Debug)]
pub struct Headlight(Mutex<Inner>);

impl Default for Headlight {
    fn default() -> Self {
        Headlight::new(HeadlightSettings::default())
    }
}

impl Headlight {
    pub fn new(settings: HeadlightSettings) -> Headlight {
        Headlight(Mutex::new(Inner { settings, generation: 0, camera: None }))
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        self.0.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// The settings in force and their generation (for the camera).
    pub fn settings(&self) -> (HeadlightSettings, u64) {
        let i = self.lock();
        (i.settings, i.generation)
    }

    pub fn mode(&self) -> TorchMode {
        self.lock().settings.mode
    }

    /// Turn the switch; true if that changed it.
    pub fn set_mode(&self, mode: TorchMode) -> bool {
        let mut i = self.lock();
        if i.settings.mode == mode {
            return false;
        }
        i.settings.mode = mode;
        i.generation += 1;
        true
    }

    /// New settings (the start, or the Settings page's Apply); true if the mode changed.
    pub fn configure(&self, settings: HeadlightSettings) -> bool {
        let mut i = self.lock();
        let changed = i.settings.mode != settings.mode;
        if i.settings != settings {
            i.settings = settings;
            i.generation += 1;
        }
        changed
    }

    /// What the camera does now; None: it is closed (the torch is out).
    pub fn report(&self, camera: Option<CameraReport>) {
        self.lock().camera = camera;
    }

    /// The headlight as everyone shows it.
    pub fn view(&self) -> HeadlightView {
        let i = self.lock();
        let lamp = match i.camera {
            None => Lamp::CameraClosed,
            Some(c) if !c.flash => Lamp::NoFlash,
            Some(c) if c.generation != i.generation => Lamp::Switching,
            Some(c) if c.lit == c.asked => {
                if c.lit {
                    Lamp::Lit
                } else {
                    Lamp::Out
                }
            }
            Some(c) if !c.settled => Lamp::Switching,
            // Lit though not asked for (it does not happen; if it did, it is lit).
            Some(c) if c.lit => Lamp::Lit,
            Some(_) => Lamp::PutOut,
        };
        HeadlightView { mode: i.settings.mode, lamp }
    }

    /// Whether the light is lit now.
    pub fn lit(&self) -> bool {
        self.view().lit()
    }
}

/// How long the scene must stay dark before "auto" lights the torch, and bright before it
/// puts it out: a shadow or a passing car's lights do not switch it.
const TORCH_ON_AFTER: Duration = Duration::from_secs(2);
const TORCH_OFF_AFTER: Duration = Duration::from_secs(5);
/// The least time the torch stays lit or dark after a switch, so that a scene the torch
/// itself makes bright (a wall close ahead) blinks it at most this often.
const TORCH_MIN_ON: Duration = Duration::from_secs(10);
const TORCH_MIN_OFF: Duration = Duration::from_secs(5);
/// A torch that goes out sooner than this after lighting probably lit the scene itself: the
/// least dark time doubles each time in a row (up to TORCH_MAX_OFF), so it blinks less and
/// less often.
const TORCH_QUICK_OUT: Duration = Duration::from_secs(30);
pub const TORCH_MAX_OFF: Duration = Duration::from_secs(60);

/// When to light the phone's flashlight as a headlight: "on" and "off" at once, "auto" as
/// the light says.
///
/// "auto" lights it once the camera's scene estimate (`camera_lux`, or the ambient light
/// sensor's lux when the camera does not report its exposure) stays under `torch_on_lux`,
/// unless the ambient sensor reads over `torch_off_lux`. It goes out once the camera's
/// estimate or the ambient sensor stays over `torch_off_lux`. The two conditions never hold
/// together, and the ambient sensor (on the screen side) does not see the torch, so the
/// torch cannot switch itself off by its own light except right in front of something
/// bright; the delays and least times above bound that blinking, more so each time. With no
/// readings it stays as it is.
///
/// Switched back to "auto" (from "on" or "off" while running), it starts from the state it
/// is in: lit stays lit and dark stays dark, so a headlight switched from "on" to "auto" at
/// night does not blink. The readings then decide as usual, with the usual delays (2 s of
/// dark to light it, 5 s of light to put it out), but without the least times and the
/// growing pauses, which are against the torch switching itself, not against a person.
///
/// The torch draws about a watt and warms the phone next to the camera; it is lit only
/// while the camera streams (closing the camera puts it out), and Android may dim or put
/// it out when the phone is hot, which the capture results then report.
#[derive(Clone, Debug)]
pub struct TorchPolicy {
    mode: TorchMode,
    on_lux: f32,
    off_lux: f32,
    lit: bool,
    /// When it last switched by itself ("auto").
    changed: Option<Instant>,
    /// Since when the readings ask for a switch.
    pending: Option<Instant>,
    /// Times in a row the torch went out soon after lighting.
    quick_outs: u32,
}

impl TorchPolicy {
    pub fn new(s: HeadlightSettings) -> TorchPolicy {
        let mut p = TorchPolicy { mode: s.mode, on_lux: 0.0, off_lux: 0.0, lit: s.mode == TorchMode::On, changed: None, pending: None, quick_outs: 0 };
        p.configure(s);
        p
    }

    /// New thresholds and mode; see [`TorchPolicy::set_mode`] for a change of mode.
    /// Thresholds that make no sense: `torch_off_lux` is taken as at least twice
    /// `torch_on_lux`, and a negative or NaN `torch_on_lux` as 0 (it never lights).
    pub fn configure(&mut self, s: HeadlightSettings) {
        self.on_lux = s.on_lux.max(0.0);
        self.off_lux = s.off_lux.max(self.on_lux * 2.0);
        self.set_mode(s.mode);
    }

    /// Turn the switch: "on" lights and "off" puts out at once; "auto" starts from the
    /// state it is in (see the type's description).
    pub fn set_mode(&mut self, mode: TorchMode) {
        if mode == self.mode {
            return;
        }
        self.mode = mode;
        match mode {
            TorchMode::On => self.lit = true,
            TorchMode::Off => self.lit = false,
            TorchMode::Auto => {}
        }
        self.changed = None;
        self.pending = None;
        self.quick_outs = 0;
    }

    pub fn mode(&self) -> TorchMode {
        self.mode
    }

    pub fn lit(&self) -> bool {
        self.lit
    }

    /// Folds in the latest readings and says whether the torch should be lit.
    pub fn update(&mut self, camera_lux: Option<f32>, ambient_lux: Option<f32>, now: Instant) -> bool {
        match self.mode {
            TorchMode::On => self.lit = true,
            TorchMode::Off => self.lit = false,
            TorchMode::Auto => {
                let ambient_bright = ambient_lux.is_some_and(|a| a > self.off_lux);
                let switch = if self.lit {
                    camera_lux.is_some_and(|l| l > self.off_lux) || ambient_bright
                } else {
                    camera_lux.or(ambient_lux).is_some_and(|l| l < self.on_lux) && !ambient_bright
                };
                if !switch {
                    self.pending = None;
                    return self.lit;
                }
                let since = *self.pending.get_or_insert(now);
                let min_off = (TORCH_MIN_OFF * 2u32.pow(self.quick_outs.min(8))).min(TORCH_MAX_OFF);
                let (after, hold) = if self.lit { (TORCH_OFF_AFTER, TORCH_MIN_ON) } else { (TORCH_ON_AFTER, min_off) };
                let held_for = self.changed.map(|c| now.saturating_duration_since(c));
                if now.saturating_duration_since(since) >= after && held_for.is_none_or(|h| h >= hold) {
                    if self.lit {
                        // Daylight on the ambient sensor is real light, not the torch's own.
                        let quick = !ambient_bright && held_for.is_some_and(|h| h < TORCH_QUICK_OUT);
                        self.quick_outs = if quick { self.quick_outs + 1 } else { 0 };
                    }
                    self.lit = !self.lit;
                    self.changed = Some(now);
                    self.pending = None;
                }
            }
        }
        self.lit
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn auto() -> TorchPolicy {
        TorchPolicy::new(HeadlightSettings::default())
    }

    fn with(mode: TorchMode, on_lux: f32, off_lux: f32) -> TorchPolicy {
        TorchPolicy::new(HeadlightSettings { mode, on_lux, off_lux })
    }

    /// Feeds the same readings every 250 ms (the watchdog's tick) for `secs`, from `*t`.
    fn hold(p: &mut TorchPolicy, t: &mut Instant, secs: f64, camera: Option<f32>, ambient: Option<f32>) -> bool {
        let end = *t + Duration::from_secs_f64(secs);
        let mut lit = p.lit();
        while *t < end {
            *t += Duration::from_millis(250);
            lit = p.update(camera, ambient, *t);
        }
        lit
    }

    #[test]
    fn torch_lights_in_the_dark_and_goes_out_in_the_light() {
        let mut p = auto();
        let mut t = Instant::now();
        assert!(!hold(&mut p, &mut t, 10.0, Some(300.0), Some(500.0)), "day");
        assert!(!hold(&mut p, &mut t, 1.5, Some(1.0), None), "dark for a moment only");
        assert!(hold(&mut p, &mut t, 1.0, Some(1.0), None), "dark for 2 s");
        // Lit, the torch brightens the picture: 20 lux is between the thresholds and the
        // torch stays on.
        assert!(hold(&mut p, &mut t, 60.0, Some(20.0), Some(1.0)));
        // A street lamp overhead for 3 s does not put it out.
        assert!(hold(&mut p, &mut t, 3.0, Some(80.0), None));
        assert!(hold(&mut p, &mut t, 0.5, Some(20.0), None));
        // Daylight (or a bright hall) for 5 s does.
        assert!(!hold(&mut p, &mut t, 5.25, Some(200.0), None));
    }

    #[test]
    fn torch_blinks_at_most_every_few_seconds_against_a_wall() {
        // Right in front of a white wall the torch makes the scene bright enough to put
        // itself out; dark again, it lights again: no faster than the least times allow.
        let mut p = auto();
        let mut t = Instant::now();
        let mut switches = Vec::new();
        let mut lit = false;
        for _ in 0..(120 * 4) {
            t += Duration::from_millis(250);
            let camera = if lit { 400.0 } else { 0.5 };
            let now_lit = p.update(Some(camera), None, t);
            if now_lit != lit {
                switches.push(t);
                lit = now_lit;
            }
        }
        // On at 2 s, then 10 s on and 5, 10, 20, 40 s dark: ever longer dark spells.
        assert!(switches.len() >= 6, "it does switch: {}", switches.len());
        let dark: Vec<Duration> = switches.windows(2).skip(1).step_by(2).map(|w| w[1] - w[0]).collect();
        assert!(dark.windows(2).all(|d| d[1] > d[0]), "{dark:?}");
        assert!(dark.iter().all(|d| *d <= TORCH_MAX_OFF + Duration::from_secs(1)), "{dark:?}");
        // Real darkness after a long lit spell starts afresh.
        let mut p = auto();
        let mut t = Instant::now();
        assert!(hold(&mut p, &mut t, 2.25, Some(1.0), None));
        assert!(!hold(&mut p, &mut t, 10.25, Some(400.0), None));
        assert!(!hold(&mut p, &mut t, 9.5, Some(1.0), None), "10 s dark after a quick out");
        assert!(hold(&mut p, &mut t, 0.25, Some(1.0), None));
        assert!(!hold(&mut p, &mut t, 10.25, Some(400.0), None));
        assert!(!hold(&mut p, &mut t, 19.5, Some(1.0), None), "20 s after two");
        assert!(hold(&mut p, &mut t, 0.25, Some(1.0), None));
        assert!(hold(&mut p, &mut t, 60.0, Some(10.0), None));
        assert!(!hold(&mut p, &mut t, 5.25, Some(400.0), None));
        assert!(hold(&mut p, &mut t, 5.25, Some(1.0), None), "a long lit spell resets the pause");
    }

    #[test]
    fn torch_by_the_ambient_sensor() {
        // A phone whose camera does not report its exposure: the ambient sensor decides.
        let mut p = auto();
        let mut t = Instant::now();
        assert!(hold(&mut p, &mut t, 2.25, None, Some(1.0)));
        assert!(!hold(&mut p, &mut t, 10.0, None, Some(80.0)));
        // A bright ambient reading keeps it off even when the camera sees a dark spot
        // (a garage door at noon) ...
        assert!(!hold(&mut p, &mut t, 10.0, Some(1.0), Some(5000.0)));
        // ... and with no readings at all it stays as it was.
        assert!(!hold(&mut p, &mut t, 10.0, None, None));
        assert!(hold(&mut p, &mut t, 2.25, Some(1.0), Some(3.0)));
        assert!(hold(&mut p, &mut t, 30.0, None, None));
    }

    #[test]
    fn torch_on_and_off_modes() {
        let mut t = Instant::now();
        let mut p = with(TorchMode::On, 5.0, 50.0);
        assert!(p.lit());
        assert!(hold(&mut p, &mut t, 20.0, Some(10_000.0), Some(10_000.0)));
        let mut p = with(TorchMode::Off, 5.0, 50.0);
        assert!(!hold(&mut p, &mut t, 20.0, Some(0.0), Some(0.0)));
        // Thresholds too close together are widened.
        let mut p = with(TorchMode::Auto, 10.0, 11.0);
        assert!(hold(&mut p, &mut t, 3.0, Some(5.0), None));
        assert!(hold(&mut p, &mut t, 20.0, Some(15.0), None));
        assert!(!hold(&mut p, &mut t, 6.0, Some(25.0), None));
    }

    #[test]
    fn torch_thresholds_that_make_no_sense() {
        let mut t = Instant::now();
        // NaN or negative thresholds: auto never lights in the dark ...
        for on in [f32::NAN, -5.0] {
            let mut p = with(TorchMode::Auto, on, f32::NAN);
            assert!(!hold(&mut p, &mut t, 10.0, Some(0.0), Some(0.0)), "{on}");
        }
        // ... an off threshold below the on one is widened to twice it.
        let mut p = with(TorchMode::Auto, 10.0, 1.0);
        assert!(hold(&mut p, &mut t, 2.5, Some(5.0), None));
        assert!(hold(&mut p, &mut t, 20.0, Some(19.0), None), "under 2 x 10 lux it stays lit");
        assert!(!hold(&mut p, &mut t, 6.0, Some(21.0), None));
        // Readings that are not numbers keep it as it is (the meter filters them, the
        // policy must not light on them either).
        let mut p = auto();
        assert!(!hold(&mut p, &mut t, 10.0, Some(f32::NAN), Some(f32::NAN)));
    }

    /// "on" and "off" switched while running override the light at once, whatever it is
    /// and whatever "auto" was waiting for.
    #[test]
    fn on_and_off_override_at_once() {
        let mut t = Instant::now();
        let mut p = auto();
        // Broad daylight: "on" lights at the next reading.
        assert!(!hold(&mut p, &mut t, 10.0, Some(300.0), Some(500.0)));
        p.set_mode(TorchMode::On);
        assert!(p.lit(), "at once");
        assert!(hold(&mut p, &mut t, 0.25, Some(300.0), Some(500.0)));
        assert!(hold(&mut p, &mut t, 60.0, Some(300.0), Some(500.0)), "stays lit in daylight");
        // Pitch dark: "off" puts it out at once, and keeps it out.
        p.set_mode(TorchMode::Off);
        assert!(!p.lit());
        assert!(!hold(&mut p, &mut t, 60.0, Some(0.1), Some(0.1)));
        // Half-way through "auto"'s wait to light: "on" does not wait.
        let mut p = auto();
        assert!(!hold(&mut p, &mut t, 1.0, Some(1.0), None));
        p.set_mode(TorchMode::On);
        assert!(p.update(Some(1.0), None, t));
        // Within "auto"'s least time lit (10 s after lighting): "off" does not wait.
        let mut p = auto();
        assert!(hold(&mut p, &mut t, 2.25, Some(1.0), None));
        p.set_mode(TorchMode::Off);
        assert!(!p.update(Some(1.0), None, t + Duration::from_millis(250)));
        // The same mode again changes nothing.
        let mut p = with(TorchMode::On, 5.0, 50.0);
        p.set_mode(TorchMode::On);
        assert!(p.lit() && p.mode() == TorchMode::On);
    }

    /// Back to "auto": it starts from the state it is in (no blink at night), then the
    /// light decides with the usual delays but not the least times.
    #[test]
    fn back_to_auto_starts_from_the_state_it_is_in() {
        let mut t = Instant::now();
        // At night, from "on": stays lit, and stays lit while it is dark.
        let mut p = with(TorchMode::On, 5.0, 50.0);
        assert!(hold(&mut p, &mut t, 5.0, Some(1.0), None));
        p.set_mode(TorchMode::Auto);
        assert!(p.lit(), "no blink");
        assert!(hold(&mut p, &mut t, 60.0, Some(20.0), None), "the torch's own light is between the thresholds");
        // In daylight, from "on": out after "auto"'s 5 s of light, not before.
        let mut p = with(TorchMode::On, 5.0, 50.0);
        assert!(hold(&mut p, &mut t, 1.0, Some(300.0), None));
        p.set_mode(TorchMode::Auto);
        assert!(hold(&mut p, &mut t, 4.5, Some(300.0), None), "5 s of light first");
        assert!(!hold(&mut p, &mut t, 0.75, Some(300.0), None));
        // At night, from "off": dark, then lit after "auto"'s 2 s of dark.
        let mut p = with(TorchMode::Off, 5.0, 50.0);
        assert!(!hold(&mut p, &mut t, 30.0, Some(0.5), None));
        p.set_mode(TorchMode::Auto);
        assert!(!p.lit(), "starts dark");
        assert!(!hold(&mut p, &mut t, 1.5, Some(0.5), None));
        assert!(hold(&mut p, &mut t, 0.75, Some(0.5), None), "lit after 2 s");
        // In daylight, from "off": stays dark.
        let mut p = with(TorchMode::Off, 5.0, 50.0);
        p.set_mode(TorchMode::Auto);
        assert!(!hold(&mut p, &mut t, 60.0, Some(300.0), None));
        // A person's switches do not count as the torch blinking by itself: after many
        // quick on/auto/off flips "auto" lights after its plain 2 s, no growing pause.
        let mut p = auto();
        for _ in 0..10 {
            assert!(hold(&mut p, &mut t, 2.25, Some(1.0), None));
            p.set_mode(TorchMode::Off);
            p.set_mode(TorchMode::Auto);
            assert!(!p.lit());
        }
    }

    /// The hysteresis holds after switching back and forth: between the thresholds nothing
    /// changes, and a short spell of light or dark switches nothing.
    #[test]
    fn hysteresis_holds_after_switching() {
        let mut t = Instant::now();
        let mut p = auto();
        p.set_mode(TorchMode::On);
        p.set_mode(TorchMode::Auto);
        // Lit, between the thresholds: stays lit.
        assert!(hold(&mut p, &mut t, 60.0, Some(30.0), None));
        // 4 s of light: stays lit; then 5 s: out.
        assert!(hold(&mut p, &mut t, 4.0, Some(80.0), None));
        assert!(hold(&mut p, &mut t, 0.5, Some(30.0), None));
        assert!(!hold(&mut p, &mut t, 5.25, Some(80.0), None));
        // Out, between the thresholds: stays out.
        assert!(!hold(&mut p, &mut t, 60.0, Some(30.0), None));
        p.set_mode(TorchMode::Off);
        p.set_mode(TorchMode::Auto);
        assert!(!hold(&mut p, &mut t, 60.0, Some(30.0), None));
        // New thresholds while running: 30 lux is now dark.
        p.configure(HeadlightSettings { mode: TorchMode::Auto, on_lux: 40.0, off_lux: 100.0 });
        assert!(!hold(&mut p, &mut t, 1.5, Some(30.0), None));
        assert!(hold(&mut p, &mut t, 0.75, Some(30.0), None));
        assert!(hold(&mut p, &mut t, 60.0, Some(90.0), None), "under the new off threshold");
    }

    #[test]
    fn modes_by_name() {
        for m in TorchMode::ALL {
            assert_eq!(TorchMode::parse(m.name()), Some(m));
            assert_eq!(TorchMode::parse(&format!(" {} ", m.label().to_uppercase())), Some(m));
            assert_eq!(m.next().next().next(), m);
        }
        assert_eq!(TorchMode::Auto.next(), TorchMode::On);
        assert_eq!(TorchMode::On.next(), TorchMode::Off);
        for bad in ["", "lit", "true", "1", "auto!"] {
            assert_eq!(TorchMode::parse(bad), None, "{bad}");
        }
    }

    fn report(generation: u64, asked: bool, lit: bool, settled: bool) -> Option<CameraReport> {
        Some(CameraReport { flash: true, generation, asked, lit, settled })
    }

    /// What is shown is what the camera reports, not what was asked for.
    #[test]
    fn the_view_is_what_the_camera_reports() {
        let h = Headlight::default();
        assert_eq!(h.view(), HeadlightView { mode: TorchMode::Auto, lamp: Lamp::CameraClosed });
        assert_eq!(h.view().text(), "Auto: the camera is not open, so it is out");
        h.report(Some(CameraReport { flash: false, generation: 0, asked: false, lit: false, settled: true }));
        assert_eq!(h.view().lamp, Lamp::NoFlash);
        assert_eq!(h.view().text(), "Auto: this phone has no flashlight");
        h.report(report(0, false, false, true));
        assert_eq!(h.view().text(), "Auto: out (light enough)");
        // Switched: until the camera has applied it, "switching".
        assert!(h.set_mode(TorchMode::On));
        assert!(!h.set_mode(TorchMode::On), "no change");
        let (s, generation) = h.settings();
        assert_eq!((s.mode, generation), (TorchMode::On, 1));
        assert_eq!(h.view().lamp, Lamp::Switching);
        // Applied, asked, not lit yet (the capture results lag): still switching.
        h.report(report(1, true, false, false));
        assert_eq!(h.view().lamp, Lamp::Switching);
        h.report(report(1, true, true, false));
        assert!(h.lit() && h.view().text() == "On: lit");
        // Android put it out (a hot phone): out, and why.
        h.report(report(1, true, false, true));
        assert_eq!(h.view().lamp, Lamp::PutOut);
        assert!(!h.lit());
        assert_eq!(h.view().line(), "headlight on: out: Android put it out (the phone may be too hot)");
        // The camera closes (the app in the background): out, whatever the mode.
        h.report(None);
        assert_eq!(h.view(), HeadlightView { mode: TorchMode::On, lamp: Lamp::CameraClosed });
        // Settings from the Settings page: only the thresholds is no change of mode.
        assert!(!h.configure(HeadlightSettings { mode: TorchMode::On, on_lux: 3.0, off_lux: 30.0 }));
        assert_eq!(h.settings().1, 2, "a new generation for the camera");
        assert!(!h.configure(HeadlightSettings { mode: TorchMode::On, on_lux: 3.0, off_lux: 30.0 }));
        assert_eq!(h.settings().1, 2, "nothing new");
        assert!(h.configure(HeadlightSettings { mode: TorchMode::Off, on_lux: 3.0, off_lux: 30.0 }));
    }

    #[test]
    fn the_car_never_says_it_is_lit_when_it_cannot_be() {
        for mode in TorchMode::ALL {
            for lamp in [Lamp::CameraClosed, Lamp::NoFlash] {
                let s = HeadlightView { mode, lamp }.sentence();
                if mode == TorchMode::Off {
                    assert_eq!(s, "Headlight off.");
                } else {
                    assert!(s.contains(if lamp == Lamp::NoFlash { "this phone has no flashlight" } else { "the camera is not open" }), "{s}");
                }
            }
        }
        assert_eq!(HeadlightView { mode: TorchMode::On, lamp: Lamp::Out }.sentence(), "Headlight on.");
        assert_eq!(HeadlightView { mode: TorchMode::Auto, lamp: Lamp::Lit }.sentence(), "Headlight automatic.");
        assert_eq!(every_sentence().len(), 7);
    }
}
