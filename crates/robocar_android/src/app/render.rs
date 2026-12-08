//! Drawing the screen on a thread of its own, so the event loop never waits for it.
//!
//! The window is drawn in software (ANativeWindow_lock, RGBA_8888) at half its size (at
//! full size on small 280-480 dpi phones, see `screen::draw_divisor`); the compositor
//! scales it up. About 12 frames a second. The window may change size at any time (split
//! screen), and the screen may turn over between the two landscapes (the same size, the
//! cutout on the other side): every frame takes the size and the insets as they are now,
//! and touches are mapped with the layout last drawn.

use super::canvas::Canvas;
use super::estop::ScreenEstop;
use super::screen::{self, Geometry, Insets, Layout, Line, Priority, ScreenModel};
use super::start::{Process, Shared};
use ndk::hardware_buffer_format::HardwareBufferFormat;
use ndk::native_window::NativeWindow;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

const FRAME: Duration = Duration::from_millis(80);

/// The window, shared between the event loop (which sets it) and the drawing thread.
#[derive(Default)]
pub struct Screen {
    window: Mutex<Option<NativeWindow>>,
    /// The last layout and the window size it was drawn for (to map touches).
    layout: Mutex<Option<(Layout, i32, i32)>>,
    pub estop: Mutex<ScreenEstop>,
    stop: AtomicBool,
    /// What the system bars and the display cutout cover of the window (window pixels),
    /// as the Java main thread last read it (see `jni::ui::window_insets`).
    insets: Mutex<Insets>,
    /// The screen's density (AConfiguration, dpi); 0 while unknown.
    density: AtomicU32,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|p| p.into_inner())
}

impl Screen {
    /// Set or clear the window. Clearing waits for a frame being drawn (the window must
    /// not be used once TerminateWindow has been handled).
    pub fn set_window(&self, w: Option<NativeWindow>) {
        *lock(&self.window) = w;
    }

    /// The window's insets (window pixels), when they change.
    pub fn set_insets(&self, insets: Insets) {
        let mut i = lock(&self.insets);
        if *i != insets {
            log::info!("screen: insets {insets:?}");
            *i = insets;
        }
    }

    /// The screen's density in dpi (from the configuration).
    pub fn set_density(&self, dpi: Option<u32>) {
        self.density.store(dpi.unwrap_or(0), Ordering::Relaxed);
    }

    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
        self.set_window(None);
    }

    /// Whether a touch at window pixel row `y` is on the emergency stop bar (which spans
    /// the whole width).
    pub fn touch_in_bar(&self, y: f32) -> bool {
        match *lock(&self.layout) {
            Some((l, _win_w, win_h)) => l.window_touch_in_bar(y, win_h),
            None => false,
        }
    }

    /// Whether a touch at window pixel (`x`, `y`) is on the simulator's button.
    pub fn touch_on_sim_button(&self, x: f32, y: f32) -> bool {
        match *lock(&self.layout) {
            Some((l, win_w, win_h)) => l.window_touch_on_sim_button(x, y, win_w, win_h),
            None => false,
        }
    }
}

/// Start the drawing thread for one activity.
pub fn spawn(process: &'static Process) -> Arc<Screen> {
    let screen = Arc::new(Screen::default());
    let s = screen.clone();
    if let Err(e) = std::thread::Builder::new().name("screen".into()).spawn(move || run(process, s)) {
        log::error!("cannot start the screen thread: {e}");
    }
    screen
}

fn run(process: &'static Process, screen: Arc<Screen>) {
    let mut configured: Option<(i32, i32, i32)> = None;
    while !screen.stop.load(Ordering::Relaxed) {
        let started = Instant::now();
        {
            let window = lock(&screen.window);
            if let Some(w) = window.as_ref() {
                if let Err(e) = draw(process, &screen, w, &mut configured) {
                    log::warn!("screen: {e}");
                }
            } else {
                configured = None;
            }
        }
        std::thread::sleep(FRAME.saturating_sub(started.elapsed()));
    }
}

/// The status lines with their priorities (the screen shows the most important when it has
/// no room for all). Lines starting with '!' are drawn yellow.
fn lines(process: &Process, shared: Option<&Shared>, estop: bool) -> Vec<Line> {
    use Priority::*;
    let mut v = Vec::new();
    if process.stopped_by_pause(estop) {
        v.push(Line::new(Alert, "!The app was in the background: emergency stop engaged"));
    }
    let Some(shared) = shared else {
        v.push(Line::new(Driving, format!("{}...", lock(&process.starting))));
        if estop {
            v.push(Line::new(Alert, "!Emergency stop: engaged as soon as the car has started"));
        }
        return v;
    };
    let st = shared.status();
    if !st.missing.is_empty() {
        v.push(Line::new(Alert, format!("!Permission missing: {} (tap here to ask)", st.missing.join(", "))));
    }
    for e in &st.config_errors {
        v.push(Line::new(Alert, format!("!{e}")));
    }
    let sim = shared.sim.snapshot();
    if !sim.note.is_empty() && (sim.active || sim.available) {
        v.push(Line::new(Simulation, format!("Simulator: {}", sim.note)));
    }
    v.extend(screen::car_lines(shared.car.screen_lines()));
    let vesc = match (shared.car.vesc_connected(), sim.active) {
        (true, true) => "VESC: simulated".to_string(),
        (true, false) => "VESC: connected".to_string(),
        (false, _) => st.vesc.clone(),
    };
    for (priority, s) in [(Device, &vesc), (Gps, &st.gps), (Device, &st.camera), (Device, &st.model), (Device, &st.calibration), (Sensors, &st.sensors), (Device, &st.web)] {
        if !s.is_empty() {
            v.push(Line::new(priority, s.clone()));
        }
    }
    if st.urls.is_empty() {
        v.push(Line::new(Device, "!Website: no network (Wi-Fi or hotspot)"));
    }
    for u in &st.urls {
        v.push(Line::new(Device, format!("Website: {u}")));
    }
    v
}

fn draw(process: &Process, screen: &Screen, window: &NativeWindow, configured: &mut Option<(i32, i32, i32)>) -> Result<(), String> {
    let (win_w, win_h) = (window.width(), window.height());
    if win_w <= 0 || win_h <= 0 {
        return Ok(());
    }
    let density = Some(screen.density.load(Ordering::Relaxed)).filter(|&d| d > 0);
    let div = screen::draw_divisor(win_w, win_h, density);
    if *configured != Some((win_w, win_h, div)) {
        // Mostly half resolution: a quarter of the pixels to fill, scaled up by the compositor.
        window
            .set_buffers_geometry((win_w / div).max(1), (win_h / div).max(1), Some(HardwareBufferFormat::R8G8B8A8_UNORM))
            .map_err(|e| format!("setBuffersGeometry: {e}"))?;
        log::info!("screen: {win_w}x{win_h} window, drawn at 1/{div}");
        *configured = Some((win_w, win_h, div));
    }
    let shared = process.shared();
    let estop = process.estop();
    let lines = lines(process, shared.as_deref(), estop);
    let hint = lock(&screen.estop).show_hint(Instant::now());
    let (frame, detections) = match &shared {
        Some(s) => {
            let v = s.view();
            (v.frame.clone(), v.detections.clone())
        }
        None => (None, None),
    };
    let sim = shared.as_ref().map(|s| s.sim.snapshot());
    let mut buf = window.lock(None).map_err(|e| format!("ANativeWindow_lock: {e}"))?;
    let (w, h, stride) = (buf.width(), buf.height(), buf.stride());
    if buf.format() != HardwareBufferFormat::R8G8B8A8_UNORM && buf.format() != HardwareBufferFormat::R8G8B8X8_UNORM {
        return Err(format!("unexpected window format {:?}", buf.format()));
    }
    let bits = buf.bits() as *mut u32;
    if bits.is_null() || stride < w {
        return Err("no window buffer".into());
    }
    // SAFETY: the locked buffer holds `stride * height` 4-byte pixels (RGBA_8888) until
    // `buf` is dropped (unlockAndPost), which happens after the last use of `px`.
    let px = unsafe { std::slice::from_raw_parts_mut(bits, stride * h) };
    let mut c = Canvas { px, width: w, height: h, stride };
    let win_insets = *lock(&screen.insets);
    let geometry = Geometry::new(win_w, win_h, w as i32, h as i32, win_insets, density);
    let model = ScreenModel {
        image: frame.as_ref().map(|f| (f.as_raw().as_slice(), f.width(), f.height())),
        detections: detections.as_ref(),
        lines: &lines,
        estop,
        estop_hint: hint,
        sim: sim.as_ref(),
        insets: geometry.insets,
        px_per_dp: geometry.px_per_dp,
    };
    let layout = screen::draw(&mut c, &model);
    drop(buf);
    *lock(&screen.layout) = Some((layout, win_w, win_h));
    Ok(())
}
