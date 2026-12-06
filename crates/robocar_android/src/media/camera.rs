//! The phone's back camera through NDK Camera2: YUV_420_888 frames from an AImageReader,
//! converted to an upright RGB image for the detector.
//!
//! On the Pi the OAK-D Lite streamed a fixed 640x480 colour image plus stereo depth over USB.
//! Here there is no depth, the stream size is the nearest one the phone offers to `[camera]`
//! width x height, the frame rate is held near `fps`, and the camera reopens itself (with a
//! growing pause) when Android takes it away (another app, the screen going off) or it stalls.
//!
//! Night driving, which the Pi did not know about: the camera also reports how light it is
//! (`Camera::lighting`: the picture's mean brightness, read from the Y plane before the
//! colour conversion, and the exposure time and ISO auto exposure chose, from the capture
//! results), and it lights the phone's flashlight as a headlight when the scene is dark
//! (`[camera] torch`, see `TorchPolicy`). The flash sits on the back next to the camera, so
//! it lights what the camera sees ahead.
//!
//! The exposure time is capped by the auto-exposure frame-rate range (`choose_fps_range`):
//! auto exposure never exposes longer than one frame of the range's lower end, so with
//! `fps = 15` and the fixed [15, 15] range most phones offer the longest exposure is 67 ms
//! (8 cm of travel at the navigator's 1.2 m/s). Without that cap a phone in the dark slows
//! to 7 fps or less and smears anything that moves; the darker picture that remains is
//! brightened by sensitivity (ISO) instead, which costs noise, not sharpness. The exposure
//! actually used is reported, so the driving policy can see it.

use super::orientation::LensGeometry;
use robocar_core::msgs::Lighting;
use serde::Deserialize;
use std::time::{Duration, Instant};

/// The `[camera]` table of robocar.toml.
#[derive(Deserialize, Clone, Debug, PartialEq)]
#[serde(default, deny_unknown_fields)]
pub struct CameraConfig {
    /// Wanted stream size in the sensor's own (usually landscape) orientation; the nearest
    /// size the camera offers is used.
    pub width: u32,
    pub height: u32,
    /// Frames per second handed to the detector; the camera is asked for a frame-rate range
    /// near this and extra frames are dropped before conversion.
    pub fps: u32,
    /// The phone's flashlight as a headlight: lit when the scene is dark ("auto"), always
    /// while the camera streams ("on"), or never ("off").
    pub torch: TorchMode,
    /// "auto" lights the torch once the scene is darker than `torch_on_lux` and puts it out
    /// once it is brighter than `torch_off_lux` (lux, as the camera estimates them, see
    /// `camera_lux`). The gap is wide because the torch brightens the picture it is judged
    /// by; `torch_off_lux` is taken as at least twice `torch_on_lux`.
    pub torch_on_lux: f32,
    pub torch_off_lux: f32,
}

impl Default for CameraConfig {
    fn default() -> Self {
        CameraConfig { width: 640, height: 480, fps: 15, torch: TorchMode::Auto, torch_on_lux: 5.0, torch_off_lux: 50.0 }
    }
}

/// `[camera] torch`.
#[derive(Deserialize, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum TorchMode {
    #[default]
    Auto,
    On,
    Off,
}

/// The offered size nearest to `want`, comparing width and height ratios on a log scale (so
/// 1280x960 and 320x240 are equally far from 640x480, and a different aspect ratio counts).
pub fn choose_size(available: &[(i32, i32)], want: (u32, u32)) -> Option<(u32, u32)> {
    let (ww, wh) = (want.0.max(1) as f64, want.1.max(1) as f64);
    available
        .iter()
        .filter(|(w, h)| *w > 0 && *h > 0)
        .map(|&(w, h)| {
            let cost = (w as f64 / ww).ln().abs() + (h as f64 / wh).ln().abs();
            // Of two equally distant sizes prefer the larger: more detail for small, far
            // objects, for a little more conversion work.
            (cost, -(w as i64 * h as i64), (w as u32, h as u32))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))
        .map(|c| c.2)
}

/// The sizes SCALER_AVAILABLE_STREAM_CONFIGURATIONS offers for `format` in `direction`
/// (OUTPUT, not INPUT): the entry is (format, width, height, direction) quadruples; an
/// incomplete last quadruple is ignored.
pub fn stream_sizes(configs: &[i32], format: i32, direction: i32) -> Vec<(i32, i32)> {
    configs.chunks_exact(4).filter(|c| c[0] == format && c[3] == direction).map(|c| (c[1], c[2])).collect()
}

/// CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES as (min, max) pairs.
pub fn fps_ranges(entry: &[i32]) -> Vec<(i32, i32)> {
    entry.chunks_exact(2).map(|c| (c[0], c[1])).collect()
}

/// The lens and sensor geometry from LENS_INFO_AVAILABLE_FOCAL_LENGTHS,
/// SENSOR_INFO_PHYSICAL_SIZE, SENSOR_INFO_PIXEL_ARRAY_SIZE and SENSOR_INFO_ACTIVE_ARRAY_SIZE
/// (xmin, ymin, width, height); None when one is missing or short.
pub fn lens_geometry(focal: &[f32], physical: &[f32], pixels: &[i32], active: &[i32]) -> Option<LensGeometry> {
    match (focal, physical, pixels, active) {
        ([f, ..], [pw, ph, ..], [nw, nh, ..], [_, _, aw, ah, ..]) => Some(LensGeometry {
            focal_mm: *f as f64,
            physical_mm: (*pw as f64, *ph as f64),
            pixel_array: (*nw as f64, *nh as f64),
            active: (*aw as f64, *ah as f64),
        }),
        _ => None,
    }
}

/// The auto-exposure frame-rate range for `fps`: the upper end nearest to `fps` (at or above
/// it on a tie, since extra frames are dropped), then the highest lower end, so the exposure
/// stays short on a moving car instead of slowing down in dim light.
pub fn choose_fps_range(available: &[(i32, i32)], fps: u32) -> Option<(i32, i32)> {
    let fps = fps as i64;
    available
        .iter()
        .filter(|(lo, hi)| *lo > 0 && lo <= hi)
        .min_by_key(|&&(lo, hi)| ((hi as i64 - fps).abs(), (hi as i64) < fps, -(lo as i64)))
        .copied()
}

/// What the camera's characteristics say, read once when it is first opened.
#[derive(Clone, Debug)]
pub struct CameraInfo {
    pub id: String,
    /// SENSOR_ORIENTATION: clockwise degrees the buffer must turn to be upright on a phone in
    /// its natural orientation.
    pub sensor_orientation: i32,
    /// The YUV stream size chosen, in the sensor's orientation.
    pub stream: (u32, u32),
    pub fps_range: Option<(i32, i32)>,
    /// CONTROL_AF_AVAILABLE_MODES has CONTINUOUS_VIDEO (fixed-focus cameras do not).
    pub continuous_af: bool,
    pub lens: Option<LensGeometry>,
    /// FLASH_INFO_AVAILABLE: the camera has a flash that can be lit as a torch.
    pub flash: bool,
    /// NOISE_REDUCTION_AVAILABLE_NOISE_REDUCTION_MODES has FAST.
    pub fast_noise_reduction: bool,
}

impl CameraInfo {
    /// Horizontal field of view in degrees of the image rotated by `rotation`.
    pub fn hfov_deg(&self, rotation: u32) -> Option<f64> {
        self.lens?.hfov_deg(self.stream, rotation)
    }

    /// The longest exposure auto exposure may choose (ms): one frame at the lower end of
    /// the frame-rate range.
    pub fn max_exposure_ms(&self) -> Option<f32> {
        self.fps_range.filter(|r| r.0 > 0).map(|r| 1000.0 / r.0 as f32)
    }
}

/// Pixels apart, both ways, of the samples `mean_luma` averages: 4800 of a 640x480 frame,
/// plenty for a mean and nothing next to the colour conversion.
const LUMA_STEP: usize = 8;

/// The mean brightness (0..1) of a full-range Y plane, from every LUMA_STEP-th pixel of
/// every LUMA_STEP-th row. None when the plane has no sample.
pub fn mean_luma(y: &[u8], width: usize, height: usize, row_stride: usize, pixel_stride: usize) -> Option<f32> {
    let (mut sum, mut n) = (0u64, 0u64);
    for r in (LUMA_STEP / 2..height).step_by(LUMA_STEP) {
        for c in (LUMA_STEP / 2..width).step_by(LUMA_STEP) {
            if let Some(&v) = y.get(r * row_stride + c * pixel_stride) {
                sum += v as u64;
                n += 1;
            }
        }
    }
    (n > 0).then(|| sum as f32 / n as f32 / 255.0)
}

/// Lux from brightness / (exposure ms x ISO); see `camera_lux`.
const CAMERA_LUX_K: f32 = 1.5e6;

/// A rough estimate of the light falling on the scene (lux) from what auto exposure did:
/// a scene twice as bright needs half the exposure x ISO for the same picture brightness.
/// The constant comes from the light-meter equation N²/t = L·S/12.5 for an f/1.8 phone
/// lens, a mid-grey (18 %) scene coming out at brightness 0.45, and E = πL/0.18; other
/// lenses and the phone's own processing put it out by a factor of 2 or so, which the wide
/// torch hysteresis absorbs. Unlike the ambient light sensor (on the screen side, facing
/// the sky or the car) it measures the scene ahead; unlike the brightness alone it does
/// not stay at mid-grey as auto exposure compensates. None when a value is missing.
pub fn camera_lux(brightness: f32, exposure_ms: f32, iso: i32) -> Option<f32> {
    let ok = brightness.is_finite() && exposure_ms.is_finite() && exposure_ms > 0.0 && iso > 0;
    ok.then(|| CAMERA_LUX_K * brightness.max(0.0) / (exposure_ms * iso as f32))
}

/// When a frame was exposed, from its sensor timestamp `ts_ns` and the reading `now_ns` of
/// the clock it is compared with, taken with `now`. With a REALTIME timestamp source
/// (`same_clock`: CLOCK_BOOTTIME on both sides) its age is real however large: a frame
/// that comes out of the camera late is late, and the governor counts its age (`stamp_from_ns`,
/// for clocks that may not match, took one over a second old for "now": the oldest frames
/// were handed on as the freshest). With an unknown source an age over a second, or one in
/// the future, is a clock mismatch: "now". Never later than `now`.
#[cfg_attr(not(target_os = "android"), allow(dead_code))]
pub(crate) fn frame_stamp(ts_ns: i64, now_ns: i64, now: Instant, same_clock: bool) -> Instant {
    let age = now_ns.saturating_sub(ts_ns);
    if !same_clock || age <= 0 {
        return super::stamp_from_ns(ts_ns, now_ns, now);
    }
    let age = Duration::from_nanos(age as u64);
    // Older than this process's clock can say (the phone slept since): as old as it can.
    now.checked_sub(age).or_else(|| now.checked_sub(Duration::from_secs(10))).unwrap_or(now)
}

/// Readings older than this are not reported (the camera stalled or is reopening).
const METER_MAX_AGE: Duration = Duration::from_secs(1);
/// The ambient light the app last handed in counts for this long.
const AMBIENT_MAX_AGE: Duration = Duration::from_secs(5);

/// What the camera knows about the light: written by the image and capture-result
/// callbacks, read by the app and the torch policy.
#[cfg_attr(not(target_os = "android"), allow(dead_code))]
#[derive(Clone, Debug, Default)]
pub(crate) struct Meter {
    brightness: Option<(f32, Instant)>,
    /// From the latest capture result: exposure (ms), ISO.
    exposure: Option<(Option<f32>, Option<i32>, Instant)>,
    /// FLASH_STATE of the latest capture result says the flash is lit; None when the camera
    /// does not report it.
    flash_lit: Option<(bool, Instant)>,
    /// The repeating request asks for the torch.
    torch_asked: bool,
    ambient: Option<(f32, Instant)>,
}

#[cfg_attr(not(target_os = "android"), allow(dead_code))]
impl Meter {
    pub(crate) fn on_frame(&mut self, brightness: Option<f32>, at: Instant) {
        self.brightness = brightness.filter(|b| b.is_finite()).map(|b| (b, at));
    }

    pub(crate) fn on_result(&mut self, exposure_ms: Option<f32>, iso: Option<i32>, flash_lit: Option<bool>, at: Instant) {
        self.exposure = Some((exposure_ms.filter(|e| e.is_finite() && *e > 0.0), iso.filter(|i| *i > 0), at));
        self.flash_lit = flash_lit.map(|l| (l, at));
    }

    pub(crate) fn set_torch_asked(&mut self, on: bool) {
        self.torch_asked = on;
    }

    pub(crate) fn set_ambient(&mut self, lux: Option<f32>, at: Instant) {
        self.ambient = lux.filter(|l| l.is_finite()).map(|l| (l, at));
    }

    fn fresh<T: Copy>(v: Option<(T, Instant)>, now: Instant, max: Duration) -> Option<T> {
        v.filter(|(_, at)| now.saturating_duration_since(*at) <= max).map(|(v, _)| v)
    }

    fn brightness(&self, now: Instant) -> Option<f32> {
        Self::fresh(self.brightness, now, METER_MAX_AGE)
    }

    fn exposure(&self, now: Instant) -> (Option<f32>, Option<i32>) {
        self.exposure.filter(|e| now.saturating_duration_since(e.2) <= METER_MAX_AGE).map_or((None, None), |e| (e.0, e.1))
    }

    pub(crate) fn camera_lux(&self, now: Instant) -> Option<f32> {
        let (exposure_ms, iso) = self.exposure(now);
        camera_lux(self.brightness(now)?, exposure_ms?, iso?)
    }

    pub(crate) fn ambient_lux(&self, now: Instant) -> Option<f32> {
        Self::fresh(self.ambient, now, AMBIENT_MAX_AGE)
    }

    /// The torch is lit: as the capture results say, else as the request asks.
    pub(crate) fn torch(&self, now: Instant) -> bool {
        Self::fresh(self.flash_lit, now, METER_MAX_AGE).unwrap_or(self.torch_asked)
    }

    pub(crate) fn lighting(&self, ambient_lux: Option<f32>, now: Instant) -> Lighting {
        let (exposure_ms, iso) = self.exposure(now);
        Lighting { stamp: now, ambient_lux, image_brightness: self.brightness(now), exposure_ms, iso, torch: self.torch(now) }
    }
}

/// The lighting while there is no camera (not open yet, no permission): only the ambient
/// light sensor's reading.
pub fn lighting_without_camera(ambient_lux: Option<f32>, now: Instant) -> Lighting {
    Meter::default().lighting(ambient_lux, now)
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
const TORCH_MAX_OFF: Duration = Duration::from_secs(60);

/// `[camera] torch = "auto"`: when to light the phone's flashlight as a headlight.
///
/// It lights once the camera's scene estimate (`camera_lux`, or the ambient light sensor's
/// lux when the camera does not report its exposure) stays under `torch_on_lux`, unless the
/// ambient sensor reads over `torch_off_lux`. It goes out once the camera's estimate or the
/// ambient sensor stays over `torch_off_lux`. The two conditions never hold together, and
/// the ambient sensor (on the screen side) does not see the torch, so the torch cannot
/// switch itself off by its own light except right in front of something bright; the
/// delays and least times above bound that blinking, more so each time. With no readings
/// it stays as it is.
/// The torch draws about a watt and warms the phone next to the camera; it is lit only
/// while the camera streams (closing the camera puts it out), and Android may dim or put
/// it out when the phone is hot, which the capture results then report.
#[cfg_attr(not(target_os = "android"), allow(dead_code))]
#[derive(Clone, Debug)]
pub(crate) struct TorchPolicy {
    mode: TorchMode,
    on_lux: f32,
    off_lux: f32,
    lit: bool,
    /// When it last switched.
    changed: Option<Instant>,
    /// Since when the readings ask for a switch.
    pending: Option<Instant>,
    /// Times in a row the torch went out soon after lighting.
    quick_outs: u32,
}

#[cfg_attr(not(target_os = "android"), allow(dead_code))]
impl TorchPolicy {
    pub(crate) fn new(cfg: &CameraConfig) -> TorchPolicy {
        let on_lux = cfg.torch_on_lux.max(0.0);
        TorchPolicy { mode: cfg.torch, on_lux, off_lux: cfg.torch_off_lux.max(on_lux * 2.0), lit: cfg.torch == TorchMode::On, changed: None, pending: None, quick_outs: 0 }
    }

    pub(crate) fn lit(&self) -> bool {
        self.lit
    }

    /// Folds in the latest readings and says whether the torch should be lit.
    pub(crate) fn update(&mut self, camera_lux: Option<f32>, ambient_lux: Option<f32>, now: Instant) -> bool {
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

#[cfg(target_os = "android")]
pub use self::ndk::{Camera, CameraFrame};

#[cfg(target_os = "android")]
mod ndk {
    use super::{choose_fps_range, choose_size, fps_ranges, frame_stamp, lens_geometry, mean_luma, stream_sizes, CameraConfig, CameraInfo, Meter, TorchPolicy};
    use crate::media::yuv::{yuv420_to_rgb, Yuv420, YuvRange};
    use crate::media::clock_ns;
    use image::RgbImage;
    use ndk_sys::*;
    use robocar_core::msgs::Lighting;
    use std::ffi::{c_void, CStr, CString};
    use std::ptr::null_mut;
    use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
    use std::sync::{Arc, Condvar, Mutex, MutexGuard};
    use std::thread::JoinHandle;
    use std::time::{Duration, Instant};

    // ndk-sys declares the Camera2 functions but only links libandroid and libmediandk.
    #[link(name = "camera2ndk")]
    extern "C" {}

    /// A frame older than this is not handed out: the camera has stalled.
    const STALE: Duration = Duration::from_secs(1);
    /// No frame for this long after opening (or since the last one) means reopen.
    const STALL: Duration = Duration::from_secs(3);
    const FIRST_RETRY: Duration = Duration::from_secs(1);
    const MAX_RETRY: Duration = Duration::from_secs(8);
    const CONTINUOUS_VIDEO: u8 =
        acamera_metadata_enum_acamera_control_af_mode::ACAMERA_CONTROL_AF_MODE_CONTINUOUS_VIDEO.0 as u8;
    const FAST_NOISE_REDUCTION: u8 =
        acamera_metadata_enum_acamera_noise_reduction_mode::ACAMERA_NOISE_REDUCTION_MODE_FAST.0 as u8;
    /// Images the reader may hold: one being converted, one arriving, one spare.
    const MAX_IMAGES: i32 = 3;

    /// One upright camera picture.
    #[derive(Clone)]
    pub struct CameraFrame {
        pub rgb: Arc<RgbImage>,
        /// When the sensor exposed it (start of exposure, as Camera2 reports).
        pub stamp: Instant,
        /// The clockwise rotation that was applied to the camera buffer.
        pub rotation: u32,
    }

    struct Slot {
        frame: Option<CameraFrame>,
        /// When the last frame arrived (for stall detection), by this process's clock.
        arrived: Option<Instant>,
    }

    /// What the image callback may touch, behind one lock so closing can wait for a
    /// conversion in progress.
    struct ReaderGate {
        /// The reader the callback may use; null while (re)opening or closing.
        reader: usize,
        last_convert: Option<Instant>,
    }

    /// State shared with the NDK callbacks and the watchdog thread.
    struct Shared {
        rotation: AtomicU32,
        broken: AtomicBool,
        stop: AtomicBool,
        min_interval: Duration,
        /// Camera timestamps are CLOCK_BOOTTIME (REALTIME source) or else roughly
        /// CLOCK_MONOTONIC.
        boottime: bool,
        gate: Mutex<ReaderGate>,
        slot: Mutex<Slot>,
        new_frame: Condvar,
        status: Mutex<String>,
        /// The light as the camera measures it (see `Camera::lighting`).
        meter: Mutex<Meter>,
        /// Decided on the watchdog thread, which owns the session and applies it.
        torch: Mutex<TorchPolicy>,
    }

    fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
        m.lock().unwrap_or_else(|e| e.into_inner())
    }

    impl Shared {
        fn set_status(&self, s: String) {
            *lock(&self.status) = s;
        }
    }

    /// The back camera, streaming. Frames are converted on the image reader's own thread; a
    /// watchdog thread reopens the camera after a disconnect, an error or a stall.
    pub struct Camera {
        shared: Arc<Shared>,
        info: CameraInfo,
        watchdog: Option<JoinHandle<()>>,
    }

    impl Camera {
        /// Opens the first back camera and starts streaming. Fails when there is no back
        /// camera, no CAMERA permission or no usable YUV stream; once open, later failures
        /// are retried in the background.
        pub fn open(cfg: CameraConfig) -> Result<Camera, String> {
            let mgr = Manager::new()?;
            let (info, boottime) = mgr.find_back_camera(&cfg)?;
            drop(mgr);
            let shared = Arc::new(Shared {
                rotation: AtomicU32::new(0),
                broken: AtomicBool::new(false),
                stop: AtomicBool::new(false),
                // Accept frames a quarter early so a camera running at exactly `fps` is not
                // halved by jitter.
                min_interval: Duration::from_secs_f64(0.75 / cfg.fps.max(1) as f64),
                boottime,
                gate: Mutex::new(ReaderGate { reader: 0, last_convert: None }),
                slot: Mutex::new(Slot { frame: None, arrived: None }),
                new_frame: Condvar::new(),
                status: Mutex::new(String::new()),
                meter: Mutex::new(Meter::default()),
                torch: Mutex::new(TorchPolicy::new(&cfg)),
            });
            let session = Session::open(&shared, &info)?;
            shared.set_status(format!("camera {}: {}x{} starting", info.id, info.stream.0, info.stream.1));
            log::info!(
                "camera {}: {}x{}, sensor orientation {}, fps range {:?} (exposure at most {:?} ms), lens {:?}, flash {}, torch {:?}",
                info.id,
                info.stream.0,
                info.stream.1,
                info.sensor_orientation,
                info.fps_range,
                info.max_exposure_ms(),
                info.lens,
                info.flash,
                cfg.torch
            );
            let (s, i) = (shared.clone(), info.clone());
            let watchdog = std::thread::Builder::new()
                .name("camera-watchdog".into())
                .spawn(move || watchdog(s, i, session))
                .map_err(|e| format!("cannot start the camera watchdog: {e}"))?;
            Ok(Camera { shared, info, watchdog: Some(watchdog) })
        }

        /// Characteristics read when the camera was opened.
        pub fn info(&self) -> &CameraInfo {
            &self.info
        }

        /// SENSOR_ORIENTATION, for `Sensors::image_rotation`.
        pub fn sensor_orientation(&self) -> i32 {
            self.info.sensor_orientation
        }

        /// The clockwise rotation (0, 90, 180, 270) applied to frames converted from now on.
        pub fn set_rotation(&self, rotation: u32) {
            self.shared.rotation.store(rotation % 360 / 90 * 90, Ordering::Relaxed);
        }

        /// The newest frame, or None when there is none from the last second (not started
        /// yet, stalled, reopening). The same frame is returned until a newer one arrives:
        /// compare stamps, or use `wait_newer`.
        pub fn latest(&self) -> Option<CameraFrame> {
            let slot = lock(&self.shared.slot);
            fresh(&slot)
        }

        /// Waits up to `timeout` for a frame newer than `after` (any fresh frame if None).
        pub fn wait_newer(&self, after: Option<Instant>, timeout: Duration) -> Option<CameraFrame> {
            let deadline = Instant::now() + timeout;
            let mut slot = lock(&self.shared.slot);
            loop {
                if let Some(f) = fresh(&slot) {
                    if after.is_none_or(|a| f.stamp > a) {
                        return Some(f);
                    }
                }
                let left = deadline.checked_duration_since(Instant::now())?;
                slot = self.shared.new_frame.wait_timeout(slot, left).unwrap_or_else(|e| e.into_inner()).0;
            }
        }

        /// Horizontal field of view in degrees of frames rotated by `rotation`.
        pub fn hfov_deg(&self, rotation: u32) -> Option<f64> {
            self.info.hfov_deg(rotation)
        }

        /// One short line for the screen, e.g. "camera 0: 640x480 at 15.0 fps, torch on".
        pub fn status(&self) -> String {
            lock(&self.shared.status).clone()
        }

        /// How light it is: the camera's picture brightness, exposure, ISO and torch, with
        /// `ambient_lux` (the ambient light sensor's, `LightSensor::ambient_lux`) passed
        /// through. The camera also keeps `ambient_lux` for its torch policy, so call this
        /// regularly (every detector frame, or at least once a second); without it the
        /// torch goes by the camera alone. Cheap: one short lock.
        pub fn lighting(&self, ambient_lux: Option<f32>, now: Instant) -> Lighting {
            let mut meter = lock(&self.shared.meter);
            meter.set_ambient(ambient_lux, now);
            meter.lighting(ambient_lux, now)
        }

        /// Stops streaming and releases the camera (the same as dropping it).
        pub fn close(self) {}
    }

    impl Drop for Camera {
        fn drop(&mut self) {
            self.shared.stop.store(true, Ordering::Relaxed);
            if let Some(t) = self.watchdog.take() {
                t.thread().unpark();
                let _ = t.join();
            }
            lock(&self.shared.slot).frame = None;
        }
    }

    fn fresh(slot: &Slot) -> Option<CameraFrame> {
        let arrived = slot.arrived?;
        if arrived.elapsed() > STALE {
            return None;
        }
        slot.frame.clone()
    }

    /// Keeps the camera streaming: closes it on an error, a disconnect or a stall and
    /// reopens it after a pause that doubles up to MAX_RETRY while opening keeps failing.
    fn watchdog(shared: Arc<Shared>, info: CameraInfo, first: Session) {
        let mut session = Some(first);
        let mut opened = Instant::now();
        let mut retry = FIRST_RETRY;
        let mut retry_at = Instant::now();
        let mut last_count = (Instant::now(), FRAMES.load(Ordering::Relaxed));
        while !shared.stop.load(Ordering::Relaxed) {
            std::thread::park_timeout(Duration::from_millis(250));
            if shared.stop.load(Ordering::Relaxed) {
                break;
            }
            let now = Instant::now();
            if session.is_some() {
                let arrived = lock(&shared.slot).arrived.filter(|a| *a >= opened);
                let since = arrived.unwrap_or(opened);
                if arrived.is_some() {
                    // Streaming again: the next failure starts the pauses afresh.
                    retry = FIRST_RETRY;
                }
                let frames = FRAMES.load(Ordering::Relaxed);
                let broken = shared.broken.load(Ordering::Relaxed);
                if broken || now.duration_since(since) > STALL {
                    let why = if broken { "error or disconnected" } else { "no frames" };
                    log::warn!("camera {}: {why}; reopening in {retry:?}", info.id);
                    shared.set_status(format!("camera {}: {why}, reopening", info.id));
                    session = None; // closes
                    retry_at = now + retry;
                    if arrived.is_none() {
                        // Opens but never streams (e.g. in the background): back off too.
                        retry = (retry * 2).min(MAX_RETRY);
                    }
                } else {
                    if let Some(s) = session.as_mut() {
                        tick_torch(&shared, &info, s, now);
                    }
                    if now.duration_since(last_count.0) >= Duration::from_secs(2) {
                        let fps = (frames - last_count.1) as f64 / now.duration_since(last_count.0).as_secs_f64();
                        let torch = if lock(&shared.meter).torch(now) { ", torch on" } else { "" };
                        shared.set_status(format!(
                            "camera {}: {}x{} at {fps:.1} fps{torch}",
                            info.id, info.stream.0, info.stream.1
                        ));
                        last_count = (now, frames);
                    }
                }
            } else if now >= retry_at {
                shared.broken.store(false, Ordering::Relaxed);
                match Session::open(&shared, &info) {
                    Ok(s) => {
                        log::info!("camera {}: reopened", info.id);
                        session = Some(s);
                        opened = Instant::now();
                        last_count = (opened, FRAMES.load(Ordering::Relaxed));
                    }
                    Err(e) => {
                        retry = (retry * 2).min(MAX_RETRY);
                        log::warn!("camera {}: {e}; retrying in {retry:?}", info.id);
                        shared.set_status(format!("camera {}: {e}", info.id));
                        retry_at = now + retry;
                    }
                }
            }
        }
        drop(session);
    }

    /// Lights or puts out the torch as the policy says. Runs on the watchdog thread, which
    /// owns the session, so the request is never changed while the camera closes or
    /// reopens (a reopened session starts with the policy's current choice).
    fn tick_torch(shared: &Shared, info: &CameraInfo, session: &mut Session, now: Instant) {
        let (camera_lux, ambient_lux) = {
            let m = lock(&shared.meter);
            (m.camera_lux(now), m.ambient_lux(now))
        };
        let want = lock(&shared.torch).update(camera_lux, ambient_lux, now) && info.flash;
        if want == session.torch {
            return;
        }
        let lux = |l: Option<f32>| l.map_or("?".to_string(), |l| format!("{l:.1}"));
        // SAFETY: the session is open and owned by this thread.
        match unsafe { session.set_torch(want) } {
            Ok(()) => log::info!(
                "camera {}: torch {} (scene about {} lux, ambient {} lux)",
                info.id,
                if want { "on" } else { "off" },
                lux(camera_lux),
                lux(ambient_lux)
            ),
            // Not retried until the camera reopens: a session that refuses a new request
            // is usually about to report an error anyway.
            Err(e) => log::warn!("camera {}: torch: {e}", info.id),
        }
    }

    fn check(what: &str, status: camera_status_t) -> Result<(), String> {
        if status == camera_status_t::ACAMERA_OK {
            Ok(())
        } else {
            Err(format!("{what} failed (camera status {})", status.0))
        }
    }

    fn check_media(what: &str, status: media_status_t) -> Result<(), String> {
        if status == media_status_t::AMEDIA_OK {
            Ok(())
        } else {
            Err(format!("{what} failed (media status {})", status.0))
        }
    }

    struct Manager(*mut ACameraManager);

    impl Manager {
        fn new() -> Result<Manager, String> {
            // SAFETY: plain constructor; freed in Drop.
            let m = unsafe { ACameraManager_create() };
            if m.is_null() {
                return Err("ACameraManager_create failed".into());
            }
            Ok(Manager(m))
        }

        /// The first back-facing camera and what is needed to stream from it, plus whether
        /// its timestamps are CLOCK_BOOTTIME.
        fn find_back_camera(&self, cfg: &CameraConfig) -> Result<(CameraInfo, bool), String> {
            // SAFETY: the id list and each metadata object are freed before returning; the
            // entries are only read while their metadata is alive.
            unsafe {
                let mut list: *mut ACameraIdList = null_mut();
                check("listing cameras", ACameraManager_getCameraIdList(self.0, &mut list))?;
                let ids: Vec<CString> = if list.is_null() {
                    Vec::new()
                } else {
                    let l = &*list;
                    let ids = (0..l.numCameras.max(0) as usize)
                        .map(|i| CStr::from_ptr(*l.cameraIds.add(i)).to_owned())
                        .collect();
                    ACameraManager_deleteCameraIdList(list);
                    ids
                };
                for id in &ids {
                    let mut meta: *mut ACameraMetadata = null_mut();
                    if ACameraManager_getCameraCharacteristics(self.0, id.as_ptr(), &mut meta)
                        != camera_status_t::ACAMERA_OK
                        || meta.is_null()
                    {
                        continue;
                    }
                    let meta = Metadata(meta);
                    let back = acamera_metadata_enum_acamera_lens_facing::ACAMERA_LENS_FACING_BACK.0 as u8;
                    if meta.u8s(acamera_metadata_tag::ACAMERA_LENS_FACING).first() != Some(&back) {
                        continue;
                    }
                    return meta.info(id, cfg);
                }
                Err(format!("no back camera among {} cameras", ids.len()))
            }
        }
    }

    impl Drop for Manager {
        fn drop(&mut self) {
            // SAFETY: created by ACameraManager_create; devices opened through it are closed
            // first (Session drops its device before its manager).
            unsafe { ACameraManager_delete(self.0) }
        }
    }

    struct Metadata(*mut ACameraMetadata);

    impl Drop for Metadata {
        fn drop(&mut self) {
            // SAFETY: owned characteristics from getCameraCharacteristics.
            unsafe { ACameraMetadata_free(self.0) }
        }
    }

    impl Metadata {
        /// The entry's values when it exists and has the expected type.
        fn entry<T>(&self, tag: acamera_metadata_tag, ty: u32, ptr: impl Fn(&ACameraMetadata_const_entry) -> *const T) -> &[T] {
            // SAFETY: a zeroed entry is valid; the data pointer stays valid while the
            // metadata lives, and `count` values of the checked type are there.
            unsafe {
                let mut e: ACameraMetadata_const_entry = std::mem::zeroed();
                if ACameraMetadata_getConstEntry(self.0, tag.0, &mut e) != camera_status_t::ACAMERA_OK
                    || e.type_ as u32 != ty
                    || e.count == 0
                {
                    return &[];
                }
                let p = ptr(&e);
                if p.is_null() {
                    return &[];
                }
                std::slice::from_raw_parts(p, e.count as usize)
            }
        }

        fn u8s(&self, tag: acamera_metadata_tag) -> &[u8] {
            self.entry(tag, ACAMERA_TYPE_BYTE, |e| unsafe { e.data.u8_ })
        }

        fn i32s(&self, tag: acamera_metadata_tag) -> &[i32] {
            self.entry(tag, ACAMERA_TYPE_INT32, |e| unsafe { e.data.i32_ })
        }

        fn f32s(&self, tag: acamera_metadata_tag) -> &[f32] {
            self.entry(tag, ACAMERA_TYPE_FLOAT, |e| unsafe { e.data.f })
        }

        fn info(&self, id: &CStr, cfg: &CameraConfig) -> Result<(CameraInfo, bool), String> {
            type T = acamera_metadata_tag;
            let id = id.to_string_lossy().into_owned();
            let yuv = AIMAGE_FORMATS::AIMAGE_FORMAT_YUV_420_888.0 as i32;
            let output =
                acamera_metadata_enum_acamera_scaler_available_stream_configurations::ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_OUTPUT.0 as i32;
            // (format, width, height, input?) quadruples.
            let sizes = stream_sizes(self.i32s(T::ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS), yuv, output);
            let stream = choose_size(&sizes, (cfg.width, cfg.height))
                .ok_or_else(|| format!("camera {id} offers no YUV_420_888 stream"))?;
            let ranges = fps_ranges(self.i32s(T::ACAMERA_CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES));
            let lens = lens_geometry(
                self.f32s(T::ACAMERA_LENS_INFO_AVAILABLE_FOCAL_LENGTHS),
                self.f32s(T::ACAMERA_SENSOR_INFO_PHYSICAL_SIZE),
                self.i32s(T::ACAMERA_SENSOR_INFO_PIXEL_ARRAY_SIZE),
                self.i32s(T::ACAMERA_SENSOR_INFO_ACTIVE_ARRAY_SIZE),
            );
            let continuous_af = self.u8s(T::ACAMERA_CONTROL_AF_AVAILABLE_MODES).contains(&CONTINUOUS_VIDEO);
            let flash_true = acamera_metadata_enum_acamera_flash_info_available::ACAMERA_FLASH_INFO_AVAILABLE_TRUE.0 as u8;
            let flash = self.u8s(T::ACAMERA_FLASH_INFO_AVAILABLE).first() == Some(&flash_true);
            let fast_noise_reduction =
                self.u8s(T::ACAMERA_NOISE_REDUCTION_AVAILABLE_NOISE_REDUCTION_MODES).contains(&FAST_NOISE_REDUCTION);
            let realtime = acamera_metadata_enum_acamera_sensor_info_timestamp_source::ACAMERA_SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME.0 as u8;
            let boottime = self.u8s(T::ACAMERA_SENSOR_INFO_TIMESTAMP_SOURCE).first() == Some(&realtime);
            let info = CameraInfo {
                id,
                sensor_orientation: self.i32s(T::ACAMERA_SENSOR_ORIENTATION).first().copied().unwrap_or(90),
                stream,
                fps_range: choose_fps_range(&ranges, cfg.fps),
                continuous_af,
                lens,
                flash,
                fast_noise_reduction,
            };
            Ok((info, boottime))
        }
    }

    /// One open camera session and everything it needs, freed in the order the NDK samples
    /// use. Owned by one thread at a time.
    struct Session {
        shared: Arc<Shared>,
        manager: Option<Manager>,
        reader: *mut AImageReader,
        device: *mut ACameraDevice,
        output: *mut ACaptureSessionOutput,
        container: *mut ACaptureSessionOutputContainer,
        target: *mut ACameraOutputTarget,
        request: *mut ACaptureRequest,
        session: *mut ACameraCaptureSession,
        /// The repeating request asks for the torch.
        torch: bool,
        // The NDK copies these, but keep them alive for the session anyway.
        _device_cb: Box<ACameraDevice_StateCallbacks>,
        _session_cb: Box<ACameraCaptureSession_stateCallbacks>,
        _image_cb: Box<AImageReader_ImageListener>,
        capture_cb: Box<ACameraCaptureSession_captureCallbacks>,
    }

    // SAFETY: the NDK objects are thread-safe handles; a Session is used by one thread at a
    // time (opened on the caller's thread, then moved into the watchdog).
    unsafe impl Send for Session {}

    /// Frames converted so far (all cameras), for the frame-rate figure on the screen.
    static FRAMES: AtomicU64 = AtomicU64::new(0);

    impl Session {
        fn open(shared: &Arc<Shared>, info: &CameraInfo) -> Result<Session, String> {
            let ctx = Arc::as_ptr(shared) as *mut c_void;
            let mut s = Session {
                shared: shared.clone(),
                manager: Some(Manager::new()?),
                reader: null_mut(),
                device: null_mut(),
                output: null_mut(),
                container: null_mut(),
                target: null_mut(),
                request: null_mut(),
                session: null_mut(),
                torch: false,
                _device_cb: Box::new(ACameraDevice_StateCallbacks {
                    context: ctx,
                    onDisconnected: Some(on_disconnected),
                    onError: Some(on_error),
                }),
                _session_cb: Box::new(ACameraCaptureSession_stateCallbacks {
                    context: null_mut(),
                    onClosed: Some(on_session_state),
                    onReady: Some(on_session_state),
                    onActive: Some(on_session_state),
                }),
                _image_cb: Box::new(AImageReader_ImageListener { context: ctx, onImageAvailable: Some(on_image) }),
                // Only the completed results are used; the others are no-ops rather than
                // null, which not every Android version accepts.
                capture_cb: Box::new(ACameraCaptureSession_captureCallbacks {
                    context: ctx,
                    onCaptureStarted: Some(on_capture_started),
                    onCaptureProgressed: Some(on_capture_result_ignored),
                    onCaptureCompleted: Some(on_capture_completed),
                    onCaptureFailed: Some(on_capture_failed),
                    onCaptureSequenceCompleted: Some(on_sequence_completed),
                    onCaptureSequenceAborted: Some(on_sequence_aborted),
                    onCaptureBufferLost: Some(on_buffer_lost),
                }),
            };
            // SAFETY: each NDK object is checked before use and recorded in `s`, whose Drop
            // frees whatever was created if a later step fails. `ctx` points at `shared`,
            // which outlives every callback: the Session holds a clone and its Drop closes
            // the device and deletes the reader (after which no callback runs) first.
            unsafe {
                let yuv = AIMAGE_FORMATS::AIMAGE_FORMAT_YUV_420_888.0 as i32;
                let (w, h) = (info.stream.0 as i32, info.stream.1 as i32);
                check_media("AImageReader_new", AImageReader_new(w, h, yuv, MAX_IMAGES, &mut s.reader))?;
                let mut window: *mut ANativeWindow = null_mut();
                check_media("AImageReader_getWindow", AImageReader_getWindow(s.reader, &mut window))?;
                lock(&shared.gate).reader = s.reader as usize;
                check_media("AImageReader_setImageListener", AImageReader_setImageListener(s.reader, &mut *s._image_cb))?;

                let id = CString::new(info.id.clone()).map_err(|e| e.to_string())?;
                let mgr = s.manager.as_ref().map_or(null_mut(), |m| m.0);
                check("opening the camera", ACameraManager_openCamera(mgr, id.as_ptr(), &mut *s._device_cb, &mut s.device))?;

                check("ACaptureSessionOutput_create", ACaptureSessionOutput_create(window, &mut s.output))?;
                check("ACaptureSessionOutputContainer_create", ACaptureSessionOutputContainer_create(&mut s.container))?;
                check("ACaptureSessionOutputContainer_add", ACaptureSessionOutputContainer_add(s.container, s.output))?;
                check("ACameraOutputTarget_create", ACameraOutputTarget_create(window, &mut s.target))?;

                // RECORD keeps a steady frame rate; PREVIEW is the fallback every camera has.
                if ACameraDevice_createCaptureRequest(s.device, ACameraDevice_request_template::TEMPLATE_RECORD, &mut s.request)
                    != camera_status_t::ACAMERA_OK
                    || s.request.is_null()
                {
                    s.request = null_mut();
                    check(
                        "creating a capture request",
                        ACameraDevice_createCaptureRequest(s.device, ACameraDevice_request_template::TEMPLATE_PREVIEW, &mut s.request),
                    )?;
                }
                check("ACaptureRequest_addTarget", ACaptureRequest_addTarget(s.request, s.target))?;
                let torch = lock(&shared.torch).lit() && info.flash;
                s.configure_request(info, torch);

                check(
                    "creating the capture session",
                    ACameraDevice_createCaptureSession(s.device, s.container, &*s._session_cb, &mut s.session),
                )?;
                let mut req = s.request;
                check(
                    "starting the repeating request",
                    ACameraCaptureSession_setRepeatingRequest(s.session, &mut *s.capture_cb, 1, &mut req, null_mut()),
                )?;
                s.torch = torch;
                lock(&shared.meter).set_torch_asked(torch);
            }
            Ok(s)
        }

        /// Lights or puts out the torch by replacing the repeating request with the same one
        /// but its flash mode. Camera2 finishes the frames in flight with the old request and
        /// carries on with the new one, so no frame is dropped (auto exposure then takes a
        /// few frames to settle to the new light).
        unsafe fn set_torch(&mut self, on: bool) -> Result<(), String> {
            type T = acamera_metadata_tag;
            self.torch = on;
            lock(&self.shared.meter).set_torch_asked(on);
            let mode = flash_mode(on);
            check("setting the flash mode", ACaptureRequest_setEntry_u8(self.request, T::ACAMERA_FLASH_MODE.0, 1, &mode))?;
            let mut req = self.request;
            check(
                "updating the repeating request",
                ACameraCaptureSession_setRepeatingRequest(self.session, &mut *self.capture_cb, 1, &mut req, null_mut()),
            )
        }

        /// Frame rate, continuous-video autofocus, auto exposure and no video stabilisation
        /// (stabilisation crops and moves the picture, which would spoil the field of view
        /// the detector measures distances with). Settings the camera rejects are skipped.
        /// For the dark: plain auto exposure (the torch needs AE_MODE_ON, not an auto-flash
        /// mode, which would fire the flash for stills), the torch as asked, and FAST noise
        /// reduction, which cleans up high-ISO pictures without slowing the frame rate
        /// (HIGH_QUALITY may).
        unsafe fn configure_request(&mut self, info: &CameraInfo, torch: bool) {
            type T = acamera_metadata_tag;
            let r = self.request;
            let mode = acamera_metadata_enum_acamera_control_mode::ACAMERA_CONTROL_MODE_AUTO.0 as u8;
            ACaptureRequest_setEntry_u8(r, T::ACAMERA_CONTROL_MODE.0, 1, &mode);
            let ae = acamera_metadata_enum_acamera_control_ae_mode::ACAMERA_CONTROL_AE_MODE_ON.0 as u8;
            ACaptureRequest_setEntry_u8(r, T::ACAMERA_CONTROL_AE_MODE.0, 1, &ae);
            if info.flash {
                ACaptureRequest_setEntry_u8(r, T::ACAMERA_FLASH_MODE.0, 1, &flash_mode(torch));
            }
            if info.fast_noise_reduction {
                ACaptureRequest_setEntry_u8(r, T::ACAMERA_NOISE_REDUCTION_MODE.0, 1, &FAST_NOISE_REDUCTION);
            }
            if let Some((lo, hi)) = info.fps_range {
                let range = [lo, hi];
                ACaptureRequest_setEntry_i32(r, T::ACAMERA_CONTROL_AE_TARGET_FPS_RANGE.0, 2, range.as_ptr());
            }
            if info.continuous_af {
                ACaptureRequest_setEntry_u8(r, T::ACAMERA_CONTROL_AF_MODE.0, 1, &CONTINUOUS_VIDEO);
            }
            let off = acamera_metadata_enum_acamera_control_video_stabilization_mode::ACAMERA_CONTROL_VIDEO_STABILIZATION_MODE_OFF.0 as u8;
            ACaptureRequest_setEntry_u8(r, T::ACAMERA_CONTROL_VIDEO_STABILIZATION_MODE.0, 1, &off);
        }
    }

    fn flash_mode(torch: bool) -> u8 {
        let m = if torch {
            acamera_metadata_enum_acamera_flash_mode::ACAMERA_FLASH_MODE_TORCH
        } else {
            acamera_metadata_enum_acamera_flash_mode::ACAMERA_FLASH_MODE_OFF
        };
        m.0 as u8
    }

    impl Drop for Session {
        fn drop(&mut self) {
            // SAFETY: frees only what was created, once, in the NDK samples' order; the
            // reader is deleted only after the gate stops the image callback from using it.
            unsafe {
                if !self.session.is_null() {
                    ACameraCaptureSession_stopRepeating(self.session);
                    ACameraCaptureSession_close(self.session);
                }
                if !self.request.is_null() {
                    if !self.target.is_null() {
                        ACaptureRequest_removeTarget(self.request, self.target);
                    }
                    ACaptureRequest_free(self.request);
                }
                if !self.target.is_null() {
                    ACameraOutputTarget_free(self.target);
                }
                if !self.container.is_null() {
                    if !self.output.is_null() {
                        ACaptureSessionOutputContainer_remove(self.container, self.output);
                    }
                    ACaptureSessionOutputContainer_free(self.container);
                }
                if !self.output.is_null() {
                    ACaptureSessionOutput_free(self.output);
                }
                if !self.device.is_null() {
                    ACameraDevice_close(self.device);
                }
                if !self.reader.is_null() {
                    {
                        let mut gate = lock(&self.shared.gate);
                        if gate.reader == self.reader as usize {
                            gate.reader = 0;
                        }
                    }
                    AImageReader_setImageListener(self.reader, null_mut());
                    AImageReader_delete(self.reader);
                }
            }
            // The manager goes last, after its device is closed.
            self.manager = None;
            // Closing the camera put the torch out.
            lock(&self.shared.meter).set_torch_asked(false);
        }
    }

    unsafe extern "C" fn on_disconnected(ctx: *mut c_void, _device: *mut ACameraDevice) {
        let shared = &*(ctx as *const Shared);
        shared.broken.store(true, Ordering::Relaxed);
    }

    unsafe extern "C" fn on_error(ctx: *mut c_void, _device: *mut ACameraDevice, error: i32) {
        let shared = &*(ctx as *const Shared);
        shared.broken.store(true, Ordering::Relaxed);
        shared.set_status(format!("camera error {error}"));
    }

    unsafe extern "C" fn on_session_state(_ctx: *mut c_void, _session: *mut ACameraCaptureSession) {}

    /// One entry of a capture result, when it is there with the expected type.
    unsafe fn result_entry(result: *const ACameraMetadata, tag: acamera_metadata_tag, ty: u32) -> Option<ACameraMetadata_const_entry> {
        let mut e: ACameraMetadata_const_entry = std::mem::zeroed();
        let ok = ACameraMetadata_getConstEntry(result, tag.0, &mut e) == camera_status_t::ACAMERA_OK;
        (ok && e.type_ as u32 == ty && e.count > 0).then_some(e)
    }

    /// Every frame's result: the exposure time, the sensitivity and the flash state auto
    /// exposure used, for `Camera::lighting` and the torch policy.
    unsafe extern "C" fn on_capture_completed(
        ctx: *mut c_void,
        _session: *mut ACameraCaptureSession,
        _request: *mut ACaptureRequest,
        result: *const ACameraMetadata,
    ) {
        let shared = &*(ctx as *const Shared);
        // A panic must not unwind into the NDK.
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            if result.is_null() {
                return;
            }
            type T = acamera_metadata_tag;
            // SAFETY: each entry's data holds `count` (> 0) values of the checked type and
            // stays valid while the result does, i.e. during this callback.
            let exposure_ms = result_entry(result, T::ACAMERA_SENSOR_EXPOSURE_TIME, ACAMERA_TYPE_INT64)
                .and_then(|e| e.data.i64_.as_ref().copied())
                .map(|ns| ns as f32 / 1e6);
            let iso = result_entry(result, T::ACAMERA_SENSOR_SENSITIVITY, ACAMERA_TYPE_INT32).and_then(|e| e.data.i32_.as_ref().copied());
            let flash = result_entry(result, T::ACAMERA_FLASH_STATE, ACAMERA_TYPE_BYTE).and_then(|e| e.data.u8_.as_ref().copied()).map(|s| {
                type F = acamera_metadata_enum_acamera_flash_state;
                s == F::ACAMERA_FLASH_STATE_FIRED.0 as u8 || s == F::ACAMERA_FLASH_STATE_PARTIAL.0 as u8
            });
            lock(&shared.meter).on_result(exposure_ms, iso, flash, Instant::now());
        }));
    }

    unsafe extern "C" fn on_capture_started(_: *mut c_void, _: *mut ACameraCaptureSession, _: *const ACaptureRequest, _: i64) {}
    unsafe extern "C" fn on_capture_result_ignored(_: *mut c_void, _: *mut ACameraCaptureSession, _: *mut ACaptureRequest, _: *const ACameraMetadata) {}
    unsafe extern "C" fn on_capture_failed(_: *mut c_void, _: *mut ACameraCaptureSession, _: *mut ACaptureRequest, _: *mut ACameraCaptureFailure) {}
    unsafe extern "C" fn on_sequence_completed(_: *mut c_void, _: *mut ACameraCaptureSession, _: i32, _: i64) {}
    unsafe extern "C" fn on_sequence_aborted(_: *mut c_void, _: *mut ACameraCaptureSession, _: i32) {}
    unsafe extern "C" fn on_buffer_lost(_: *mut c_void, _: *mut ACameraCaptureSession, _: *mut ACaptureRequest, _: *mut ACameraWindowType, _: i64) {}

    /// Runs on the reader's own thread for every new image: takes the newest one, and when a
    /// frame is due converts it to an upright RGB image.
    unsafe extern "C" fn on_image(ctx: *mut c_void, reader: *mut AImageReader) {
        let shared = &*(ctx as *const Shared);
        // A panic must not unwind into the NDK.
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let mut gate = lock(&shared.gate);
            if gate.reader != reader as usize {
                return;
            }
            let mut image: *mut AImage = null_mut();
            if AImageReader_acquireLatestImage(reader, &mut image) != media_status_t::AMEDIA_OK || image.is_null() {
                return;
            }
            let now = Instant::now();
            if gate.last_convert.is_none_or(|t| now.duration_since(t) >= shared.min_interval) {
                match convert(shared, image) {
                    Ok((frame, brightness)) => {
                        lock(&shared.meter).on_frame(brightness, now);
                        gate.last_convert = Some(now);
                        FRAMES.fetch_add(1, Ordering::Relaxed);
                        let mut slot = lock(&shared.slot);
                        slot.frame = Some(frame);
                        slot.arrived = Some(now);
                        shared.new_frame.notify_all();
                    }
                    Err(e) => log::warn!("camera frame: {e}"),
                }
            }
            AImage_delete(image);
        }));
    }

    /// Converts one YUV_420_888 image, rotated by the current rotation, and measures its
    /// mean brightness on the Y plane on the way.
    unsafe fn convert(shared: &Shared, image: *mut AImage) -> Result<(CameraFrame, Option<f32>), String> {
        let (mut w, mut h, mut ts) = (0i32, 0i32, 0i64);
        check_media("AImage_getWidth", AImage_getWidth(image, &mut w))?;
        check_media("AImage_getHeight", AImage_getHeight(image, &mut h))?;
        AImage_getTimestamp(image, &mut ts);
        let plane = |i: i32| -> Result<(&[u8], usize, usize), String> {
            let (mut data, mut len, mut row, mut pix) = (null_mut::<u8>(), 0i32, 0i32, 0i32);
            check_media("AImage_getPlaneData", AImage_getPlaneData(image, i, &mut data, &mut len))?;
            check_media("AImage_getPlaneRowStride", AImage_getPlaneRowStride(image, i, &mut row))?;
            check_media("AImage_getPlanePixelStride", AImage_getPlanePixelStride(image, i, &mut pix))?;
            if data.is_null() || len <= 0 || row <= 0 || pix <= 0 {
                return Err(format!("plane {i} is empty"));
            }
            // SAFETY: the plane stays valid until AImage_delete, after this conversion.
            Ok((std::slice::from_raw_parts(data as *const u8, len as usize), row as usize, pix as usize))
        };
        let (y, y_row, y_pix) = plane(0)?;
        let (u, uv_row, uv_pix) = plane(1)?;
        let (v, _, _) = plane(2)?;
        let src = Yuv420 {
            width: w as usize,
            height: h as usize,
            y,
            y_row_stride: y_row,
            y_pixel_stride: y_pix,
            u,
            v,
            uv_row_stride: uv_row,
            uv_pixel_stride: uv_pix,
        };
        let brightness = mean_luma(y, w as usize, h as usize, y_row, y_pix);
        let rotation = shared.rotation.load(Ordering::Relaxed);
        let (ow, oh, rgb) = yuv420_to_rgb(&src, rotation, YuvRange::Full)?;
        let rgb = RgbImage::from_raw(ow as u32, oh as u32, rgb).ok_or("RGB buffer size mismatch")?;
        let clock = if shared.boottime { libc::CLOCK_BOOTTIME } else { libc::CLOCK_MONOTONIC };
        let stamp = frame_stamp(ts, clock_ns(clock), Instant::now(), shared.boottime);
        Ok((CameraFrame { rgb: Arc::new(rgb), stamp, rotation }, brightness))
    }

    // The app shares the camera between its threads.
    const _: fn() = || {
        fn is<T: Send + Sync>() {}
        is::<Camera>();
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_defaults_and_unknown_keys() {
        let c: CameraConfig = toml::from_str("").unwrap();
        assert_eq!(c, CameraConfig::default());
        let c: CameraConfig = toml::from_str("width = 1280\nheight = 720").unwrap();
        assert_eq!((c.width, c.height, c.fps), (1280, 720, 15));
        assert!(toml::from_str::<CameraConfig>("widht = 1").is_err());
    }

    #[test]
    fn torch_keys() {
        let c = CameraConfig::default();
        assert_eq!((c.torch, c.torch_on_lux, c.torch_off_lux), (TorchMode::Auto, 5.0, 50.0));
        let c: CameraConfig = toml::from_str("torch = \"off\"\ntorch_on_lux = 2.5\ntorch_off_lux = 20").unwrap();
        assert_eq!((c.torch, c.torch_on_lux, c.torch_off_lux), (TorchMode::Off, 2.5, 20.0));
        let c: CameraConfig = toml::from_str("torch = \"on\"").unwrap();
        assert_eq!(c.torch, TorchMode::On);
        assert!(toml::from_str::<CameraConfig>("torch = \"sometimes\"").is_err());
        assert!(toml::from_str::<CameraConfig>("torch = true").is_err());
    }

    #[test]
    fn brightness_from_the_y_plane() {
        // 64x16, row stride 80 (padding), pixel stride 1: left half black, right half white,
        // the padding 255 (which must not count).
        let (w, h, row) = (64, 16, 80);
        let mut y = vec![255u8; row * h];
        for r in 0..h {
            y[r * row..r * row + w / 2].fill(0);
        }
        assert_eq!(mean_luma(&y, w, h, row, 1), Some(0.5));
        // A pixel stride of 2 (an interleaved plane) reads every other byte.
        let y2: Vec<u8> = y.iter().flat_map(|&v| [v, 77]).collect();
        assert_eq!(mean_luma(&y2, w, h, row * 2, 2), Some(0.5));
        assert_eq!(mean_luma(&[128; 640 * 480], 640, 480, 640, 1), Some(128.0 / 255.0));
        // A short buffer counts only the samples it has; none at all is None.
        assert_eq!(mean_luma(&[200; 64 * 4 + 10], 64, 16, 64, 1), Some(200.0 / 255.0));
        assert_eq!(mean_luma(&[], 64, 16, 64, 1), None);
        assert_eq!(mean_luma(&[9; 9], 3, 3, 3, 1), None);
    }

    #[test]
    fn scene_light_from_exposure() {
        // Daylight: 1 ms at ISO 50 for a mid-grey picture: thousands of lux.
        let day = camera_lux(0.45, 1.0, 50).unwrap();
        assert!((5_000.0..50_000.0).contains(&day), "{day}");
        // A lit street: the exposure cap (67 ms) and ISO 3200 for a dim picture: about a lux.
        let street = camera_lux(0.2, 66.7, 3200).unwrap();
        assert!((0.3..5.0).contains(&street), "{street}");
        // Same exposure, darker picture: darker scene.
        assert!(camera_lux(0.05, 66.7, 3200).unwrap() < street);
        assert_eq!(camera_lux(0.5, 0.0, 100), None);
        assert_eq!(camera_lux(0.5, 10.0, 0), None);
        assert_eq!(camera_lux(f32::NAN, 10.0, 100), None);
    }

    #[test]
    fn lighting_reports_fresh_readings_only() {
        let t = Instant::now();
        let mut m = Meter::default();
        let l = m.lighting(Some(3.0), t);
        assert_eq!((l.ambient_lux, l.image_brightness, l.exposure_ms, l.iso, l.torch), (Some(3.0), None, None, None, false));
        m.on_frame(Some(0.3), t);
        m.on_result(Some(33.0), Some(800), None, t);
        m.set_torch_asked(true);
        let l = m.lighting(None, t + Duration::from_millis(500));
        assert_eq!((l.image_brightness, l.exposure_ms, l.iso, l.torch), (Some(0.3), Some(33.0), Some(800), true));
        assert_eq!(l.stamp, t + Duration::from_millis(500));
        assert!(m.camera_lux(t).is_some());
        // The flash state in the results wins over what was asked (a hot phone puts it out).
        m.on_result(Some(33.0), Some(800), Some(false), t);
        assert!(!m.torch(t));
        // A stalled camera reports nothing, and the request's torch again.
        let late = t + Duration::from_secs(2);
        let l = m.lighting(None, late);
        assert_eq!((l.image_brightness, l.exposure_ms, l.iso, l.torch), (None, None, None, true));
        assert_eq!(m.camera_lux(late), None);
        // Ambient light the app handed in counts for a while.
        m.set_ambient(Some(12.0), t);
        assert_eq!(m.ambient_lux(t + Duration::from_secs(4)), Some(12.0));
        assert_eq!(m.ambient_lux(t + Duration::from_secs(6)), None);
        assert_eq!(lighting_without_camera(Some(1.0), t).ambient_lux, Some(1.0));
        assert_eq!(lighting_without_camera(None, t).image_brightness, None);
    }

    fn auto() -> TorchPolicy {
        TorchPolicy::new(&CameraConfig::default())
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
        let on = CameraConfig { torch: TorchMode::On, ..CameraConfig::default() };
        let mut p = TorchPolicy::new(&on);
        assert!(p.lit());
        assert!(hold(&mut p, &mut t, 20.0, Some(10_000.0), Some(10_000.0)));
        let off = CameraConfig { torch: TorchMode::Off, ..CameraConfig::default() };
        let mut p = TorchPolicy::new(&off);
        assert!(!hold(&mut p, &mut t, 20.0, Some(0.0), Some(0.0)));
        // Thresholds too close together are widened.
        let close = CameraConfig { torch_on_lux: 10.0, torch_off_lux: 11.0, ..CameraConfig::default() };
        let mut p = TorchPolicy::new(&close);
        assert!(hold(&mut p, &mut t, 3.0, Some(5.0), None));
        assert!(hold(&mut p, &mut t, 20.0, Some(15.0), None));
        assert!(!hold(&mut p, &mut t, 6.0, Some(25.0), None));
    }

    #[test]
    fn longest_exposure_from_the_fps_range() {
        let info = |r| CameraInfo {
            id: "0".into(),
            sensor_orientation: 90,
            stream: (640, 480),
            fps_range: r,
            continuous_af: true,
            lens: None,
            flash: true,
            fast_noise_reduction: true,
        };
        assert_eq!(info(Some((15, 15))).max_exposure_ms(), Some(1000.0 / 15.0));
        assert_eq!(info(Some((7, 30))).max_exposure_ms(), Some(1000.0 / 7.0));
        assert_eq!(info(None).max_exposure_ms(), None);
    }

    #[test]
    fn nearest_size() {
        let sizes = [(4032, 3024), (1920, 1080), (1280, 720), (800, 600), (640, 480), (320, 240), (176, 144)];
        assert_eq!(choose_size(&sizes, (640, 480)), Some((640, 480)));
        // No exact match: keep the aspect ratio rather than the pixel count.
        let sizes = [(1920, 1080), (1280, 720), (720, 480), (1024, 768), (352, 288)];
        assert_eq!(choose_size(&sizes, (640, 480)), Some((720, 480)));
        let sizes = [(1920, 1080), (1280, 960), (320, 240)];
        assert_eq!(choose_size(&sizes, (640, 480)), Some((1280, 960)));
        assert_eq!(choose_size(&[], (640, 480)), None);
    }

    #[test]
    fn fps_range() {
        let ranges = [(15, 15), (7, 30), (15, 30), (30, 30), (24, 24)];
        assert_eq!(choose_fps_range(&ranges, 15), Some((15, 15)));
        assert_eq!(choose_fps_range(&ranges, 30), Some((30, 30)));
        let ranges = [(7, 30), (15, 30), (30, 30)];
        assert_eq!(choose_fps_range(&ranges, 15), Some((30, 30)));
        let ranges = [(10, 10), (5, 20), (20, 20)];
        assert_eq!(choose_fps_range(&ranges, 15), Some((20, 20)));
        assert_eq!(choose_fps_range(&[], 15), None);
    }

    #[test]
    fn stream_configurations_as_the_camera_lists_them() {
        const YUV: i32 = 0x23;
        const JPEG: i32 = 0x100;
        const OUTPUT: i32 = 0;
        const INPUT: i32 = 1;
        let configs = [YUV, 640, 480, OUTPUT, JPEG, 4032, 3024, OUTPUT, YUV, 4032, 3024, INPUT, YUV, 1280, 720, OUTPUT, YUV, 99];
        assert_eq!(stream_sizes(&configs, YUV, OUTPUT), vec![(640, 480), (1280, 720)]);
        assert_eq!(stream_sizes(&configs, YUV, INPUT), vec![(4032, 3024)]);
        assert!(stream_sizes(&[], YUV, OUTPUT).is_empty());
        assert!(stream_sizes(&[YUV, 640, 480], YUV, OUTPUT).is_empty(), "incomplete");
        // No YUV output at all: the camera cannot be used (choose_size gives None).
        assert_eq!(choose_size(&stream_sizes(&[JPEG, 640, 480, OUTPUT], YUV, OUTPUT), (640, 480)), None);
        assert_eq!(fps_ranges(&[15, 15, 7, 30, 99]), vec![(15, 15), (7, 30)]);
        assert!(fps_ranges(&[]).is_empty());
    }

    #[test]
    fn lens_from_the_characteristics() {
        let l = lens_geometry(&[4.38, 6.0], &[5.6, 4.2], &[4000, 3000], &[8, 8, 3984, 2984]).unwrap();
        assert_eq!(l.active, (3984.0, 2984.0));
        assert!((l.focal_mm - 4.38).abs() < 1e-6, "the first focal length");
        assert!(l.hfov_deg((640, 480), 0).is_some());
        // Any entry missing or short: no geometry (and no field of view, so the detector
        // uses its configured one).
        assert!(lens_geometry(&[], &[5.6, 4.2], &[4000, 3000], &[0, 0, 4000, 3000]).is_none());
        assert!(lens_geometry(&[4.4], &[5.6], &[4000, 3000], &[0, 0, 4000, 3000]).is_none());
        assert!(lens_geometry(&[4.4], &[5.6, 4.2], &[4000], &[0, 0, 4000, 3000]).is_none());
        assert!(lens_geometry(&[4.4], &[5.6, 4.2], &[4000, 3000], &[0, 0, 4000]).is_none());
        // Present but zero: a geometry without a field of view.
        let z = lens_geometry(&[0.0], &[5.6, 4.2], &[4000, 3000], &[0, 0, 4000, 3000]).unwrap();
        assert_eq!(z.hfov_deg((640, 480), 0), None);
        let info = CameraInfo { id: "0".into(), sensor_orientation: 90, stream: (640, 480), fps_range: None, continuous_af: false, lens: None, flash: false, fast_noise_reduction: false };
        assert_eq!(info.hfov_deg(90), None);
    }

    #[test]
    fn sizes_in_every_odd_case() {
        // Nonsense sizes are skipped; a single size is taken whatever it is.
        assert_eq!(choose_size(&[(0, 480), (-640, 480), (640, 0)], (640, 480)), None);
        assert_eq!(choose_size(&[(0, 0), (4032, 3024)], (640, 480)), Some((4032, 3024)));
        // An exact match wins, also among many.
        let many: Vec<(i32, i32)> = (1..200).map(|i| (i * 16, i * 12)).collect();
        assert_eq!(choose_size(&many, (640, 480)), Some((640, 480)));
        // 0 x 0 asked for (a config of zeros): the smallest.
        assert_eq!(choose_size(&[(320, 240), (176, 144), (640, 480)], (0, 0)), Some((176, 144)));
        // Asked in portrait: sizes are in the sensor's landscape orientation, so the
        // nearest by both ratios is taken (there is no portrait size to find).
        assert_eq!(choose_size(&[(640, 480), (480, 480), (1280, 720)], (480, 640)), Some((480, 480)));
        // Huge.
        assert_eq!(choose_size(&[(640, 480), (8000, 6000)], (u32::MAX, u32::MAX)), Some((8000, 6000)));
        // Equally far: the larger.
        assert_eq!(choose_size(&[(320, 240), (1280, 960)], (640, 480)), Some((1280, 960)));
        assert_eq!(choose_size(&[(1280, 960), (320, 240)], (640, 480)), Some((1280, 960)));
    }

    #[test]
    fn fps_ranges_in_every_odd_case() {
        // Inverted, zero and negative ranges are skipped.
        assert_eq!(choose_fps_range(&[(30, 15), (0, 30), (-5, 15)], 15), None);
        assert_eq!(choose_fps_range(&[(30, 15), (10, 15)], 15), Some((10, 15)));
        // 0 fps asked: the lowest upper end.
        assert_eq!(choose_fps_range(&[(15, 30), (7, 7), (30, 30)], 0), Some((7, 7)));
        // Far above anything: the highest.
        assert_eq!(choose_fps_range(&[(15, 30), (30, 60), (60, 60)], 240), Some((60, 60)));
        // Equally near above and below: above (extra frames are dropped).
        assert_eq!(choose_fps_range(&[(10, 10), (20, 20)], 15), Some((20, 20)));
        // Same upper end: the highest lower end (short exposures in dim light).
        assert_eq!(choose_fps_range(&[(7, 15), (15, 15), (10, 15)], 15), Some((15, 15)));
        let info = |r| CameraInfo { id: "0".into(), sensor_orientation: 90, stream: (640, 480), fps_range: r, continuous_af: false, lens: None, flash: false, fast_noise_reduction: false };
        assert_eq!(info(Some((0, 30))).max_exposure_ms(), None);
    }

    #[test]
    fn torch_thresholds_that_make_no_sense() {
        let mut t = Instant::now();
        // NaN or negative thresholds: auto never lights in the dark ...
        for on in [f32::NAN, -5.0] {
            let cfg = CameraConfig { torch_on_lux: on, torch_off_lux: f32::NAN, ..CameraConfig::default() };
            let mut p = TorchPolicy::new(&cfg);
            assert!(!hold(&mut p, &mut t, 10.0, Some(0.0), Some(0.0)), "{on}");
        }
        // ... an off threshold below the on one is widened to twice it.
        let cfg = CameraConfig { torch_on_lux: 10.0, torch_off_lux: 1.0, ..CameraConfig::default() };
        let mut p = TorchPolicy::new(&cfg);
        assert!(hold(&mut p, &mut t, 2.5, Some(5.0), None));
        assert!(hold(&mut p, &mut t, 20.0, Some(19.0), None), "under 2 x 10 lux it stays lit");
        assert!(!hold(&mut p, &mut t, 6.0, Some(21.0), None));
        // Readings that are not numbers keep it as it is (the meter filters them, the
        // policy must not light on them either).
        let mut p = auto();
        assert!(!hold(&mut p, &mut t, 10.0, Some(f32::NAN), Some(f32::NAN)));
    }

    #[test]
    fn meter_ignores_nonsense() {
        let t = Instant::now();
        let mut m = Meter::default();
        m.on_frame(Some(f32::NAN), t);
        m.on_result(Some(-1.0), Some(-100), None, t);
        m.set_ambient(Some(f32::INFINITY), t);
        let l = m.lighting(None, t);
        assert_eq!((l.image_brightness, l.exposure_ms, l.iso), (None, None, None));
        assert_eq!(m.ambient_lux(t), None);
        assert_eq!(m.camera_lux(t), None);
        m.on_result(Some(f32::NAN), Some(0), Some(true), t);
        assert!(m.torch(t), "the flash state alone");
        // Readings from "the future" (another thread's clock) count as fresh.
        m.on_frame(Some(0.5), t + Duration::from_millis(10));
        assert_eq!(m.lighting(None, t).image_brightness, Some(0.5));
        assert_eq!(mean_luma(&[255; 100], 10, 10, 10, 0), Some(1.0), "pixel stride 0 reads the row start");
        assert_eq!(mean_luma(&[255; 100], 0, 10, 10, 1), None);
    }

    /// A frame that comes out of the camera late keeps its age when its timestamp is on the
    /// phone's own clock (REALTIME source): one 1.5 s old used to be stamped "now", and the
    /// governor drove on a picture that old as if it had just been taken. With an unknown
    /// source a large age is a clock mismatch, as before.
    #[test]
    fn late_frames_keep_their_age_on_the_phones_clock() {
        let now = Instant::now() + Duration::from_secs(100);
        let s = 1_000_000_000i64;
        for age_ms in [0i64, 30, 999, 1000, 1500, 5000, 60_000] {
            let ts = 500 * s - age_ms * 1_000_000;
            assert_eq!(frame_stamp(ts, 500 * s, now, true), now - Duration::from_millis(age_ms as u64), "{age_ms} ms");
            let unknown = frame_stamp(ts, 500 * s, now, false);
            let want = if age_ms < 1000 { now - Duration::from_millis(age_ms as u64) } else { now };
            assert_eq!(unknown, want, "{age_ms} ms, unknown source");
        }
        // From the future (jitter between the clocks): now, either way.
        assert_eq!(frame_stamp(500 * s + 5_000_000, 500 * s, now, true), now);
        assert_eq!(frame_stamp(500 * s + 5_000_000, 500 * s, now, false), now);
        // Older than this process's clock reaches (the phone slept since): old, not new.
        let early = Instant::now();
        let stamp = frame_stamp(0, i64::MAX, early, true);
        assert!(stamp <= early);
        assert!(early.checked_sub(Duration::from_secs(10)).is_none_or(|t| stamp <= t), "{:?}", early - stamp);
        assert!(frame_stamp(i64::MIN, i64::MAX, now, true) <= now - Duration::from_secs(10));
    }

    /// What the camera's auto exposure does in light `lux` (the torch's included): the
    /// exposure (ms, at most `max_ms`) and ISO (100..3200) that bring the picture to mid
    /// grey, and the picture's brightness once both have run out.
    fn auto_exposure(lux: f32, max_ms: f32) -> (f32, f32, i32) {
        let product = CAMERA_LUX_K * 0.45 / lux.max(1e-6);
        let exposure = (product / 100.0).min(max_ms);
        let iso = (product / exposure).clamp(100.0, 3200.0);
        let brightness = (lux * exposure * iso / CAMERA_LUX_K).min(0.45);
        (brightness, exposure, iso as i32)
    }

    /// Dusk to night and back over 20 minutes each way, the light flickering by 15 % every
    /// reading (street lamps, the car's own shadow), the camera at 15 fps (exposures up to
    /// 67 ms) and the torch adding 20 lux to the scene ahead once lit: the camera's meter,
    /// the torch policy and robocar_core's light classes together, as the app runs them.
    /// The torch lights once and goes out once (no flicker at either threshold), the class
    /// goes day → dusk → night and back one step at a time, and it is never "too dark"
    /// while the torch is lit; without a flash the night does get too dark.
    #[test]
    fn a_night_falls_and_ends_with_the_torch_and_the_light_classes() {
        use robocar_core::config::Config;
        use robocar_core::control::Control;
        let run = |flash: bool| {
            let t0 = Instant::now();
            let dir = std::env::temp_dir().join(format!("robocar_android_night_{}_{flash}", std::process::id()));
            let mut car = Control::new(Config::default(), dir, t0);
            let mut policy = auto();
            let mut meter = Meter::default();
            let mut seed = 12345u64;
            let (mut switches, mut classes) = (Vec::new(), Vec::<&'static str>::new());
            let mut lit = false;
            let (mut dark_while_lit, mut max_exposure) = (false, 0f32);
            let steps = 2 * 20 * 60 * 4;
            for k in 0..steps {
                let t = t0 + Duration::from_millis(250 * k as u64);
                // 2000 lux down to 0.05 lux and back up, on a log scale.
                let x = 1.0 - (2.0 * k as f64 / steps as f64 - 1.0).abs();
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                let flicker = 1.0 + 0.15 * (((seed >> 33) as f64 / (1u64 << 31) as f64) * 2.0 - 1.0);
                let scene = (10f64.powf(3.3 - x * 4.6) * flicker) as f32;
                let torch = lit && flash;
                let (brightness, exposure, iso) = auto_exposure(scene + if torch { 20.0 } else { 0.0 }, 1000.0 / 15.0);
                max_exposure = max_exposure.max(exposure);
                meter.on_frame(Some(brightness), t);
                meter.on_result(Some(exposure), Some(iso), Some(torch), t);
                let now_lit = policy.update(meter.camera_lux(t), None, t);
                if now_lit != lit {
                    switches.push((k, now_lit));
                    lit = now_lit;
                }
                car.on_lighting(&meter.lighting(None, t));
                let class = car.light(t).map_or("unknown", |c| c.name());
                if classes.last() != Some(&class) {
                    classes.push(class);
                }
                dark_while_lit |= torch && class == "too dark";
            }
            (switches, classes, dark_while_lit, max_exposure)
        };
        let (switches, classes, dark_while_lit, max_exposure) = run(true);
        assert_eq!(switches.iter().map(|s| s.1).collect::<Vec<_>>(), [true, false], "{switches:?}");
        assert_eq!(classes, ["day", "dusk", "night", "dusk", "day"]);
        assert!(!dark_while_lit);
        assert!(max_exposure <= 66.7, "{max_exposure}");
        // No flash: the torch is asked for but lights nothing, and the night gets too dark.
        let (_, classes, _, _) = run(false);
        assert_eq!(classes, ["day", "dusk", "night", "too dark", "night", "dusk", "day"]);
        // The governor's limit for the blur (README: "about 1 m/s at 33 ms"); at 15 fps the
        // longest exposure is 67 ms, which halves it.
        let speed = |exposure_ms: f32| {
            let t0 = Instant::now();
            let dir = std::env::temp_dir().join(format!("robocar_android_blur_{}", std::process::id()));
            let mut car = Control::new(Config::default(), dir, t0);
            let pad = robocar_core::msgs::Gamepad { connected: true, lb: true, rb: true, left_y: 1.0, ..Default::default() };
            let mut v = None;
            for k in 0..20 {
                let t = t0 + Duration::from_millis(50 * k);
                car.on_lighting(&Lighting { stamp: t, ambient_lux: None, image_brightness: Some(0.3), exposure_ms: Some(exposure_ms), iso: Some(1600), torch: false });
                car.on_detections(&robocar_core::msgs::Detections { stamp: t, width: 640, height: 480, inference_ms: 50.0, objects: Vec::new() }, t);
                car.on_gamepad(pad, t);
                v = car.tick(t).map(|c| c.speed);
            }
            v.unwrap()
        };
        assert!((speed(33.0) - 0.97).abs() < 0.02, "{}", speed(33.0));
        assert!((speed(1000.0 / 15.0) - 0.48).abs() < 0.02, "{}", speed(1000.0 / 15.0));
    }
}
