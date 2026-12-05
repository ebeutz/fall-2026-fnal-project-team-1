//! The phone's back camera through NDK Camera2: YUV_420_888 frames from an AImageReader,
//! converted to an upright RGB image for the detector.
//!
//! On the Pi the OAK-D Lite streamed a fixed 640x480 colour image plus stereo depth over USB.
//! Here there is no depth, the stream size is the nearest one the phone offers to `[camera]`
//! width x height, the frame rate is held near `fps`, and the camera reopens itself (with a
//! growing pause) when Android takes it away (another app, the screen going off) or it stalls.

use super::orientation::LensGeometry;
use serde::Deserialize;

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
}

impl Default for CameraConfig {
    fn default() -> Self {
        CameraConfig { width: 640, height: 480, fps: 15 }
    }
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
}

impl CameraInfo {
    /// Horizontal field of view in degrees of the image rotated by `rotation`.
    pub fn hfov_deg(&self, rotation: u32) -> Option<f64> {
        self.lens?.hfov_deg(self.stream, rotation)
    }
}

#[cfg(target_os = "android")]
pub use self::ndk::{Camera, CameraFrame};

#[cfg(target_os = "android")]
mod ndk {
    use super::{choose_fps_range, choose_size, CameraConfig, CameraInfo};
    use crate::media::orientation::LensGeometry;
    use crate::media::yuv::{yuv420_to_rgb, Yuv420, YuvRange};
    use crate::media::{clock_ns, stamp_from_ns};
    use image::RgbImage;
    use ndk_sys::*;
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
            });
            let session = Session::open(&shared, &info)?;
            shared.set_status(format!("camera {}: {}x{} starting", info.id, info.stream.0, info.stream.1));
            log::info!(
                "camera {}: {}x{}, sensor orientation {}, fps range {:?}, lens {:?}",
                info.id,
                info.stream.0,
                info.stream.1,
                info.sensor_orientation,
                info.fps_range,
                info.lens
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

        /// One short line for the screen, e.g. "camera 0: 640x480 at 15.0 fps".
        pub fn status(&self) -> String {
            lock(&self.shared.status).clone()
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
                } else if now.duration_since(last_count.0) >= Duration::from_secs(2) {
                    let fps = (frames - last_count.1) as f64 / now.duration_since(last_count.0).as_secs_f64();
                    shared.set_status(format!(
                        "camera {}: {}x{} at {fps:.1} fps",
                        info.id, info.stream.0, info.stream.1
                    ));
                    last_count = (now, frames);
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
            let sizes: Vec<(i32, i32)> = self
                .i32s(T::ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS)
                .chunks_exact(4)
                .filter(|c| c[0] == yuv && c[3] == output)
                .map(|c| (c[1], c[2]))
                .collect();
            let stream = choose_size(&sizes, (cfg.width, cfg.height))
                .ok_or_else(|| format!("camera {id} offers no YUV_420_888 stream"))?;
            let ranges: Vec<(i32, i32)> = self
                .i32s(T::ACAMERA_CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES)
                .chunks_exact(2)
                .map(|c| (c[0], c[1]))
                .collect();
            let focal = self.f32s(T::ACAMERA_LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
            let physical = self.f32s(T::ACAMERA_SENSOR_INFO_PHYSICAL_SIZE);
            let pixels = self.i32s(T::ACAMERA_SENSOR_INFO_PIXEL_ARRAY_SIZE);
            // (xmin, ymin, width, height).
            let active = self.i32s(T::ACAMERA_SENSOR_INFO_ACTIVE_ARRAY_SIZE);
            let lens = match (focal, physical, pixels, active) {
                ([f, ..], [pw, ph, ..], [nw, nh, ..], [_, _, aw, ah, ..]) => Some(LensGeometry {
                    focal_mm: *f as f64,
                    physical_mm: (*pw as f64, *ph as f64),
                    pixel_array: (*nw as f64, *nh as f64),
                    active: (*aw as f64, *ah as f64),
                }),
                _ => None,
            };
            let continuous_af = self.u8s(T::ACAMERA_CONTROL_AF_AVAILABLE_MODES).contains(&CONTINUOUS_VIDEO);
            let realtime = acamera_metadata_enum_acamera_sensor_info_timestamp_source::ACAMERA_SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME.0 as u8;
            let boottime = self.u8s(T::ACAMERA_SENSOR_INFO_TIMESTAMP_SOURCE).first() == Some(&realtime);
            let info = CameraInfo {
                id,
                sensor_orientation: self.i32s(T::ACAMERA_SENSOR_ORIENTATION).first().copied().unwrap_or(90),
                stream,
                fps_range: choose_fps_range(&ranges, cfg.fps),
                continuous_af,
                lens,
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
        // The NDK copies these, but keep them alive for the session anyway.
        _device_cb: Box<ACameraDevice_StateCallbacks>,
        _session_cb: Box<ACameraCaptureSession_stateCallbacks>,
        _image_cb: Box<AImageReader_ImageListener>,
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
                s.configure_request(info);

                check(
                    "creating the capture session",
                    ACameraDevice_createCaptureSession(s.device, s.container, &*s._session_cb, &mut s.session),
                )?;
                let mut req = s.request;
                check(
                    "starting the repeating request",
                    ACameraCaptureSession_setRepeatingRequest(s.session, null_mut(), 1, &mut req, null_mut()),
                )?;
            }
            Ok(s)
        }

        /// Frame rate, continuous-video autofocus, auto exposure and no video stabilisation
        /// (stabilisation crops and moves the picture, which would spoil the field of view
        /// the detector measures distances with). Settings the camera rejects are skipped.
        unsafe fn configure_request(&mut self, info: &CameraInfo) {
            type T = acamera_metadata_tag;
            let r = self.request;
            let mode = acamera_metadata_enum_acamera_control_mode::ACAMERA_CONTROL_MODE_AUTO.0 as u8;
            ACaptureRequest_setEntry_u8(r, T::ACAMERA_CONTROL_MODE.0, 1, &mode);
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
                    Ok(frame) => {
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

    /// Converts one YUV_420_888 image, rotated by the current rotation.
    unsafe fn convert(shared: &Shared, image: *mut AImage) -> Result<CameraFrame, String> {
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
        let rotation = shared.rotation.load(Ordering::Relaxed);
        let (ow, oh, rgb) = yuv420_to_rgb(&src, rotation, YuvRange::Full)?;
        let rgb = RgbImage::from_raw(ow as u32, oh as u32, rgb).ok_or("RGB buffer size mismatch")?;
        let clock = if shared.boottime { libc::CLOCK_BOOTTIME } else { libc::CLOCK_MONOTONIC };
        let stamp = stamp_from_ns(ts, clock_ns(clock), Instant::now());
        Ok(CameraFrame { rgb: Arc::new(rgb), stamp, rotation })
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
}
