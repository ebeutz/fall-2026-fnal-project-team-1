//! The Android framework services that have no NDK API, reached through JNI from Rust
//! (there is no Java code in the app): permissions, the app's folders, the VESC and the lidar on USB,
//! the GNSS receiver, text-to-speech and the list of input devices.
//!
//! Every call goes through [`with_env`]: the calling thread is attached to the VM (and
//! stays attached), and a Java exception thrown by any call is caught, cleared and
//! returned as an error string, so an exception never reaches the VM uncaught and never
//! crashes the app. Long-lived Java objects are kept as global references
//! (`jni::refs::Global`, released when dropped).
//!
//! The descriptor parsing and the usbfs I/O are plain Rust and are tested on any machine.

pub mod gnss;
pub mod tts;
pub mod usb_access;
pub mod usb_desc;
pub mod usb_serial;
#[cfg(any(target_os = "linux", target_os = "android"))]
pub mod usbfs;

#[cfg(target_os = "android")]
pub mod dirs;
#[cfg(target_os = "android")]
pub mod input_devices;
#[cfg(target_os = "android")]
pub mod permissions;
#[cfg(target_os = "android")]
pub mod ui;
#[cfg(target_os = "android")]
pub mod usb;

#[cfg(target_os = "android")]
pub use android::*;

#[cfg(target_os = "android")]
mod android {
    use ::jni::errors::Error;
    use ::jni::objects::{JObject, JString};
    use ::jni::refs::Global;
    use ::jni::vm::JavaVM;
    use ::jni::{jni_sig, jni_str, Env, JValue};
    use std::sync::OnceLock;

    pub type JResult<T> = Result<T, Error>;

    /// The application's Context (not the Activity's: it outlives a re-created activity).
    static APP_CONTEXT: OnceLock<Global<JObject<'static>>> = OnceLock::new();

    /// A JNI error as text; a caught Java exception as "ClassName: message".
    pub fn describe(e: Error) -> String {
        match e {
            Error::CaughtJavaException { name, msg, .. } => format!("{name}: {msg}"),
            // The app's own errors (see `fail`).
            Error::ParseFailed(msg) => msg,
            other => other.to_string(),
        }
    }

    /// An error of the app's own inside a JNI closure ("the device has no serial port").
    pub fn fail(msg: &str) -> Error {
        Error::ParseFailed(msg.to_string())
    }

    /// Run `f` with this thread attached to the VM. A Java exception left by `f` is caught
    /// and cleared and comes back as the error.
    pub fn with_env<T>(f: impl FnOnce(&mut Env) -> JResult<T>) -> Result<T, String> {
        let vm = JavaVM::singleton().map_err(describe)?;
        vm.attach_current_thread(f).map_err(describe)
    }

    /// Turn the result of one call into `Ok` or an error string, catching and clearing a
    /// pending Java exception, so the code can go on making calls.
    pub fn caught<T>(env: &mut Env, r: JResult<T>) -> Result<T, String> {
        match r {
            Ok(v) => Ok(v),
            Err(e) => {
                if env.exception_check() {
                    match env.exception_catch() {
                        Err(caught) => return Err(describe(caught)),
                        Ok(()) => env.exception_clear(),
                    }
                }
                Err(describe(e))
            }
        }
    }

    /// Remember the application context. Called once from `android_main` with the activity.
    pub fn init_app_context(activity: *mut std::ffi::c_void) -> Result<(), String> {
        if APP_CONTEXT.get().is_some() {
            return Ok(());
        }
        with_env(|env| {
            // SAFETY: android-activity's activity pointer is a valid global reference for as
            // long as the AndroidApp lives (it does during this call); JObject does not
            // delete it when dropped.
            let activity = unsafe { JObject::from_raw(env, activity as ::jni::sys::jobject) };
            let ctx = env.call_method(&activity, jni_str!("getApplicationContext"), jni_sig!("()Landroid/content/Context;"), &[])?.l()?;
            let global = env.new_global_ref(&ctx)?;
            let _ = APP_CONTEXT.set(global);
            Ok(())
        })
    }

    /// The application context (after [`init_app_context`]).
    pub fn app_context() -> Result<&'static Global<JObject<'static>>, String> {
        APP_CONTEXT.get().ok_or_else(|| "no application context yet".to_string())
    }

    /// A Java String (possibly null) as a Rust String ("" for null).
    pub fn to_string(env: &mut Env, obj: JObject) -> JResult<String> {
        if obj.is_null() {
            return Ok(String::new());
        }
        let s: JString = env.cast_local::<JString>(obj)?;
        s.try_to_string(env)
    }

    /// `Build.VERSION.SDK_INT`.
    pub fn sdk_int(env: &mut Env) -> JResult<i32> {
        env.get_static_field(jni_str!("android/os/Build$VERSION"), jni_str!("SDK_INT"), jni_sig!("I"))?.i()
    }

    /// `context.getSystemService(name)` (null if there is no such service).
    pub fn system_service<'local>(env: &mut Env<'local>, ctx: &JObject, name: &str) -> JResult<JObject<'local>> {
        let name = env.new_string(name)?;
        env.call_method(ctx, jni_str!("getSystemService"), jni_sig!("(Ljava/lang/String;)Ljava/lang/Object;"), &[JValue::Object(&name)])?.l()
    }

    /// `PendingIntent.FLAG_MUTABLE` (API 31).
    pub const FLAG_MUTABLE: i32 = 0x0200_0000;
    /// `PendingIntent.FLAG_IMMUTABLE` (API 23).
    pub const FLAG_IMMUTABLE: i32 = 0x0400_0000;
    /// `PendingIntent.FLAG_UPDATE_CURRENT`.
    pub const FLAG_UPDATE_CURRENT: i32 = 0x0800_0000;

    /// A broadcast PendingIntent for `action`, made explicit with `setPackage(<own
    /// package>)`: nothing receives it (the app has no Java code), it only exists because
    /// the USB and location services take one.
    ///
    /// Android 12 (API 31) wants every PendingIntent to say FLAG_MUTABLE or FLAG_IMMUTABLE,
    /// and Android 14 refuses a mutable one whose intent is implicit, hence setPackage.
    /// FLAG_MUTABLE only exists from API 31 (before that every PendingIntent was mutable),
    /// so it is only passed there.
    pub fn broadcast_intent<'local>(
        env: &mut Env<'local>,
        ctx: &JObject,
        action: &str,
        request_code: i32,
        mutable: bool,
    ) -> JResult<JObject<'local>> {
        let action = env.new_string(action)?;
        let intent = env.new_object(jni_str!("android/content/Intent"), jni_sig!("(Ljava/lang/String;)V"), &[JValue::Object(&action)])?;
        let package = env.call_method(ctx, jni_str!("getPackageName"), jni_sig!("()Ljava/lang/String;"), &[])?.l()?;
        env.call_method(&intent, jni_str!("setPackage"), jni_sig!("(Ljava/lang/String;)Landroid/content/Intent;"), &[JValue::Object(&package)])?;
        let mut flags = FLAG_UPDATE_CURRENT;
        if mutable {
            if sdk_int(env)? >= 31 {
                flags |= FLAG_MUTABLE;
            }
        } else {
            flags |= FLAG_IMMUTABLE;
        }
        env.call_static_method(
            jni_str!("android/app/PendingIntent"),
            jni_str!("getBroadcast"),
            jni_sig!("(Landroid/content/Context;ILandroid/content/Intent;I)Landroid/app/PendingIntent;"),
            &[JValue::Object(ctx), JValue::Int(request_code), JValue::Object(&intent), JValue::Int(flags)],
        )?
        .l()
    }

    /// `file.getAbsolutePath()` of a java.io.File (None for null).
    pub fn file_path(env: &mut Env, file: JObject) -> JResult<Option<std::path::PathBuf>> {
        if file.is_null() {
            return Ok(None);
        }
        let p = env.call_method(&file, jni_str!("getAbsolutePath"), jni_sig!("()Ljava/lang/String;"), &[])?.l()?;
        let s = to_string(env, p)?;
        Ok(if s.is_empty() { None } else { Some(s.into()) })
    }
}
