//! Runtime permissions: the camera, and the location for the GNSS receiver.
//!
//! On the Pi the processes simply opened their devices. Android asks the user once, with
//! its own dialog (Activity.requestPermissions); the app checks with
//! Context.checkSelfPermission until they are granted and shows what is missing.

use super::{app_context, caught, with_env};
use ::jni::objects::JObject;
use ::jni::{jni_sig, jni_str, JValue};

pub const CAMERA: &str = "android.permission.CAMERA";
pub const FINE_LOCATION: &str = "android.permission.ACCESS_FINE_LOCATION";
pub const COARSE_LOCATION: &str = "android.permission.ACCESS_COARSE_LOCATION";

/// What the app asks for (COARSE comes with FINE: Android 12 lets the user grant only an
/// approximate location, and requires both to be asked for together).
pub const WANTED: [&str; 3] = [CAMERA, FINE_LOCATION, COARSE_LOCATION];

/// `PackageManager.PERMISSION_GRANTED`.
const GRANTED: i32 = 0;

/// Whether `permission` is granted (false when it cannot be found out).
pub fn granted(permission: &str) -> bool {
    let Ok(ctx) = app_context() else { return false };
    with_env(|env| {
        let p = env.new_string(permission)?;
        let r = env.call_method(ctx.as_obj(), jni_str!("checkSelfPermission"), jni_sig!("(Ljava/lang/String;)I"), &[JValue::Object(&p)]);
        Ok(caught(env, r).ok().and_then(|v| v.i().ok()) == Some(GRANTED))
    })
    .unwrap_or(false)
}

/// The short names of the permissions still missing ("camera", "location").
pub fn missing() -> Vec<&'static str> {
    let mut m = Vec::new();
    if !granted(CAMERA) {
        m.push("camera");
    }
    if !granted(FINE_LOCATION) {
        // The GNSS receiver needs the precise location; approximate is not enough.
        m.push(if granted(COARSE_LOCATION) { "precise location" } else { "location" });
    }
    m
}

/// Show Android's permission dialog for `permissions` on `activity` (the raw global
/// reference android-activity hands out). Must run on the Java main thread
/// (AndroidApp::run_on_java_main_thread): Activity methods are not thread-safe.
pub fn request(activity: *mut std::ffi::c_void, permissions: &[&str]) -> Result<(), String> {
    with_env(|env| {
        // SAFETY: valid for as long as the AndroidApp that gave it out; JObject does not
        // delete it when dropped.
        let activity = unsafe { JObject::from_raw(env, activity as ::jni::sys::jobject) };
        let string_class = env.find_class(jni_str!("java/lang/String"))?;
        let array = env.new_object_array(permissions.len() as i32, &string_class, JObject::null())?;
        for (i, p) in permissions.iter().enumerate() {
            let s = env.new_string(p)?;
            env.set_object_array_element(&array, i, &s)?;
        }
        env.call_method(&activity, jni_str!("requestPermissions"), jni_sig!("([Ljava/lang/String;I)V"), &[JValue::Object(&array), JValue::Int(1)])?;
        Ok(())
    })
}
