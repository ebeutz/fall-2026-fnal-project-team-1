//! Which input devices exist (to notice that the controller went away: a controller that
//! is switched off or out of range sends no "disconnected" event to the app), and which
//! axes a controller has (where its right stick and triggers are).

use super::with_env;
use ::jni::objects::JIntArray;
use ::jni::{jni_sig, jni_str, JValue};

/// `InputDevice.getDeviceIds()`.
pub fn device_ids() -> Result<Vec<i32>, String> {
    with_env(|env| {
        let ids = env.call_static_method(jni_str!("android/view/InputDevice"), jni_str!("getDeviceIds"), jni_sig!("()[I"), &[])?.l()?;
        if ids.is_null() {
            return Ok(Vec::new());
        }
        let ids: JIntArray = env.cast_local::<JIntArray>(ids)?;
        let len = ids.len(env)?;
        let mut out = vec![0i32; len];
        ids.get_region(env, 0, &mut out)?;
        Ok(out)
    })
}

/// Which of `axes` the input device `id` reports (`InputDevice.getDevice(id)` and its
/// `getMotionRange(axis)`); empty if the device is gone.
pub fn axes(id: i32, axes: &[i32]) -> Result<Vec<i32>, String> {
    with_env(|env| {
        let dev = env.call_static_method(jni_str!("android/view/InputDevice"), jni_str!("getDevice"), jni_sig!("(I)Landroid/view/InputDevice;"), &[JValue::Int(id)])?.l()?;
        if dev.is_null() {
            return Ok(Vec::new());
        }
        let mut out = Vec::new();
        for &axis in axes {
            let range = env.call_method(&dev, jni_str!("getMotionRange"), jni_sig!("(I)Landroid/view/InputDevice$MotionRange;"), &[JValue::Int(axis)])?.l()?;
            if !range.is_null() {
                out.push(axis);
            }
            env.delete_local_ref(range);
        }
        Ok(out)
    })
}
