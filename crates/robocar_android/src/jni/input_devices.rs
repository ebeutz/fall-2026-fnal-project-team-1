//! Which input devices exist (to notice that the controller went away: a controller that
//! is switched off or out of range sends no "disconnected" event to the app).

use super::with_env;
use ::jni::objects::JIntArray;
use ::jni::{jni_sig, jni_str};

/// `InputDevice.getDeviceIds()`.
pub fn device_ids() -> Result<Vec<i32>, String> {
    with_env(|env| {
        let ids = env
            .call_static_method(jni_str!("android/view/InputDevice"), jni_str!("getDeviceIds"), jni_sig!("()[I"), &[])?
            .l()?;
        if ids.is_null() {
            return Ok(Vec::new());
        }
        let ids: JIntArray = env.cast_local::<JIntArray>(ids)?;
        let len = env.get_array_length(&ids)?;
        let mut out = vec![0i32; len];
        env.get_int_array_region(&ids, 0, &mut out)?;
        Ok(out)
    })
}
