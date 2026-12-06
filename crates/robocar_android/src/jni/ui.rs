//! Calls on the activity and its window, made on the Java main thread (Activity and View
//! methods are not thread-safe): the permission dialog and the window's insets.
//!
//! Every such call goes through [`on_activity`], which makes it safe whenever it runs:
//! - it owns an `AndroidApp`, whose global reference to the Activity (android-activity's
//!   own, not `ANativeActivity::clazz`, which onDestroy deletes) lives as long as the call;
//! - it does nothing once the activity is destroyed: a call posted just before onDestroy
//!   runs after it (on the same thread, so the activity cannot be destroyed during the
//!   call), and asking a destroyed activity for a dialog or its window is wrong.

use super::{sdk_int, with_env, JResult};
use crate::app::screen::Insets;
use ::jni::objects::JObject;
use ::jni::{jni_sig, jni_str, Env, JValue};
use android_activity::AndroidApp;

/// Run `f` with the activity on the Java main thread, unless the activity is destroyed by
/// then. Errors (a Java exception included) are logged as `what`.
pub fn on_activity(app: &AndroidApp, what: &'static str, f: impl FnOnce(&mut Env, &JObject) -> JResult<()> + Send + 'static) {
    let own = app.clone();
    app.run_on_java_main_thread(Box::new(move || {
        let r = with_env(|env| {
            // SAFETY: `own` keeps android-activity's global reference to the activity
            // until this closure ends; JObject does not delete it when dropped.
            let activity = unsafe { JObject::from_raw(env, own.activity_as_ptr() as ::jni::sys::jobject) };
            if env.call_method(&activity, jni_str!("isDestroyed"), jni_sig!("()Z"), &[])?.z()? {
                log::info!("{what}: the activity is destroyed, not done");
                return Ok(());
            }
            f(env, &activity)
        });
        if let Err(e) = r {
            log::warn!("{what}: {e}");
        }
    }));
}

/// What the system bars (status, navigation) and the display cutout cover of the
/// activity's window, in window pixels; None before the window is attached.
///
/// From Android 15 on (targetSdk 35) the window reaches under them whatever the app asks
/// for. Android 11+: `WindowInsets.getInsets(systemBars() | displayCutout())`; before
/// that the system window insets and the cutout's safe insets, whichever is larger.
pub fn window_insets(env: &mut Env, activity: &JObject) -> JResult<Option<Insets>> {
    let window = env.call_method(activity, jni_str!("getWindow"), jni_sig!("()Landroid/view/Window;"), &[])?.l()?;
    if window.is_null() {
        return Ok(None);
    }
    let decor = env.call_method(&window, jni_str!("getDecorView"), jni_sig!("()Landroid/view/View;"), &[])?.l()?;
    if decor.is_null() {
        return Ok(None);
    }
    let wi = env.call_method(&decor, jni_str!("getRootWindowInsets"), jni_sig!("()Landroid/view/WindowInsets;"), &[])?.l()?;
    if wi.is_null() {
        return Ok(None);
    }
    if sdk_int(env)? >= 30 {
        let system_bars = env.call_static_method(jni_str!("android/view/WindowInsets$Type"), jni_str!("systemBars"), jni_sig!("()I"), &[])?.i()?;
        let cutout_type = env.call_static_method(jni_str!("android/view/WindowInsets$Type"), jni_str!("displayCutout"), jni_sig!("()I"), &[])?.i()?;
        let i = env.call_method(&wi, jni_str!("getInsets"), jni_sig!("(I)Landroid/graphics/Insets;"), &[JValue::Int(system_bars | cutout_type)])?.l()?;
        if i.is_null() {
            return Ok(None);
        }
        let left = env.get_field(&i, jni_str!("left"), jni_sig!("I"))?.i()?;
        let top = env.get_field(&i, jni_str!("top"), jni_sig!("I"))?.i()?;
        let right = env.get_field(&i, jni_str!("right"), jni_sig!("I"))?.i()?;
        let bottom = env.get_field(&i, jni_str!("bottom"), jni_sig!("I"))?.i()?;
        return Ok(Some(Insets { left, top, right, bottom }));
    }
    let bars = |env: &mut Env, name: &'static ::jni::strings::JNIStr| -> JResult<i32> { env.call_method(&wi, name, jni_sig!("()I"), &[])?.i() };
    let mut insets = Insets {
        left: bars(env, jni_str!("getSystemWindowInsetLeft"))?,
        top: bars(env, jni_str!("getSystemWindowInsetTop"))?,
        right: bars(env, jni_str!("getSystemWindowInsetRight"))?,
        bottom: bars(env, jni_str!("getSystemWindowInsetBottom"))?,
    };
    let cutout = env.call_method(&wi, jni_str!("getDisplayCutout"), jni_sig!("()Landroid/view/DisplayCutout;"), &[])?.l()?;
    if !cutout.is_null() {
        let safe = |env: &mut Env, name: &'static ::jni::strings::JNIStr| -> JResult<i32> { env.call_method(&cutout, name, jni_sig!("()I"), &[])?.i() };
        insets.left = insets.left.max(safe(env, jni_str!("getSafeInsetLeft"))?);
        insets.top = insets.top.max(safe(env, jni_str!("getSafeInsetTop"))?);
        insets.right = insets.right.max(safe(env, jni_str!("getSafeInsetRight"))?);
        insets.bottom = insets.bottom.max(safe(env, jni_str!("getSafeInsetBottom"))?);
    }
    Ok(Some(insets))
}
