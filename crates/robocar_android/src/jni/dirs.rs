//! The app's folders.
//!
//! On the Pi these were /var/lib/robocar/{routes,music} and /etc/robocar/robocar.toml.
//! On the phone:
//! - `Context.getExternalFilesDir(null)` (Android/data/<package>/files): routes/, music/
//!   and robocar.toml, which a computer sees over USB (file transfer), so music and the
//!   configuration can be changed without rebuilding the app;
//! - `Context.getFilesDir()`: the detection model, copied out of the APK;
//! - `Context.getCacheDir()`: temporary files (speech) and caches.

use super::{app_context, file_path, with_env};
use ::jni::objects::JObject;
use ::jni::{jni_sig, jni_str, JValue};
use std::path::PathBuf;

#[derive(Clone, Debug)]
pub struct AppDirs {
    /// Folder the user can reach over USB; None when shared storage is not available
    /// (then everything goes to `files`).
    pub external: Option<PathBuf>,
    pub files: PathBuf,
    pub cache: PathBuf,
}

impl AppDirs {
    /// Where routes, music and robocar.toml live.
    pub fn user(&self) -> &PathBuf {
        self.external.as_ref().unwrap_or(&self.files)
    }
}

/// Ask the application context for its folders. `fallback_files` (from the
/// NativeActivity) is used if the calls fail.
pub fn app_dirs(fallback_files: Option<PathBuf>) -> AppDirs {
    let found = app_context().and_then(|ctx| {
        with_env(|env| {
            let ctx = ctx.as_obj();
            // getExternalFilesDir also creates the folder; it returns null without storage.
            let ext = env.call_method(
                ctx,
                jni_str!("getExternalFilesDir"),
                jni_sig!("(Ljava/lang/String;)Ljava/io/File;"),
                &[JValue::Object(&JObject::null())],
            );
            let ext = match super::caught(env, ext) {
                Ok(v) => file_path(env, v.l()?)?,
                Err(e) => {
                    log::warn!("getExternalFilesDir: {e}");
                    None
                }
            };
            let files = env.call_method(ctx, jni_str!("getFilesDir"), jni_sig!("()Ljava/io/File;"), &[])?.l()?;
            let files = file_path(env, files)?;
            let cache = env.call_method(ctx, jni_str!("getCacheDir"), jni_sig!("()Ljava/io/File;"), &[])?.l()?;
            let cache = file_path(env, cache)?;
            Ok((ext, files, cache))
        })
    });
    let (external, files, cache) = match found {
        Ok(v) => v,
        Err(e) => {
            log::error!("app folders: {e}");
            (None, None, None)
        }
    };
    let files = files.or(fallback_files).unwrap_or_else(|| PathBuf::from("/data/local/tmp/robocar"));
    let cache = cache.unwrap_or_else(|| files.join("cache"));
    let dirs = AppDirs { external, files, cache };
    for d in [Some(&dirs.files), Some(&dirs.cache), dirs.external.as_ref()].into_iter().flatten() {
        if let Err(e) = std::fs::create_dir_all(d) {
            log::warn!("{}: {e}", d.display());
        }
    }
    dirs
}
