//! Every Java class, method, field and constant the app reaches through JNI, checked against
//! the Android platform.
//!
//! The JNI calls are strings (`jni_str!("getLastKnownLocation")`, `jni_sig!("(Ljava/...)")`)
//! that only fail on the phone, at run time, as NoSuchMethodError. This test:
//!
//! 1. always: extracts every call from `src/` (methods, static methods, constructors,
//!    fields, static fields, classes) and requires it to be in [`MEMBERS`] (or in
//!    [`NEWER`], behind a check of the API level), which names the class that declares it,
//!    and every entry to be used (so the tables stay the list of what the app calls); and
//!    finds the numbers and names the app copies from the platform ([`CONSTANTS`]) in the
//!    sources;
//! 2. with `ANDROID_PLATFORM_JAR` set (an `android.jar`, API 28 or newer, and `javap` on the
//!    PATH): checks with `javap` that each member exists in its class with exactly that
//!    descriptor, static or not as called, and that each constant has the platform's value;
//!    and, with the platform's `data/api-versions.xml` next to the jar, that each member
//!    exists at the app's minSdk (`MIN_SDK` in scripts/build-apk.sh) and was not removed.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::process::Command;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    /// `env.call_method(obj, name, sig)`: an instance method of `obj`'s class.
    Method,
    /// `env.call_static_method(class, name, sig)`.
    Static,
    /// `env.new_object(class, sig)`.
    Ctor,
    /// `env.get_static_field(class, name, sig)`.
    StaticField,
    /// `env.get_field(obj, name, sig)`: an instance field of `obj`'s class.
    Field,
    /// `env.find_class(class)`.
    Class,
}
use Kind::*;

/// (kind, declaring class as javap names it, member name, JNI descriptor)
const MEMBERS: &[(Kind, &str, &str, &str)] = &[
    // jni/mod.rs
    (Method, "android.content.Context", "getApplicationContext", "()Landroid/content/Context;"),
    (StaticField, "android.os.Build$VERSION", "SDK_INT", "I"),
    (Method, "android.content.Context", "getSystemService", "(Ljava/lang/String;)Ljava/lang/Object;"),
    (Ctor, "android.content.Intent", "<init>", "(Ljava/lang/String;)V"),
    (Method, "android.content.Context", "getPackageName", "()Ljava/lang/String;"),
    (Method, "android.content.Intent", "setPackage", "(Ljava/lang/String;)Landroid/content/Intent;"),
    (
        Static,
        "android.app.PendingIntent",
        "getBroadcast",
        "(Landroid/content/Context;ILandroid/content/Intent;I)Landroid/app/PendingIntent;",
    ),
    (Method, "java.io.File", "getAbsolutePath", "()Ljava/lang/String;"),
    // jni/permissions.rs
    (Method, "android.content.Context", "checkSelfPermission", "(Ljava/lang/String;)I"),
    (Class, "java.lang.String", "", ""),
    (Method, "android.app.Activity", "requestPermissions", "([Ljava/lang/String;I)V"),
    // jni/ui.rs
    (Method, "android.app.Activity", "isDestroyed", "()Z"),
    (Method, "android.app.Activity", "getWindow", "()Landroid/view/Window;"),
    (Method, "android.view.Window", "getDecorView", "()Landroid/view/View;"),
    (Method, "android.view.View", "getRootWindowInsets", "()Landroid/view/WindowInsets;"),
    (Method, "android.view.WindowInsets", "getSystemWindowInsetLeft", "()I"),
    (Method, "android.view.WindowInsets", "getSystemWindowInsetTop", "()I"),
    (Method, "android.view.WindowInsets", "getSystemWindowInsetRight", "()I"),
    (Method, "android.view.WindowInsets", "getSystemWindowInsetBottom", "()I"),
    (Method, "android.view.WindowInsets", "getDisplayCutout", "()Landroid/view/DisplayCutout;"),
    (Method, "android.view.DisplayCutout", "getSafeInsetLeft", "()I"),
    (Method, "android.view.DisplayCutout", "getSafeInsetTop", "()I"),
    (Method, "android.view.DisplayCutout", "getSafeInsetRight", "()I"),
    (Method, "android.view.DisplayCutout", "getSafeInsetBottom", "()I"),
    (Method, "android.view.View", "getWidth", "()I"),
    (Field, "android.graphics.Point", "x", "I"),
    (Field, "android.graphics.Point", "y", "I"),
    // jni/dirs.rs
    (Method, "android.content.Context", "getExternalFilesDir", "(Ljava/lang/String;)Ljava/io/File;"),
    (Method, "android.content.Context", "getFilesDir", "()Ljava/io/File;"),
    (Method, "android.content.Context", "getCacheDir", "()Ljava/io/File;"),
    // jni/input_devices.rs
    (Static, "android.view.InputDevice", "getDeviceIds", "()[I"),
    (Static, "android.view.InputDevice", "getDevice", "(I)Landroid/view/InputDevice;"),
    (Method, "android.view.InputDevice", "getMotionRange", "(I)Landroid/view/InputDevice$MotionRange;"),
    // jni/gnss.rs
    (
        Method,
        "android.location.LocationManager",
        "requestLocationUpdates",
        "(Ljava/lang/String;JFLandroid/app/PendingIntent;)V",
    ),
    (Method, "android.location.LocationManager", "removeUpdates", "(Landroid/app/PendingIntent;)V"),
    (Method, "android.location.LocationManager", "isProviderEnabled", "(Ljava/lang/String;)Z"),
    (Method, "android.location.LocationManager", "getLastKnownLocation", "(Ljava/lang/String;)Landroid/location/Location;"),
    (Method, "android.location.Location", "getLatitude", "()D"),
    (Method, "android.location.Location", "getLongitude", "()D"),
    (Method, "android.location.Location", "hasAccuracy", "()Z"),
    (Method, "android.location.Location", "getAccuracy", "()F"),
    (Method, "android.location.Location", "hasSpeed", "()Z"),
    (Method, "android.location.Location", "getSpeed", "()F"),
    (Method, "android.location.Location", "hasBearing", "()Z"),
    (Method, "android.location.Location", "getBearing", "()F"),
    (Method, "android.location.Location", "hasSpeedAccuracy", "()Z"),
    (Method, "android.location.Location", "getSpeedAccuracyMetersPerSecond", "()F"),
    (Method, "android.location.Location", "hasBearingAccuracy", "()Z"),
    (Method, "android.location.Location", "getBearingAccuracyDegrees", "()F"),
    (Method, "android.location.Location", "getElapsedRealtimeNanos", "()J"),
    (Ctor, "android.hardware.GeomagneticField", "<init>", "(FFFJ)V"),
    (Method, "android.hardware.GeomagneticField", "getDeclination", "()F"),
    (Method, "android.hardware.GeomagneticField", "getInclination", "()F"),
    (Method, "android.hardware.GeomagneticField", "getFieldStrength", "()F"),
    // jni/tts.rs
    (
        Ctor,
        "android.speech.tts.TextToSpeech",
        "<init>",
        "(Landroid/content/Context;Landroid/speech/tts/TextToSpeech$OnInitListener;)V",
    ),
    (Method, "android.speech.tts.TextToSpeech", "setSpeechRate", "(F)I"),
    (Static, "java.util.Locale", "forLanguageTag", "(Ljava/lang/String;)Ljava/util/Locale;"),
    (Method, "android.speech.tts.TextToSpeech", "setLanguage", "(Ljava/util/Locale;)I"),
    (Ctor, "java.io.File", "<init>", "(Ljava/lang/String;)V"),
    (Ctor, "android.os.Bundle", "<init>", "()V"),
    (
        Method,
        "android.speech.tts.TextToSpeech",
        "synthesizeToFile",
        "(Ljava/lang/CharSequence;Landroid/os/Bundle;Ljava/io/File;Ljava/lang/String;)I",
    ),
    // jni/usb.rs
    (Method, "android.hardware.usb.UsbDevice", "getDeviceName", "()Ljava/lang/String;"),
    (Method, "android.hardware.usb.UsbManager", "hasPermission", "(Landroid/hardware/usb/UsbDevice;)Z"),
    (
        Method,
        "android.hardware.usb.UsbManager",
        "requestPermission",
        "(Landroid/hardware/usb/UsbDevice;Landroid/app/PendingIntent;)V",
    ),
    (
        Method,
        "android.hardware.usb.UsbManager",
        "openDevice",
        "(Landroid/hardware/usb/UsbDevice;)Landroid/hardware/usb/UsbDeviceConnection;",
    ),
    (Method, "android.hardware.usb.UsbManager", "getDeviceList", "()Ljava/util/HashMap;"),
    (Method, "java.util.HashMap", "values", "()Ljava/util/Collection;"),
    (Method, "java.util.Collection", "toArray", "()[Ljava/lang/Object;"),
    (Method, "android.hardware.usb.UsbDevice", "getVendorId", "()I"),
    (Method, "android.hardware.usb.UsbDevice", "getProductId", "()I"),
    (Method, "android.hardware.usb.UsbDeviceConnection", "getFileDescriptor", "()I"),
    (Method, "android.hardware.usb.UsbDeviceConnection", "getRawDescriptors", "()[B"),
    (Method, "android.hardware.usb.UsbDevice", "getInterfaceCount", "()I"),
    (Method, "android.hardware.usb.UsbDevice", "getInterface", "(I)Landroid/hardware/usb/UsbInterface;"),
    (Method, "android.hardware.usb.UsbInterface", "getId", "()I"),
    (Method, "android.hardware.usb.UsbInterface", "getAlternateSetting", "()I"),
    (Method, "android.hardware.usb.UsbDeviceConnection", "claimInterface", "(Landroid/hardware/usb/UsbInterface;Z)Z"),
    (Method, "android.hardware.usb.UsbDeviceConnection", "releaseInterface", "(Landroid/hardware/usb/UsbInterface;)Z"),
    (Method, "android.hardware.usb.UsbDeviceConnection", "close", "()V"),
];

/// Members newer than the app's minSdk, called only where the file checks
/// `sdk_int(env)? >= api`: (kind, class, name, descriptor, api).
const NEWER: &[(Kind, &str, &str, &str, u32)] = &[
    // jni/ui.rs, Android 11+.
    (Static, "android.view.WindowInsets$Type", "systemBars", "()I", 30),
    (Static, "android.view.WindowInsets$Type", "displayCutout", "()I", 30),
    (Method, "android.view.WindowInsets", "getInsets", "(I)Landroid/graphics/Insets;", 30),
    (Field, "android.graphics.Insets", "left", "I", 30),
    (Field, "android.graphics.Insets", "top", "I", 30),
    (Field, "android.graphics.Insets", "right", "I", 30),
    (Field, "android.graphics.Insets", "bottom", "I", 30),
    // jni/ui.rs, Android 12+: the rounded corners.
    (Method, "android.view.WindowInsets", "getRoundedCorner", "(I)Landroid/view/RoundedCorner;", 31),
    (Method, "android.view.RoundedCorner", "getRadius", "()I", 31),
    (Method, "android.view.RoundedCorner", "getCenter", "()Landroid/graphics/Point;", 31),
];

/// Every member: those of [`MEMBERS`] at minSdk (None), those of [`NEWER`] at their API.
fn all_members() -> Vec<(Kind, &'static str, &'static str, &'static str, Option<u32>)> {
    MEMBERS.iter().map(|&(k, c, n, s)| (k, c, n, s, None)).chain(NEWER.iter().map(|&(k, c, n, s, api)| (k, c, n, s, Some(api)))).collect()
}

/// Where a platform constant appears in the app.
enum Source {
    /// `const NAME: T = value;` in the file.
    Const(&'static str, &'static str),
    /// This text (with the constant's value in place of `{}`) is in the file.
    Text(&'static str, &'static str),
}

/// (where, class, field): the app's copy of a `static final` constant of the platform.
const CONSTANTS: &[(Source, &str, &str)] = &[
    (Source::Const("src/jni/permissions.rs", "CAMERA"), "android.Manifest$permission", "CAMERA"),
    (Source::Const("src/jni/permissions.rs", "FINE_LOCATION"), "android.Manifest$permission", "ACCESS_FINE_LOCATION"),
    (Source::Const("src/jni/permissions.rs", "COARSE_LOCATION"), "android.Manifest$permission", "ACCESS_COARSE_LOCATION"),
    (Source::Const("src/jni/permissions.rs", "GRANTED"), "android.content.pm.PackageManager", "PERMISSION_GRANTED"),
    (Source::Const("src/jni/mod.rs", "FLAG_MUTABLE"), "android.app.PendingIntent", "FLAG_MUTABLE"),
    (Source::Const("src/jni/mod.rs", "FLAG_IMMUTABLE"), "android.app.PendingIntent", "FLAG_IMMUTABLE"),
    (Source::Const("src/jni/mod.rs", "FLAG_UPDATE_CURRENT"), "android.app.PendingIntent", "FLAG_UPDATE_CURRENT"),
    // FLAG_MUTABLE is passed from Android 12 (S) on.
    (Source::Text("src/jni/mod.rs", "sdk_int(env)? >= {}"), "android.os.Build$VERSION_CODES", "S"),
    // WindowInsets.getInsets and its types from Android 11 (R) on.
    (Source::Text("src/jni/ui.rs", "sdk_int(env)? >= {}"), "android.os.Build$VERSION_CODES", "R"),
    // WindowInsets.getRoundedCorner from Android 12 (S) on.
    (Source::Text("src/jni/ui.rs", "sdk_int(env)? >= {}"), "android.os.Build$VERSION_CODES", "S"),
    (Source::Const("src/jni/ui.rs", "POSITION_TOP_LEFT"), "android.view.RoundedCorner", "POSITION_TOP_LEFT"),
    (Source::Const("src/jni/ui.rs", "POSITION_TOP_RIGHT"), "android.view.RoundedCorner", "POSITION_TOP_RIGHT"),
    (Source::Const("src/app/screen.rs", "DENSITY_DEFAULT"), "android.util.DisplayMetrics", "DENSITY_DEFAULT"),
    (Source::Text("src/jni/usb.rs", "system_service(env, ctx.as_obj(), \"{}\")"), "android.content.Context", "USB_SERVICE"),
    (Source::Text("src/jni/gnss.rs", "system_service(env, ctx.as_obj(), \"{}\")"), "android.content.Context", "LOCATION_SERVICE"),
    (Source::Const("src/jni/gnss.rs", "PROVIDER"), "android.location.LocationManager", "GPS_PROVIDER"),
    (Source::Const("src/jni/tts.rs", "SUCCESS"), "android.speech.tts.TextToSpeech", "SUCCESS"),
    (
        Source::Text("AndroidManifest.xml", "<action android:name=\"{}\"/>"),
        "android.speech.tts.TextToSpeech$Engine",
        "INTENT_ACTION_TTS_SERVICE",
    ),
    (Source::Const("src/app/gamepad.rs", "SOURCE_GAMEPAD"), "android.view.InputDevice", "SOURCE_GAMEPAD"),
    (Source::Const("src/app/gamepad.rs", "SOURCE_JOYSTICK"), "android.view.InputDevice", "SOURCE_JOYSTICK"),
    (Source::Const("src/app/gamepad.rs", "SOURCE_TOUCHSCREEN"), "android.view.InputDevice", "SOURCE_TOUCHSCREEN"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_A"), "android.view.KeyEvent", "KEYCODE_BUTTON_A"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_B"), "android.view.KeyEvent", "KEYCODE_BUTTON_B"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_C"), "android.view.KeyEvent", "KEYCODE_BUTTON_C"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_X"), "android.view.KeyEvent", "KEYCODE_BUTTON_X"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_Y"), "android.view.KeyEvent", "KEYCODE_BUTTON_Y"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_Z"), "android.view.KeyEvent", "KEYCODE_BUTTON_Z"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_L1"), "android.view.KeyEvent", "KEYCODE_BUTTON_L1"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_R1"), "android.view.KeyEvent", "KEYCODE_BUTTON_R1"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_L2"), "android.view.KeyEvent", "KEYCODE_BUTTON_L2"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_R2"), "android.view.KeyEvent", "KEYCODE_BUTTON_R2"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_THUMBL"), "android.view.KeyEvent", "KEYCODE_BUTTON_THUMBL"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_THUMBR"), "android.view.KeyEvent", "KEYCODE_BUTTON_THUMBR"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_START"), "android.view.KeyEvent", "KEYCODE_BUTTON_START"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_SELECT"), "android.view.KeyEvent", "KEYCODE_BUTTON_SELECT"),
    (Source::Const("src/app/gamepad.rs", "KEYCODE_BUTTON_MODE"), "android.view.KeyEvent", "KEYCODE_BUTTON_MODE"),
    (Source::Const("src/app/gamepad.rs", "AXIS_X"), "android.view.MotionEvent", "AXIS_X"),
    (Source::Const("src/app/gamepad.rs", "AXIS_Y"), "android.view.MotionEvent", "AXIS_Y"),
    (Source::Const("src/app/gamepad.rs", "AXIS_Z"), "android.view.MotionEvent", "AXIS_Z"),
    (Source::Const("src/app/gamepad.rs", "AXIS_RX"), "android.view.MotionEvent", "AXIS_RX"),
    (Source::Const("src/app/gamepad.rs", "AXIS_RY"), "android.view.MotionEvent", "AXIS_RY"),
    (Source::Const("src/app/gamepad.rs", "AXIS_RZ"), "android.view.MotionEvent", "AXIS_RZ"),
    (Source::Const("src/app/gamepad.rs", "AXIS_LTRIGGER"), "android.view.MotionEvent", "AXIS_LTRIGGER"),
    (Source::Const("src/app/gamepad.rs", "AXIS_RTRIGGER"), "android.view.MotionEvent", "AXIS_RTRIGGER"),
    (Source::Const("src/app/gamepad.rs", "AXIS_GAS"), "android.view.MotionEvent", "AXIS_GAS"),
    (Source::Const("src/app/gamepad.rs", "AXIS_BRAKE"), "android.view.MotionEvent", "AXIS_BRAKE"),
];

fn crate_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn read(rel: &str) -> String {
    std::fs::read_to_string(crate_dir().join(rel)).unwrap_or_else(|e| panic!("{rel}: {e}"))
}

fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
    for e in std::fs::read_dir(dir).unwrap() {
        let p = e.unwrap().path();
        if p.is_dir() {
            rust_files(&p, out);
        } else if p.extension().is_some_and(|x| x == "rs") {
            out.push(p);
        }
    }
}

/// The text with whitespace removed except one space between two words (none of the JNI
/// names and descriptors has any, and the calls are then found whatever rustfmt made of
/// them: `if z(env,jni_str!("hasSpeed"))`).
fn squeeze(text: &str) -> String {
    let ident = |c: char| c.is_alphanumeric() || c == '_';
    let mut out = String::with_capacity(text.len());
    let mut gap = false;
    for c in text.chars() {
        if c.is_whitespace() {
            gap = true;
            continue;
        }
        if gap && ident(c) && out.ends_with(ident) {
            out.push(' ');
        }
        gap = false;
        out.push(c);
    }
    out
}

/// The top-level arguments of the call whose `(` is at `open`.
fn args(s: &str, open: usize) -> Vec<&str> {
    let b = s.as_bytes();
    assert_eq!(b[open], b'(');
    let (mut depth, mut in_str, mut start, mut out) = (0usize, false, open + 1, Vec::new());
    let mut i = open;
    while i < b.len() {
        let c = b[i];
        if in_str {
            if c == b'\\' {
                i += 1;
            } else if c == b'"' {
                in_str = false;
            }
        } else {
            match c {
                b'"' => in_str = true,
                b'(' | b'[' | b'{' => depth += 1,
                b')' | b']' | b'}' => {
                    depth -= 1;
                    if depth == 0 {
                        out.push(&s[start..i]);
                        return out;
                    }
                }
                b',' if depth == 1 => {
                    out.push(&s[start..i]);
                    start = i + 1;
                }
                _ => {}
            }
        }
        i += 1;
    }
    panic!("unbalanced call at {open}");
}

/// The string inside `jni_str!("...")` / `jni_sig!("...")`.
fn lit<'a>(arg: &'a str, mac: &str) -> Option<&'a str> {
    arg.strip_prefix(&format!("{mac}!(\""))?.strip_suffix("\")")
}

/// (kind, class if the call names it, name, descriptor) for every JNI call in `text`.
fn calls(text: &str, file: &str) -> Vec<(Kind, Option<String>, String, String)> {
    let s = squeeze(text);
    let mut out = Vec::new();
    let find_all = |pat: &str| -> Vec<usize> { s.match_indices(pat).map(|(i, _)| i + pat.len() - 1).collect() };
    for open in find_all(".call_method(") {
        let a = args(&s, open);
        let sig = lit(a[2], "jni_sig").unwrap_or_else(|| panic!("{file}: call_method without a jni_sig! descriptor: {a:?}"));
        if let Some(name) = lit(a[1], "jni_str") {
            out.push((Method, None, name.to_string(), sig.to_string()));
            continue;
        }
        // A closure `let f = |env: &mut Env, name: ...| ... call_method(obj, name, sig)`,
        // called as `f(env, jni_str!("getLatitude"))`.
        let param = a[1];
        let before = &s[..open];
        let def = before.rfind("let ").unwrap_or_else(|| panic!("{file}: call_method with name {param} outside a closure"));
        let closure = &before[def + 4..];
        let eq = closure.find("=|").unwrap_or_else(|| panic!("{file}: no closure before call_method({param})"));
        let ident = &closure[..eq];
        assert!(closure.contains(&format!(",{param}:")), "{file}: closure {ident} has no parameter {param}");
        // Its calls: up to the next closure of the same name (another function's).
        let scope_start = open;
        let def_pat = format!("let {ident}=|");
        let scope_end = s[scope_start..].find(&def_pat).map_or(s.len(), |e| scope_start + e);
        let scope = &s[..scope_end];
        let use_pat = format!("{ident}(env,");
        let mut uses = 0;
        for (i, _) in scope.match_indices(&use_pat).filter(|(i, _)| *i > scope_start) {
            // Not the end of a longer identifier.
            if s[..i].ends_with(|c: char| c.is_alphanumeric() || c == '_') {
                continue;
            }
            let a = args(&s, i + ident.len());
            let name = lit(a[1], "jni_str").unwrap_or_else(|| panic!("{file}: {ident} called without a jni_str! name"));
            out.push((Method, None, name.to_string(), sig.to_string()));
            uses += 1;
        }
        assert!(uses > 0, "{file}: closure {ident} is never called");
    }
    for open in find_all(".call_static_method(") {
        let a = args(&s, open);
        let (class, name, sig) = (lit(a[0], "jni_str"), lit(a[1], "jni_str"), lit(a[2], "jni_sig"));
        let (Some(class), Some(name), Some(sig)) = (class, name, sig) else { panic!("{file}: call_static_method {a:?}") };
        out.push((Static, Some(class.replace('/', ".")), name.to_string(), sig.to_string()));
    }
    for open in find_all(".new_object(") {
        let a = args(&s, open);
        let (Some(class), Some(sig)) = (lit(a[0], "jni_str"), lit(a[1], "jni_sig")) else { panic!("{file}: new_object {a:?}") };
        out.push((Ctor, Some(class.replace('/', ".")), "<init>".to_string(), sig.to_string()));
    }
    for open in find_all(".get_static_field(") {
        let a = args(&s, open);
        let (class, name, sig) = (lit(a[0], "jni_str"), lit(a[1], "jni_str"), lit(a[2], "jni_sig"));
        let (Some(class), Some(name), Some(sig)) = (class, name, sig) else { panic!("{file}: get_static_field {a:?}") };
        out.push((StaticField, Some(class.replace('/', ".")), name.to_string(), sig.to_string()));
    }
    for open in find_all(".get_field(") {
        let a = args(&s, open);
        let (Some(name), Some(sig)) = (lit(a[1], "jni_str"), lit(a[2], "jni_sig")) else { panic!("{file}: get_field {a:?}") };
        out.push((Field, None, name.to_string(), sig.to_string()));
    }
    for open in find_all(".find_class(") {
        let a = args(&s, open);
        let class = lit(a[0], "jni_str").unwrap_or_else(|| panic!("{file}: find_class {a:?}"));
        out.push((Class, Some(class.replace('/', ".")), String::new(), String::new()));
    }
    // Calls this test does not understand would go unchecked.
    for other in [".set_field(", ".get_method_id(", ".get_static_method_id(", ".call_nonvirtual_method(", ".get_static_field_id("] {
        assert!(!s.contains(other), "{file}: {other} is not checked by this test: add it");
    }
    out
}

fn all_calls() -> Vec<(Kind, Option<String>, String, String, String)> {
    let mut files = Vec::new();
    rust_files(&crate_dir().join("src"), &mut files);
    files.sort();
    let mut out = Vec::new();
    for f in files {
        let rel = f.strip_prefix(crate_dir()).unwrap().display().to_string();
        let text = std::fs::read_to_string(&f).unwrap();
        // The test module of a file has no JNI calls; the extraction would not mind anyway.
        for (k, c, n, s) in calls(&text, &rel) {
            out.push((k, c, n, s, rel.clone()));
        }
    }
    out
}

#[test]
fn every_jni_call_is_in_the_table_and_every_entry_is_called() {
    let found = all_calls();
    assert!(found.len() >= 50, "the extraction found only {} calls", found.len());
    let members = all_members();
    let mut used = BTreeSet::new();
    for (kind, class, name, sig, file) in &found {
        let hit = members.iter().position(|(k, c, n, s, _)| k == kind && n == name && s == sig && class.as_deref().is_none_or(|cl| cl == *c));
        let Some(i) = hit else {
            panic!("{file}: {kind:?} {} {name} {sig} is not in MEMBERS: add it with the class that declares it", class.as_deref().unwrap_or("?"))
        };
        // A member newer than minSdk only behind the check for its API level.
        if let Some(api) = members[i].4 {
            let guard = format!("sdk_int(env)? >= {api}");
            assert!(read(file).contains(&guard), "{file}: calls {name} (API {api}) without `{guard}`");
        }
        used.insert(i);
    }
    for (i, m) in members.iter().enumerate() {
        assert!(used.contains(&i), "MEMBERS or NEWER has {m:?}, which the app no longer calls: remove it");
    }
}

#[test]
fn the_extraction_understands_every_call_form() {
    let text = r#"
        let a = env.call_method(&x, jni_str!("getSpeed"), jni_sig!("()F"), &[])?.f()?;
        env.call_static_method(
            jni_str!("android/view/InputDevice"),
            jni_str!("getDeviceIds"),
            jni_sig!("()[I"),
            &[],
        )?;
        let f = |env: &mut Env, name: &'static JNIStr| -> JResult<f32> { env.call_method(loc, name, jni_sig!("()F"), &[])?.f() };
        let g = f(env, jni_str!("getAccuracy"))?;
        let h = if z(env, x)? { Some(f(env, jni_str!("getBearing"))?) } else { None };
        let o = env.new_object(jni_str!("java/io/File"), jni_sig!("(Ljava/lang/String;)V"), &[JValue::Object(&p)])?;
        env.get_static_field(jni_str!("android/os/Build$VERSION"), jni_str!("SDK_INT"), jni_sig!("I"))?;
        let c = env.find_class(jni_str!("java/lang/String"))?;
        let l = env.get_field(&i, jni_str!("left"), jni_sig!("I"))?.i()?;
    "#;
    let got = calls(text, "inline");
    let want = [
        (Method, None, "getSpeed", "()F"),
        (Method, None, "getAccuracy", "()F"),
        (Method, None, "getBearing", "()F"),
        (Static, Some("android.view.InputDevice"), "getDeviceIds", "()[I"),
        (Ctor, Some("java.io.File"), "<init>", "(Ljava/lang/String;)V"),
        (StaticField, Some("android.os.Build$VERSION"), "SDK_INT", "I"),
        (Class, Some("java.lang.String"), "", ""),
        (Field, None, "left", "I"),
    ];
    let got: BTreeSet<_> = got.into_iter().collect();
    let want: BTreeSet<_> = want.iter().map(|(k, c, n, s)| (*k, c.map(String::from), n.to_string(), s.to_string())).collect();
    assert_eq!(got, want);
}

/// The value of `const NAME: T = value;` in `text`, as javap would print it ("android.x"
/// with quotes for strings, decimal for integers).
fn const_value(text: &str, name: &str) -> Option<String> {
    let s = squeeze(text);
    let start = s.find(&format!("const {name}:"))?;
    let rest = &s[start..];
    let value = &rest[rest.find('=')? + 1..rest.find(';')?];
    if value.starts_with('"') {
        return Some(value.to_string());
    }
    let digits = value.replace('_', "");
    let n = if let Some(hex) = digits.strip_prefix("0x") { i64::from_str_radix(hex, 16).ok()? } else { digits.parse::<i64>().ok()? };
    Some(n.to_string())
}

#[test]
fn the_platform_constants_are_where_the_table_says() {
    for (src, class, field) in CONSTANTS {
        match src {
            Source::Const(file, name) => assert!(const_value(&read(file), name).is_some(), "{file}: no const {name} (for {class}.{field})"),
            Source::Text(file, pattern) => {
                let (pre, post) = pattern.split_once("{}").unwrap();
                let text = read(file);
                assert!(text.contains(pre) && text.contains(post), "{file}: no {pattern:?} (for {class}.{field})");
            }
        }
    }
}

/// What javap says about a class: (static, name, descriptor, constant value).
type Members = Vec<(bool, String, String, Option<String>)>;

fn javap(jar: &str, classes: &[&str]) -> BTreeMap<String, Members> {
    let out = Command::new("javap")
        .args(["-s", "-p", "-constants", "-classpath", jar])
        .args(classes)
        .output()
        .expect("javap (from a JDK) must be on the PATH when ANDROID_PLATFORM_JAR is set");
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "javap failed: {}{}", text, String::from_utf8_lossy(&out.stderr));
    let mut map: BTreeMap<String, Members> = BTreeMap::new();
    let mut class = String::new();
    let mut lines = text.lines().peekable();
    while let Some(line) = lines.next() {
        if line.ends_with('{') && (line.contains("class ") || line.contains("interface ")) {
            let after = line.split(if line.contains("class ") { "class " } else { "interface " }).nth(1).unwrap();
            class = after.split([' ', '<']).next().unwrap().to_string();
            map.entry(class.clone()).or_default();
            continue;
        }
        let Some(desc) = lines.peek().and_then(|l| l.trim().strip_prefix("descriptor: ")) else { continue };
        let desc = desc.to_string();
        lines.next();
        let decl = line.trim().trim_end_matches(';');
        let is_static = decl.split(' ').any(|w| w == "static");
        let (decl, value) = match decl.split_once(" = ") {
            Some((d, v)) => (d, Some(v.to_string())),
            None => (decl, None),
        };
        let name = match decl.find('(') {
            Some(p) => {
                let n = decl[..p].rsplit(' ').next().unwrap();
                if n == class {
                    "<init>".to_string()
                } else {
                    n.to_string()
                }
            }
            None => decl.rsplit(' ').next().unwrap().to_string(),
        };
        map.get_mut(&class).unwrap().push((is_static, name, desc, value));
    }
    map
}

/// MIN_SDK in scripts/build-apk.sh.
fn min_sdk() -> u32 {
    let script = std::fs::read_to_string(crate_dir().join("../../scripts/build-apk.sh")).unwrap();
    let line = script.lines().find(|l| l.starts_with("MIN_SDK=")).expect("MIN_SDK= in build-apk.sh");
    let digits: String = line.chars().rev().skip_while(|c| !c.is_ascii_digit()).take_while(|c| c.is_ascii_digit()).collect();
    digits.chars().rev().collect::<String>().parse().unwrap()
}

/// One class of api-versions.xml: its members ("name(desc)" for methods, the name for
/// fields; the class itself under "") with (since, removed), and the classes it extends or
/// implements (which declare the members it inherits and the overrides it does not list).
#[derive(Default)]
struct ApiClass {
    members: BTreeMap<String, (u32, Option<u32>)>,
    parents: Vec<String>,
}

fn api_versions(path: &Path) -> BTreeMap<String, ApiClass> {
    let text = std::fs::read_to_string(path).unwrap();
    let attr = |line: &str, a: &str| -> Option<String> {
        let start = line.find(&format!(" {a}=\""))? + a.len() + 3;
        Some(line[start..start + line[start..].find('"')?].replace("&lt;", "<").replace("&gt;", ">"))
    };
    let mut out: BTreeMap<String, ApiClass> = BTreeMap::new();
    let mut class: Option<(String, u32)> = None;
    for line in text.lines().map(str::trim) {
        if line.starts_with("<class ") {
            let name = attr(line, "name").unwrap();
            let since = attr(line, "since").map_or(1, |s| api_level(&s));
            let removed = attr(line, "removed").map(|s| api_level(&s));
            out.entry(name.clone()).or_default().members.insert(String::new(), (since, removed));
            class = Some((name, since));
        } else if line.starts_with("</class") {
            class = None;
        } else if let Some((c, class_since)) = &class {
            if line.starts_with("<method ") || line.starts_with("<field ") {
                let since = attr(line, "since").map_or(*class_since, |s| api_level(&s));
                let removed = attr(line, "removed").map(|s| api_level(&s));
                out.get_mut(c).unwrap().members.insert(attr(line, "name").unwrap(), (since, removed));
            } else if line.starts_with("<extends ") || line.starts_with("<implements ") {
                out.get_mut(c).unwrap().parents.push(attr(line, "name").unwrap());
            }
        }
    }
    out
}

/// An API level as api-versions.xml writes it: "28", or, from SDK 36 on, with a minor
/// version ("36.1"), whose major part is the level a `Build.VERSION.SDK_INT` check sees.
fn api_level(s: &str) -> u32 {
    let major = s.split(['.', ':']).next().unwrap_or(s);
    major.trim().parse().unwrap_or_else(|e| panic!("API level {s:?}: {e}"))
}

#[test]
fn api_levels_with_minor_versions_are_read() {
    assert_eq!(api_level("28"), 28);
    assert_eq!(api_level("36.1"), 36);
    assert_eq!(api_level("37.2"), 37);
}

/// `key` in `class` or, if the class does not list it, in what it extends or implements.
fn api_lookup(api: &BTreeMap<String, ApiClass>, class: &str, key: &str) -> Option<(u32, Option<u32>)> {
    let c = api.get(class)?;
    if let Some(v) = c.members.get(key) {
        return Some(*v);
    }
    c.parents.iter().find_map(|p| api_lookup(api, p, key))
}
#[test]
fn every_member_and_constant_exists_on_the_platform() {
    let Some(jar) = std::env::var_os("ANDROID_PLATFORM_JAR").filter(|j| !j.is_empty()) else {
        eprintln!("ANDROID_PLATFORM_JAR is not set: the platform is not checked");
        return;
    };
    let jar = jar.into_string().unwrap();
    let all = all_members();
    let mut classes: BTreeSet<&str> = all.iter().map(|m| m.1).collect();
    classes.extend(CONSTANTS.iter().map(|c| c.1));
    let classes: Vec<&str> = classes.into_iter().collect();
    let found = javap(&jar, &classes);
    let mut errors = Vec::new();
    for &(kind, class, name, sig, _) in &all {
        let Some(members) = found.get(class) else {
            errors.push(format!("{class}: no such class"));
            continue;
        };
        if kind == Class {
            continue;
        }
        let want_static = matches!(kind, Static | StaticField);
        match members.iter().find(|(_, n, d, _)| n == name && d == sig) {
            None => {
                let same_name: Vec<_> = members.iter().filter(|m| m.1 == name).map(|m| &m.2).collect();
                errors.push(format!("{class}.{name}{sig}: not found (descriptors of {name}: {same_name:?})"));
            }
            Some((is_static, ..)) if *is_static != want_static => {
                errors.push(format!("{class}.{name}{sig}: static is {is_static}, called as {kind:?}"));
            }
            Some(_) => {}
        }
    }
    for (src, class, field) in CONSTANTS {
        let Some(value) = found.get(*class).and_then(|m| m.iter().find(|m| m.1 == *field && m.0)).and_then(|m| m.3.clone()) else {
            errors.push(format!("{class}.{field}: no such constant"));
            continue;
        };
        match src {
            Source::Const(file, name) => {
                let ours = const_value(&read(file), name).unwrap();
                if ours != value {
                    errors.push(format!("{file}: {name} = {ours}, the platform's {class}.{field} = {value}"));
                }
            }
            Source::Text(file, pattern) => {
                let want = pattern.replace("{}", value.trim_matches('"'));
                if !read(file).contains(&want) {
                    errors.push(format!("{file}: expected {want:?} ({class}.{field} = {value})"));
                }
            }
        }
    }
    // When each member came: none may be newer than the app's minSdk.
    let xml = Path::new(&jar).parent().unwrap().join("data/api-versions.xml");
    if xml.exists() {
        let min = min_sdk();
        let api = api_versions(&xml);
        for &(kind, class, name, sig, newer) in &all {
            let path = class.replace('.', "/");
            if !api.contains_key(&path) {
                errors.push(format!("{class}: not in api-versions.xml"));
                continue;
            }
            let key = match kind {
                Class => String::new(),
                StaticField | Field => name.to_string(),
                _ => format!("{name}{sig}"),
            };
            match api_lookup(&api, &path, &key) {
                None => errors.push(format!("{class} {key}: not in api-versions.xml")),
                Some((since, _)) if since > newer.unwrap_or(min) => match newer {
                    Some(at) => errors.push(format!("{class} {key}: API {since}, called from API {at} on")),
                    None => errors.push(format!("{class} {key}: API {since}, the app's minSdk is {min}")),
                },
                Some((_, Some(removed))) => errors.push(format!("{class} {key}: removed in API {removed}")),
                Some(_) => {}
            }
        }
    } else {
        eprintln!("{} not found: API levels not checked", xml.display());
    }
    assert!(errors.is_empty(), "{}", errors.join("\n"));
}
