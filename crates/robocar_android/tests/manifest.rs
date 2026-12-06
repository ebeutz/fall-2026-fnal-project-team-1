//! AndroidManifest.xml against what the app does: the permissions it asks for are the ones
//! its code uses (no more), no hardware feature becomes required by implication (the app
//! installs on any phone and says on its screen what is missing), and the activity is the
//! NativeActivity that loads this crate's library.

use std::collections::BTreeSet;
use std::path::PathBuf;

fn read(rel: &str) -> String {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(rel);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))
}

/// The manifest without its comments.
fn manifest() -> String {
    let text = read("AndroidManifest.xml");
    let mut out = String::new();
    let mut rest = text.as_str();
    while let Some(start) = rest.find("<!--") {
        out.push_str(&rest[..start]);
        let end = rest[start..].find("-->").expect("unterminated comment") + start + 3;
        rest = &rest[end..];
    }
    out.push_str(rest);
    out
}

/// Every `<tag ...>` element's text.
fn elements<'a>(xml: &'a str, tag: &str) -> Vec<&'a str> {
    let open = format!("<{tag}");
    xml.match_indices(&open)
        .filter(|(i, _)| xml[i + open.len()..].starts_with(char::is_whitespace))
        .map(|(i, _)| &xml[i..i + xml[i..].find('>').unwrap() + 1])
        .collect()
}

fn attr<'a>(element: &'a str, name: &str) -> Option<&'a str> {
    let key = format!("{name}=\"");
    let start = element.find(&key)? + key.len();
    Some(&element[start..start + element[start..].find('"')?])
}

fn permissions(xml: &str) -> BTreeSet<String> {
    elements(xml, "uses-permission").iter().map(|e| attr(e, "android:name").unwrap().to_string()).collect()
}

/// (feature, required) as declared.
fn features(xml: &str) -> Vec<(String, bool)> {
    elements(xml, "uses-feature")
        .iter()
        .map(|e| (attr(e, "android:name").unwrap().to_string(), attr(e, "android:required") != Some("false")))
        .collect()
}

/// What each permission is for: the code that needs it.
const USED: &[(&str, &str, &str)] = &[
    // (permission, a file that uses it, the text that shows it)
    ("android.permission.CAMERA", "src/jni/permissions.rs", "pub const CAMERA: &str = \"android.permission.CAMERA\";"),
    ("android.permission.ACCESS_FINE_LOCATION", "src/jni/permissions.rs", "\"android.permission.ACCESS_FINE_LOCATION\""),
    // Android 12 wants COARSE asked for together with FINE.
    ("android.permission.ACCESS_COARSE_LOCATION", "src/jni/permissions.rs", "\"android.permission.ACCESS_COARSE_LOCATION\""),
    // The website's server socket (robocar_audio::web on 0.0.0.0:8000).
    ("android.permission.INTERNET", "src/app/workers.rs", "web::serve("),
];

#[test]
fn every_permission_is_used_and_no_other_is_asked_for() {
    let xml = manifest();
    let declared = permissions(&xml);
    let used: BTreeSet<String> = USED.iter().map(|u| u.0.to_string()).collect();
    for (perm, file, text) in USED {
        assert!(read(file).contains(text), "{perm}: {file} no longer has {text:?}");
    }
    let extra: Vec<_> = declared.difference(&used).collect();
    let missing: Vec<_> = used.difference(&declared).collect();
    assert!(extra.is_empty(), "the manifest asks for permissions nothing in the app uses: {extra:?}");
    assert!(missing.is_empty(), "the app needs permissions the manifest does not ask for: {missing:?}");
    // The runtime ones are the ones the app shows Android's dialog for.
    let wanted = read("src/jni/permissions.rs");
    assert!(wanted.contains("pub const WANTED: [&str; 3] = [CAMERA, FINE_LOCATION, COARSE_LOCATION];"));
}

#[test]
fn no_hardware_feature_is_required() {
    let xml = manifest();
    let declared = features(&xml);
    let required: Vec<_> = declared.iter().filter(|f| f.1).collect();
    assert!(required.is_empty(), "required features: {required:?}");
    let declared: BTreeSet<&str> = declared.iter().map(|f| f.0.as_str()).collect();
    // A permission implies a feature requirement (android:required="true") unless the
    // manifest declares the feature itself: the uses-feature reference's "permissions that
    // imply feature requirements", as aapt2 dump badging reports them. The Play Store then
    // hides the app from phones without it.
    let implied: &[(&str, &[&str])] = &[
        ("android.permission.CAMERA", &["android.hardware.camera"]),
        ("android.permission.ACCESS_FINE_LOCATION", &["android.hardware.location", "android.hardware.location.gps"]),
        ("android.permission.ACCESS_COARSE_LOCATION", &["android.hardware.location"]),
        ("android.permission.ACCESS_WIFI_STATE", &["android.hardware.wifi"]),
        ("android.permission.CHANGE_WIFI_STATE", &["android.hardware.wifi"]),
        ("android.permission.BLUETOOTH", &["android.hardware.bluetooth"]),
        ("android.permission.RECORD_AUDIO", &["android.hardware.microphone"]),
    ];
    for perm in permissions(&xml) {
        for (p, features) in implied {
            if *p == perm {
                for f in *features {
                    assert!(declared.contains(f), "{perm} makes {f} required: declare it with android:required=\"false\"");
                }
            }
        }
    }
    // The VESC on USB OTG.
    assert!(declared.contains("android.hardware.usb.host"));
}

#[test]
fn the_activity_is_the_native_activity_of_this_library() {
    let xml = manifest();
    let app = elements(&xml, "application")[0];
    assert_eq!(attr(app, "android:hasCode"), Some("false"), "no Java code (no classes.dex)");
    // The libraries load from the APK, which apkpack stores uncompressed and page-aligned.
    assert_eq!(attr(app, "android:extractNativeLibs"), Some("false"));
    let activity = elements(&xml, "activity")[0];
    assert_eq!(attr(activity, "android:name"), Some("android.app.NativeActivity"));
    // A launcher activity must say exported on Android 12+.
    assert_eq!(attr(activity, "android:exported"), Some("true"));
    // Rotations, folds and a controller connecting must not re-create the activity.
    let changes: BTreeSet<&str> = attr(activity, "android:configChanges").unwrap().split('|').collect();
    for c in ["orientation", "screenSize", "screenLayout", "smallestScreenSize", "keyboard", "keyboardHidden", "navigation", "density", "uiMode"] {
        assert!(changes.contains(c), "configChanges lacks {c}");
    }
    let meta = elements(&xml, "meta-data");
    let lib = meta.iter().find(|m| attr(m, "android:name") == Some("android.app.lib_name")).expect("android.app.lib_name");
    // The cdylib's name: the package's, as Cargo.toml has no [lib] name.
    let cargo = read("Cargo.toml");
    assert!(cargo.contains("name = \"robocar_android\"") && cargo.contains("crate-type = [\"cdylib\"]"));
    assert_eq!(attr(lib, "android:value"), Some("robocar_android"));
    // The minimum and target API levels.
    let sdk = elements(&xml, "uses-sdk")[0];
    assert_eq!(attr(sdk, "android:minSdkVersion"), Some("${minSdk}"), "filled in from MIN_SDK in build-apk.sh");
    let target: u32 = attr(sdk, "android:targetSdkVersion").unwrap().parse().unwrap();
    assert!(target >= 34, "targetSdk {target}");
}

#[test]
fn the_parser_sees_through_comments() {
    let xml = "<a><!-- <uses-permission android:name=\"x\"/> --><uses-permission android:name=\"y\"/></a>";
    let stripped = {
        let start = xml.find("<!--").unwrap();
        let end = xml.find("-->").unwrap() + 3;
        format!("{}{}", &xml[..start], &xml[end..])
    };
    assert_eq!(permissions(&stripped), BTreeSet::from(["y".to_string()]));
    assert_eq!(features("<uses-feature android:name=\"f\"/>"), vec![("f".to_string(), true)]);
    assert_eq!(features("<uses-feature android:name=\"f\" android:required=\"false\"/>"), vec![("f".to_string(), false)]);
}
