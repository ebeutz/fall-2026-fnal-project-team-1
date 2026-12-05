//! apkpack as the build script runs it: `build`, `verify` and `keygen` from the command
//! line, with every kind of input (no libraries, odd and duplicate names, large files, RSA
//! and EC keys, broken keys and certificates) and every kind of damage to the APK.
//!
//! `build` needs a platform android.jar: `ANDROID_PLATFORM_JAR`, else the newest under
//! `$ANDROID_HOME/platforms` or `/opt/android/android-*`; without one those tests say so
//! and pass. With `ANDROID_BUILD_TOOLS` (a build-tools folder: aapt2, apksigner, zipalign)
//! the APKs are also checked with the SDK's own tools. Keys other than the debug key are
//! made with `openssl` when it is installed.

use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};

const MANIFEST: &str = r#"<?xml version="1.0" encoding="utf-8"?>
<manifest xmlns:android="http://schemas.android.com/apk/res/android" package="edu.ucsd.robocar.test"
    android:versionCode="${versionCode}" android:versionName="${versionName}">
  <uses-sdk android:minSdkVersion="${minSdk}" android:targetSdkVersion="35"/>
  <uses-permission android:name="android.permission.INTERNET"/>
  <application android:label="Robocar test" android:icon="@mipmap/ic_launcher" android:hasCode="false" android:extractNativeLibs="false">
    <activity android:name="android.app.NativeActivity" android:exported="true">
      <meta-data android:name="android.app.lib_name" android:value="robocar_android"/>
      <intent-filter><action android:name="android.intent.action.MAIN"/><category android:name="android.intent.category.LAUNCHER"/></intent-filter>
    </activity>
  </application>
</manifest>
"#;

struct Tmp(PathBuf);

impl Tmp {
    fn new(tag: &str) -> Tmp {
        static N: AtomicU64 = AtomicU64::new(0);
        let d = std::env::temp_dir().join(format!(
            "apkpack-it-{tag}-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        Tmp(d)
    }
    fn join(&self, p: &str) -> PathBuf {
        self.0.join(p)
    }
    fn write(&self, p: &str, data: impl AsRef<[u8]>) -> PathBuf {
        let path = self.join(p);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, data).unwrap();
        path
    }
}

impl Drop for Tmp {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn apkpack(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_apkpack"))
        .args(args)
        .output()
        .unwrap()
}

fn stderr(o: &Output) -> String {
    String::from_utf8_lossy(&o.stderr).into_owned()
}

/// A failure with a message, not a panic (exit code 101) or a crash.
fn assert_fails(o: &Output, what: &str, contains: &str) {
    assert!(!o.status.success(), "{what}: succeeded");
    assert_eq!(
        o.status.code(),
        Some(1),
        "{what}: exit {:?} (101 is a panic): {}",
        o.status.code(),
        stderr(o)
    );
    let e = stderr(o);
    assert!(
        e.starts_with("apkpack: ") && !e.contains("panicked"),
        "{what}: {e}"
    );
    assert!(e.contains(contains), "{what}: expected {contains:?} in {e}");
}

fn android_jar() -> Option<PathBuf> {
    if let Some(j) = std::env::var_os("ANDROID_PLATFORM_JAR") {
        return Some(j.into());
    }
    let mut found: Vec<PathBuf> = Vec::new();
    if let Some(home) = std::env::var_os("ANDROID_HOME") {
        if let Ok(d) = std::fs::read_dir(Path::new(&home).join("platforms")) {
            found.extend(d.flatten().map(|e| e.path().join("android.jar")));
        }
    }
    if let Ok(d) = std::fs::read_dir("/opt/android") {
        found.extend(
            d.flatten()
                .filter(|e| e.file_name().to_string_lossy().starts_with("android-"))
                .map(|e| e.path().join("android.jar")),
        );
    }
    found.retain(|p| p.is_file());
    found.sort();
    found.pop()
}

fn jar_or_skip(test: &str) -> Option<PathBuf> {
    let j = android_jar();
    if j.is_none() {
        eprintln!("{test}: skipped, no android.jar (set ANDROID_PLATFORM_JAR)");
    }
    j
}

fn build_tools() -> Option<PathBuf> {
    std::env::var_os("ANDROID_BUILD_TOOLS")
        .map(PathBuf::from)
        .filter(|p| p.join("apksigner").exists())
}

fn has_openssl() -> bool {
    Command::new("openssl")
        .arg("version")
        .output()
        .is_ok_and(|o| o.status.success())
}

/// `apkpack build` with the test manifest and these extra arguments.
fn build(t: &Tmp, jar: &Path, out: &Path, extra: &[&str]) -> Output {
    let manifest = t.write("AndroidManifest.xml", MANIFEST);
    let mut args = vec![
        "build",
        "--manifest",
        manifest.to_str().unwrap(),
        "--android-jar",
        jar.to_str().unwrap(),
        "--out",
        out.to_str().unwrap(),
        "--var",
        "versionCode=7",
        "--var",
        "versionName=1.2.3",
        "--var",
        "minSdk=28",
    ];
    args.extend_from_slice(extra);
    apkpack(&args)
}

/// One entry of a zip, read by this test's own reader (not apkpack's).
#[derive(Debug)]
struct ZipEntry {
    name: String,
    method: u16,
    data_offset: usize,
    data: Vec<u8>,
}

fn u16_at(b: &[u8], at: usize) -> usize {
    u16::from_le_bytes([b[at], b[at + 1]]) as usize
}
fn u32_at(b: &[u8], at: usize) -> usize {
    u32::from_le_bytes(b[at..at + 4].try_into().unwrap()) as usize
}

fn read_zip(apk: &[u8]) -> Vec<ZipEntry> {
    let eocd = (0..=apk.len() - 22)
        .rev()
        .find(|&i| u32_at(apk, i) == 0x0605_4b50)
        .expect("end record");
    let (count, cd) = (u16_at(apk, eocd + 10), u32_at(apk, eocd + 16));
    let mut at = cd;
    let mut out = Vec::new();
    for _ in 0..count {
        assert_eq!(u32_at(apk, at), 0x0201_4b50);
        let method = u16_at(apk, at + 10) as u16;
        let (csize, size, crc) = (
            u32_at(apk, at + 20),
            u32_at(apk, at + 24),
            u32_at(apk, at + 16) as u32,
        );
        let (nlen, xlen, clen) = (
            u16_at(apk, at + 28),
            u16_at(apk, at + 30),
            u16_at(apk, at + 32),
        );
        let local = u32_at(apk, at + 42);
        let name = String::from_utf8(apk[at + 46..at + 46 + nlen].to_vec()).unwrap();
        assert_eq!(u32_at(apk, local), 0x0403_4b50, "{name}");
        let data_offset = local + 30 + u16_at(apk, local + 26) + u16_at(apk, local + 28);
        let raw = &apk[data_offset..data_offset + csize];
        let data = match method {
            0 => raw.to_vec(),
            8 => {
                let mut v = Vec::new();
                flate2::read::DeflateDecoder::new(raw)
                    .read_to_end(&mut v)
                    .unwrap();
                v
            }
            m => panic!("{name}: method {m}"),
        };
        assert_eq!(data.len(), size, "{name}");
        assert_eq!(crc32fast::hash(&data), crc, "{name}");
        out.push(ZipEntry {
            name,
            method,
            data_offset,
            data,
        });
        at += 46 + nlen + xlen + clen;
    }
    out
}

/// The SDK's own checks, when its build tools are there.
fn sdk_checks(apk: &Path, package: &str) {
    let Some(bt) = build_tools() else {
        eprintln!("SDK checks skipped (set ANDROID_BUILD_TOOLS)");
        return;
    };
    let p = apk.to_str().unwrap();
    let o = Command::new(bt.join("aapt2"))
        .args(["dump", "badging", p])
        .output()
        .unwrap();
    let badging = String::from_utf8_lossy(&o.stdout);
    assert!(
        o.status.success(),
        "aapt2: {}",
        String::from_utf8_lossy(&o.stderr)
    );
    assert!(
        badging.contains(&format!(
            "package: name='{package}' versionCode='7' versionName='1.2.3'"
        )),
        "{badging}"
    );
    assert!(
        badging.contains("dkVersion:'28'")
            && badging.contains("launchable-activity: name='android.app.NativeActivity'"),
        "{badging}"
    );
    // As the phone checks it (minSdk 28: v3)...
    let o = Command::new(bt.join("apksigner"))
        .args(["verify", "--verbose", p])
        .output()
        .unwrap();
    let v = String::from_utf8_lossy(&o.stdout);
    assert!(
        o.status.success() && v.contains("(APK Signature Scheme v3): true"),
        "apksigner: {v}{}",
        String::from_utf8_lossy(&o.stderr)
    );
    // ...and the v2 signature too, as Android 7-8.1 would check it.
    let o = Command::new(bt.join("apksigner"))
        .args(["verify", "--verbose", "--min-sdk-version", "24", p])
        .output()
        .unwrap();
    let v = String::from_utf8_lossy(&o.stdout);
    assert!(
        o.status.success(),
        "apksigner: {v}{}",
        String::from_utf8_lossy(&o.stderr)
    );
    assert!(
        v.contains("(APK Signature Scheme v2): true")
            && v.contains("(APK Signature Scheme v3): true"),
        "{v}"
    );
    let o = Command::new(bt.join("zipalign"))
        .args(["-c", "-P", "16", "-v", "4", p])
        .output()
        .unwrap();
    assert!(
        o.status.success(),
        "zipalign: {}",
        String::from_utf8_lossy(&o.stdout)
    );
}

fn verify(apk: &Path) -> Output {
    apkpack(&["verify", apk.to_str().unwrap()])
}

#[test]
fn a_minimal_apk_without_libraries_or_assets() {
    let Some(jar) = jar_or_skip("minimal") else {
        return;
    };
    let t = Tmp::new("minimal");
    let out = t.join("app.apk");
    let o = build(
        &t,
        &jar,
        &out,
        &["--debug-key-dir", t.join("keys").to_str().unwrap()],
    );
    assert!(o.status.success(), "{}", stderr(&o));
    assert!(
        !t.join("app.apk.tmp").exists(),
        "the temporary file was left behind"
    );
    let v = verify(&out);
    assert!(v.status.success(), "{}", stderr(&v));
    let text = String::from_utf8_lossy(&v.stdout);
    assert!(
        text.contains("signatures: v2, v3 verified") && text.contains("alignment: ok"),
        "{text}"
    );
    let apk = std::fs::read(&out).unwrap();
    let names: Vec<String> = read_zip(&apk).into_iter().map(|e| e.name).collect();
    assert_eq!(
        names,
        [
            "AndroidManifest.xml",
            "resources.arsc",
            "res/mipmap-xxxhdpi-v4/ic_launcher.png"
        ]
    );
    sdk_checks(&out, "edu.ucsd.robocar.test");
}

#[test]
fn libraries_and_assets_of_every_kind() {
    let Some(jar) = jar_or_skip("contents") else {
        return;
    };
    let t = Tmp::new("contents");
    let mut seed = 0x1234_5678_u64;
    let mut noise = |n: usize| -> Vec<u8> {
        (0..n)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                seed as u8
            })
            .collect()
    };
    let libs = [
        ("librobocar_android.so", noise(16385)),
        ("libempty.so", Vec::new()),
        ("libpage.so", vec![7u8; 16384]),
        ("libtensorflowlite_c.so", noise(3 << 20)),
    ];
    let lib_paths: Vec<PathBuf> = libs
        .iter()
        .map(|(n, d)| t.write(&format!("libs/{n}"), d))
        .collect();
    let big = noise(20 << 20); // 20 MiB: many 1 MiB digest chunks
    let assets: Vec<(&str, Vec<u8>, u16)> = vec![
        ("robocar.toml", b"[audio]\nvolume = 0.6\n".repeat(50), 8),
        ("models/LibreYOLO9t.tflite", big.clone(), 0),
        ("models/LICENSE", b"MIT".to_vec(), 8),
        ("weights.bin", noise(1001), 0),
        ("music/idle/über song.mp3", noise(5000), 0),
        ("a b/c d.txt", b"spaces".to_vec(), 8),
        ("empty.txt", Vec::new(), 8),
        ("noextension", b"x".to_vec(), 8),
        ("UPPER.TFLITE", noise(10), 8), // the stored list is lower case only
        ("日本語/ファイル.json", "{\"a\":1}".as_bytes().to_vec(), 8),
    ];
    let mut args: Vec<String> = vec![
        "--debug-key-dir".into(),
        t.join("keys").to_string_lossy().into(),
    ];
    for p in &lib_paths {
        args.push("--lib".into());
        args.push(p.to_string_lossy().into());
    }
    for (i, (name, data, _)) in assets.iter().enumerate() {
        let path = t.write(&format!("assets-src/{i}"), data);
        args.push("--asset".into());
        args.push(format!("{name}={}", path.display()));
    }
    let out = t.join("app.apk");
    let argv: Vec<&str> = args.iter().map(String::as_str).collect();
    let o = build(&t, &jar, &out, &argv);
    assert!(o.status.success(), "{}", stderr(&o));
    let apk = std::fs::read(&out).unwrap();
    let entries = read_zip(&apk);
    for (name, data) in &libs {
        let e = entries
            .iter()
            .find(|e| e.name == format!("lib/arm64-v8a/{name}"))
            .unwrap_or_else(|| panic!("{name}"));
        assert_eq!(
            e.method, 0,
            "{name} must be stored (extractNativeLibs=false)"
        );
        assert_eq!(e.data_offset % 16384, 0, "{name} is not on a 16 KiB page");
        assert_eq!(&e.data, data, "{name}");
    }
    for (name, data, method) in &assets {
        let e = entries
            .iter()
            .find(|e| e.name == format!("assets/{name}"))
            .unwrap_or_else(|| panic!("{name}"));
        assert_eq!(e.method, *method, "{name}");
        if e.method == 0 {
            assert_eq!(e.data_offset % 4, 0, "{name}");
        }
        assert_eq!(&e.data, data, "{name}");
    }
    let v = verify(&out);
    assert!(v.status.success(), "{}", stderr(&v));
    sdk_checks(&out, "edu.ucsd.robocar.test");

    // The same inputs give the same zip (the signatures differ: ECDSA is randomized).
    let again = t.join("again.apk");
    assert!(build(&t, &jar, &again, &argv).status.success());
    // Everything before the signing block: the entries, byte for byte.
    let unsigned = |apk: &[u8]| {
        let eocd = (0..=apk.len() - 22)
            .rev()
            .find(|&i| u32_at(apk, i) == 0x0605_4b50)
            .unwrap();
        let cd = u32_at(apk, eocd + 16);
        let block = u64::from_le_bytes(apk[cd - 24..cd - 16].try_into().unwrap()) as usize + 8;
        apk[..cd - block].to_vec()
    };
    assert!(
        unsigned(&apk) == unsigned(&std::fs::read(&again).unwrap()),
        "two builds of the same inputs differ"
    );
    // Another ABI.
    let x86 = t.join("x86.apk");
    let mut a = argv.clone();
    a.extend(["--abi", "x86_64"]);
    assert!(build(&t, &jar, &x86, &a).status.success());
    assert!(read_zip(&std::fs::read(&x86).unwrap())
        .iter()
        .any(|e| e.name == "lib/x86_64/librobocar_android.so"));
}

#[test]
fn bad_arguments_and_inputs_are_errors_not_panics() {
    let Some(jar) = jar_or_skip("args") else {
        return;
    };
    let t = Tmp::new("args");
    let keys = t.join("keys");
    let k = keys.to_str().unwrap();
    let out = t.join("x.apk");
    let o = out.to_str().unwrap();
    let lib = t.write("a/libx.so", b"x");
    let lib2 = t.write("b/libx.so", b"y");
    let asset = t.write("asset.txt", b"a");
    let a = asset.to_str().unwrap();
    let cases: Vec<(Vec<String>, &str)> = vec![
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                format!("x.txt={a}"),
                "--asset".into(),
                format!("x.txt={a}"),
            ],
            "twice",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--lib".into(),
                lib.to_string_lossy().into(),
                "--lib".into(),
                lib2.to_string_lossy().into(),
            ],
            "twice",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                "noequals".into(),
            ],
            "NAME=VALUE",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                "x=/does/not/exist".into(),
            ],
            "/does/not/exist",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--lib".into(),
                "/does/not/libexist.so".into(),
            ],
            "libexist.so",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--frobnicate".into(),
                "1".into(),
            ],
            "unknown option",
        ),
        (
            vec!["--debug-key-dir".into(), k.into(), "--abi".into()],
            "needs a value",
        ),
        (vec![], "--debug-key-dir"),
        (vec!["--key".into(), "/k.pem".into()], "--debug-key-dir"),
        // Names that would put an entry outside assets/ (or make an odd one).
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                format!("../evil={a}"),
            ],
            "asset name",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                format!("/abs={a}"),
            ],
            "asset name",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                format!("x/../../evil={a}"),
            ],
            "asset name",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                format!("={a}"),
            ],
            "asset name",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                format!("dir/={a}"),
            ],
            "asset name",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                format!("a\\b={a}"),
            ],
            "asset name",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                format!("a\nb={a}"),
            ],
            "asset name",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--asset".into(),
                format!("{}={a}", "n".repeat(70_000)),
            ],
            "too long",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--abi".into(),
                "../x".into(),
            ],
            "abi",
        ),
        (
            vec![
                "--debug-key-dir".into(),
                k.into(),
                "--abi".into(),
                "arm64".into(),
            ],
            "abi",
        ),
    ];
    for (extra, msg) in &cases {
        let e: Vec<&str> = extra.iter().map(String::as_str).collect();
        assert_fails(&build(&t, &jar, &out, &e), &format!("{extra:?}"), msg);
        assert!(!out.exists(), "{extra:?} left an APK");
    }
    // Missing required options.
    assert_fails(
        &apkpack(&["build", "--out", o, "--debug-key-dir", k]),
        "no manifest",
        "--manifest",
    );
    let m = t.write("m.xml", MANIFEST);
    let m = m.to_str().unwrap();
    assert_fails(
        &apkpack(&["build", "--manifest", m, "--out", o, "--debug-key-dir", k]),
        "no jar",
        "--android-jar",
    );
    assert_fails(
        &apkpack(&[
            "build",
            "--manifest",
            m,
            "--android-jar",
            jar.to_str().unwrap(),
            "--debug-key-dir",
            k,
        ]),
        "no out",
        "--out",
    );
    // Manifests: a placeholder without a value, not UTF-8, not XML, no package.
    let j = jar.to_str().unwrap();
    for (text, msg) in [
        (
            MANIFEST.replace("${minSdk}", "${nope}").into_bytes(),
            "--var nope",
        ),
        (
            MANIFEST.replace("${minSdk}", "${minSdk").into_bytes(),
            "unterminated",
        ),
        (b"\xff\xfe<manifest/>".to_vec(), "not UTF-8"),
        (b"<manifest".to_vec(), "m2.xml"),
        (
            b"<manifest xmlns:android=\"http://schemas.android.com/apk/res/android\"/>".to_vec(),
            "package",
        ),
        (
            MANIFEST
                .replace("android:hasCode", "android:noSuchAttribute")
                .into_bytes(),
            "noSuchAttribute",
        ),
    ] {
        let m2 = t.write("m2.xml", &text);
        let r = apkpack(&[
            "build",
            "--manifest",
            m2.to_str().unwrap(),
            "--android-jar",
            j,
            "--out",
            o,
            "--debug-key-dir",
            k,
            "--var",
            "versionCode=1",
            "--var",
            "versionName=1",
            "--var",
            "minSdk=28",
        ]);
        assert_fails(&r, &String::from_utf8_lossy(&text), msg);
    }
    // Not an android.jar.
    let not_zip = t.write("not.jar", b"hello");
    let r = apkpack(&[
        "build",
        "--manifest",
        m,
        "--android-jar",
        not_zip.to_str().unwrap(),
        "--out",
        o,
        "--debug-key-dir",
        k,
    ]);
    assert_fails(&r, "not a zip", "not a zip");
    // The output folder does not exist: an error, and nothing half-written.
    let r = build(
        &t,
        &jar,
        &t.join("no/such/dir/x.apk"),
        &["--debug-key-dir", k],
    );
    assert_fails(&r, "no output dir", "no/such/dir");
    // CLI shape.
    for args in [
        &[][..],
        &["verify"],
        &["verify", "a", "b"],
        &["keygen"],
        &["frob"],
    ] {
        assert_fails(&apkpack(args), &format!("{args:?}"), "usage");
    }
}

fn openssl(args: &[&str]) {
    let o = Command::new("openssl").args(args).output().unwrap();
    assert!(
        o.status.success(),
        "openssl {args:?}: {}",
        String::from_utf8_lossy(&o.stderr)
    );
}

/// A key (PKCS#8 PEM unless `pkcs1`) and a self-signed certificate for it, by openssl.
fn make_key(t: &Tmp, name: &str, genkey: &[&str]) -> (PathBuf, PathBuf) {
    let raw = t.join(&format!("{name}-raw.pem"));
    let key = t.join(&format!("{name}.pem"));
    let cert = t.join(&format!("{name}-cert.pem"));
    let mut a = genkey.to_vec();
    a.extend(["-out", raw.to_str().unwrap()]);
    openssl(&a);
    openssl(&[
        "pkcs8",
        "-topk8",
        "-nocrypt",
        "-in",
        raw.to_str().unwrap(),
        "-out",
        key.to_str().unwrap(),
    ]);
    openssl(&[
        "req",
        "-new",
        "-x509",
        "-key",
        key.to_str().unwrap(),
        "-out",
        cert.to_str().unwrap(),
        "-days",
        "3650",
        "-subj",
        "/CN=robocar test",
    ]);
    (key, cert)
}

#[test]
fn rsa_and_ec_keys_and_every_way_a_key_can_be_wrong() {
    let Some(jar) = jar_or_skip("keys") else {
        return;
    };
    if !has_openssl() {
        eprintln!("keys: skipped, no openssl");
        return;
    }
    let t = Tmp::new("keys");
    let (rsa, rsa_cert) = make_key(
        &t,
        "rsa",
        &[
            "genpkey",
            "-algorithm",
            "RSA",
            "-pkeyopt",
            "rsa_keygen_bits:2048",
        ],
    );
    let (rsa4k, rsa4k_cert) = make_key(
        &t,
        "rsa4k",
        &[
            "genpkey",
            "-algorithm",
            "RSA",
            "-pkeyopt",
            "rsa_keygen_bits:4096",
        ],
    );
    let (ec, ec_cert) = make_key(
        &t,
        "ec",
        &[
            "genpkey",
            "-algorithm",
            "EC",
            "-pkeyopt",
            "ec_paramgen_curve:P-256",
        ],
    );
    let (p384, p384_cert) = make_key(
        &t,
        "p384",
        &[
            "genpkey",
            "-algorithm",
            "EC",
            "-pkeyopt",
            "ec_paramgen_curve:P-384",
        ],
    );
    let (ed, ed_cert) = make_key(&t, "ed", &["genpkey", "-algorithm", "ED25519"]);
    let (rsa1k, rsa1k_cert) = make_key(
        &t,
        "rsa1k",
        &[
            "genpkey",
            "-algorithm",
            "RSA",
            "-pkeyopt",
            "rsa_keygen_bits:1024",
        ],
    );
    let s = |p: &Path| p.to_str().unwrap().to_string();

    // Keys that sign, with the certificate as PEM, as DER, and the RSA key also as PKCS#1.
    let der = t.join("ec-cert.der");
    openssl(&[
        "x509",
        "-in",
        &s(&ec_cert),
        "-outform",
        "DER",
        "-out",
        &s(&der),
    ]);
    let pkcs1 = t.join("rsa-pkcs1.pem");
    openssl(&["rsa", "-in", &s(&rsa), "-traditional", "-out", &s(&pkcs1)]);
    // What `openssl pkcs12 -nokeys` writes (attributes before the block), and a PEM pasted
    // into a CI secret with a blank line and Windows line ends.
    let bagged = t.write("bagged.pem", format!("Bag Attributes\n    localKeyID: 01 02\nsubject=CN = robocar test\nissuer=CN = robocar test\n{}", std::fs::read_to_string(&ec_cert).unwrap()));
    let crlf = t.write(
        "crlf.pem",
        format!(
            "\r\n  {}",
            std::fs::read_to_string(&ec_cert)
                .unwrap()
                .replace('\n', "\r\n")
        ),
    );
    for (what, key, cert) in [
        ("RSA 2048", s(&rsa), s(&rsa_cert)),
        ("RSA 4096", s(&rsa4k), s(&rsa4k_cert)),
        ("RSA PKCS#1", s(&pkcs1), s(&rsa_cert)),
        ("EC P-256", s(&ec), s(&ec_cert)),
        ("EC, DER certificate", s(&ec), s(&der)),
        ("EC, certificate after attributes", s(&ec), s(&bagged)),
        (
            "EC, certificate with CRLF and leading blank line",
            s(&ec),
            s(&crlf),
        ),
    ] {
        let out = t.join(&format!("{}.apk", what.replace([' ', ',', '#'], "_")));
        let o = build(&t, &jar, &out, &["--key", &key, "--cert", &cert]);
        assert!(o.status.success(), "{what}: {}", stderr(&o));
        let v = verify(&out);
        assert!(v.status.success(), "{what}: {}", stderr(&v));
        // The certificate verify prints is the one given.
        let fp = Command::new("openssl")
            .args([
                "x509",
                "-in",
                &s(&ec_cert),
                "-noout",
                "-fingerprint",
                "-sha256",
            ])
            .output()
            .unwrap();
        if what.starts_with("EC") {
            let fp = String::from_utf8_lossy(&fp.stdout)
                .split('=')
                .nth(1)
                .unwrap()
                .trim()
                .replace(':', "")
                .to_lowercase();
            assert!(String::from_utf8_lossy(&v.stdout).contains(&fp), "{what}");
        }
        sdk_checks(&out, "edu.ucsd.robocar.test");
    }

    // Keys that cannot sign an APK, or do not belong to the certificate.
    let encrypted = t.join("enc.pem");
    openssl(&[
        "pkcs8",
        "-topk8",
        "-in",
        &s(&ec),
        "-out",
        &s(&encrypted),
        "-passout",
        "pass:secret",
    ]);
    let garbage = t.write(
        "garbage.pem",
        b"-----BEGIN PRIVATE KEY-----\nnot base64 !!\n-----END PRIVATE KEY-----\n",
    );
    let truncated = t.write("trunc.pem", &std::fs::read(&ec).unwrap()[..60]);
    let empty = t.write("empty.pem", b"");
    let cert_garbage = t.write("cert-garbage.der", b"\x30\x82\xff\xff");
    let cert_text = t.write("cert-text.pem", b"hello");
    let out = t.join("bad.apk");
    for (what, key, cert, msg) in [
        ("P-384", s(&p384), s(&p384_cert), "unsupported"),
        ("Ed25519", s(&ed), s(&ed_cert), "unsupported"),
        ("RSA 1024", s(&rsa1k), s(&rsa1k_cert), "unsupported"),
        ("encrypted key", s(&encrypted), s(&ec_cert), "PRIVATE KEY"),
        ("bad base64", s(&garbage), s(&ec_cert), "garbage.pem"),
        ("truncated key", s(&truncated), s(&ec_cert), "trunc.pem"),
        ("empty key", s(&empty), s(&ec_cert), "empty.pem"),
        (
            "key of another certificate",
            s(&ec),
            s(&rsa_cert),
            "is not the key of the certificate",
        ),
        (
            "RSA key, EC certificate",
            s(&rsa),
            s(&ec_cert),
            "is not the key of the certificate",
        ),
        (
            "certificate garbage",
            s(&ec),
            s(&cert_garbage),
            "cert-garbage.der",
        ),
        ("certificate text", s(&ec), s(&cert_text), "cert-text.pem"),
        (
            "certificate missing",
            s(&ec),
            "/no/cert.pem".into(),
            "/no/cert.pem",
        ),
        (
            "key missing",
            "/no/key.pem".into(),
            s(&ec_cert),
            "/no/key.pem",
        ),
        (
            "key given twice the wrong way",
            s(&ec_cert),
            s(&ec),
            "PRIVATE KEY",
        ),
    ] {
        let o = build(&t, &jar, &out, &["--key", &key, "--cert", &cert]);
        assert_fails(&o, what, msg);
        assert!(!out.exists(), "{what}");
    }
}

#[test]
fn keygen_makes_one_key_and_keeps_it() {
    let t = Tmp::new("keygen");
    let dir = t.join("deep/er/keys");
    let d = dir.to_str().unwrap();
    let first = apkpack(&["keygen", d]);
    assert!(first.status.success(), "{}", stderr(&first));
    let fp = String::from_utf8_lossy(&first.stdout).into_owned();
    assert!(
        fp.starts_with("certificate SHA-256: ") && fp.trim().len() == 21 + 64,
        "{fp}"
    );
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = std::fs::metadata(dir.join("debug-key.pem"))
            .unwrap()
            .permissions()
            .mode()
            & 0o777;
        assert_eq!(mode, 0o600, "the private key is readable by others");
    }
    // Again: the same key.
    let again = apkpack(&["keygen", d]);
    assert_eq!(String::from_utf8_lossy(&again.stdout), fp);
    // With openssl: the files are what they say.
    if has_openssl() {
        let o = Command::new("openssl")
            .args([
                "x509",
                "-in",
                dir.join("debug-cert.pem").to_str().unwrap(),
                "-noout",
                "-fingerprint",
                "-sha256",
            ])
            .output()
            .unwrap();
        let ofp = String::from_utf8_lossy(&o.stdout)
            .split('=')
            .nth(1)
            .unwrap()
            .trim()
            .replace(':', "")
            .to_lowercase();
        assert!(fp.contains(&ofp), "{fp} vs {ofp}");
        let o = Command::new("openssl")
            .args([
                "pkey",
                "-in",
                dir.join("debug-key.pem").to_str().unwrap(),
                "-noout",
            ])
            .output()
            .unwrap();
        assert!(o.status.success());
    }
    // A key without its certificate: an error, not a new certificate.
    std::fs::remove_file(dir.join("debug-cert.pem")).unwrap();
    assert_fails(&apkpack(&["keygen", d]), "no cert", "debug-cert.pem");
    // A file where the folder should be.
    let file = t.write("afile", b"x");
    assert_fails(
        &apkpack(&["keygen", file.to_str().unwrap()]),
        "a file",
        "afile",
    );
}

#[test]
fn verify_finds_every_kind_of_damage_without_panicking() {
    let Some(jar) = jar_or_skip("tamper") else {
        return;
    };
    let t = Tmp::new("tamper");
    let asset = t.write("model.bin", vec![9u8; 300_000]);
    let lib = t.write("libx.so", vec![1u8; 5000]);
    let out = t.join("good.apk");
    let a = format!("model.bin={}", asset.display());
    let o = build(
        &t,
        &jar,
        &out,
        &[
            "--debug-key-dir",
            t.join("keys").to_str().unwrap(),
            "--asset",
            &a,
            "--lib",
            lib.to_str().unwrap(),
        ],
    );
    assert!(o.status.success(), "{}", stderr(&o));
    let good = std::fs::read(&out).unwrap();
    assert!(verify(&out).status.success());
    let entries = read_zip(&good);
    let eocd = (0..=good.len() - 22)
        .rev()
        .find(|&i| u32_at(&good, i) == 0x0605_4b50)
        .unwrap();
    let cd = u32_at(&good, eocd + 16);
    let block_start =
        cd - (u64::from_le_bytes(good[cd - 24..cd - 16].try_into().unwrap()) as usize + 8);
    let model = entries
        .iter()
        .find(|e| e.name == "assets/model.bin")
        .unwrap()
        .data_offset;

    let flip = |at: usize| {
        let mut b = good.clone();
        b[at] ^= 0x01;
        b
    };
    let mut cases: Vec<(String, Vec<u8>)> = vec![
        ("a byte of an asset".into(), flip(model + 1234)),
        (
            "a byte of the manifest".into(),
            flip(entries[0].data_offset + 3),
        ),
        ("a local header".into(), flip(entries[1].data_offset - 5)),
        ("a central directory name".into(), flip(cd + 46 + 2)),
        ("the end record's comment length".into(), flip(eocd + 20)),
        ("the end record's entry count".into(), flip(eocd + 10)),
        ("the signing block's magic".into(), flip(cd - 3)),
        ("the signing block's size".into(), flip(cd - 20)),
        (
            "the first size field of the block".into(),
            flip(block_start + 2),
        ),
        ("the v2 signature".into(), flip(block_start + 300)),
        ("a pair id".into(), flip(block_start + 8 + 8 + 1)),
        ("empty file".into(), Vec::new()),
        ("21 bytes".into(), vec![0u8; 21]),
        (
            "garbage".into(),
            (0..5000u32).map(|i| (i * 7919 % 251) as u8).collect(),
        ),
        (
            "truncated in the middle".into(),
            good[..good.len() / 2].to_vec(),
        ),
        (
            "truncated by one byte".into(),
            good[..good.len() - 1].to_vec(),
        ),
        ("the signing block cut out".into(), {
            let mut b = good[..block_start].to_vec();
            b.extend_from_slice(&good[cd..]);
            let n = b.len();
            let at = n - 22 + 16;
            b[at..at + 4].copy_from_slice(&(block_start as u32).to_le_bytes());
            b
        }),
    ];
    // Bytes appended after the end record, or a comment added to it.
    let mut appended = good.clone();
    appended.extend_from_slice(b"extra");
    cases.push(("bytes appended".into(), appended));
    let mut commented = good.clone();
    let at = eocd + 20;
    commented[at..at + 2].copy_from_slice(&5u16.to_le_bytes());
    commented.extend_from_slice(b"hello");
    cases.push(("a zip comment added".into(), commented));
    // A central directory offset that points past the end record, or past the file.
    for off in [eocd as u32 + 4, good.len() as u32 + 1000, u32::MAX, 0, 10] {
        let mut b = good.clone();
        b[eocd + 16..eocd + 20].copy_from_slice(&off.to_le_bytes());
        cases.push((format!("directory offset {off}"), b));
    }
    // Signing block size fields that point anywhere.
    // (16: the block "starts" at its own second size field, which then agrees with itself.)
    for size in [
        0u64,
        8,
        16,
        23,
        24,
        u32::MAX as u64,
        u64::MAX,
        (cd as u64) + 100,
    ] {
        let mut b = good.clone();
        b[cd - 24..cd - 16].copy_from_slice(&size.to_le_bytes());
        cases.push((format!("block size {size}"), b));
    }
    // Pair lengths that point anywhere.
    for len in [0u64, 3, 4, 7, u32::MAX as u64, u64::MAX, u64::MAX - 7] {
        let mut b = good.clone();
        b[block_start + 8..block_start + 16].copy_from_slice(&len.to_le_bytes());
        cases.push((format!("pair length {len}"), b));
    }
    // Every u32 length inside the first pair set to nonsense, one at a time.
    for off in (block_start + 20..block_start + 200).step_by(4) {
        for v in [0u32, 1, 0xffff_ffff] {
            let mut b = good.clone();
            b[off..off + 4].copy_from_slice(&v.to_le_bytes());
            if b != good {
                cases.push((format!("u32 {v:#x} at block+{}", off - block_start), b));
            }
        }
    }
    for (what, bytes) in &cases {
        let p = t.write("bad.apk", bytes);
        let o = verify(&p);
        assert!(!o.status.success(), "{what}: verified");
        assert_eq!(
            o.status.code(),
            Some(1),
            "{what}: exit {:?}: {}",
            o.status.code(),
            stderr(&o)
        );
        assert!(!stderr(&o).contains("panicked"), "{what}: {}", stderr(&o));
    }
    // The SDK agrees about the data changes.
    if let Some(bt) = build_tools() {
        let p = t.write("bad.apk", flip(model + 1234));
        let o = Command::new(bt.join("apksigner"))
            .args(["verify", p.to_str().unwrap()])
            .output()
            .unwrap();
        assert!(!o.status.success());
    }
    assert_fails(&verify(&t.join("missing.apk")), "missing", "missing.apk");
}

/// `verify` also checks the alignment that `zipalign -c -P 16 4` checks, also of an APK
/// signed by someone else (here: by the SDK's apksigner, which keeps the zip as it is).
#[test]
fn verify_reports_unaligned_data() {
    let (Some(bt), true) = (build_tools(), has_openssl()) else {
        eprintln!("unaligned: skipped (needs ANDROID_BUILD_TOOLS and openssl)");
        return;
    };
    let t = Tmp::new("unaligned");
    // A zip with a stored library 1 byte off any page: written by hand.
    let mut zip = Vec::new();
    let mut central = Vec::new();
    for (name, data) in [
        ("AndroidManifest.xml", b"x".to_vec()),
        ("lib/arm64-v8a/libx.so", vec![5u8; 100]),
    ] {
        let offset = zip.len() as u32;
        let crc = crc32fast::hash(&data);
        let mut h = Vec::new();
        h.extend(0x0403_4b50u32.to_le_bytes());
        h.extend(20u16.to_le_bytes());
        h.extend(0u16.to_le_bytes());
        h.extend(0u16.to_le_bytes()); // stored
        h.extend([0u8; 4]);
        h.extend(crc.to_le_bytes());
        h.extend((data.len() as u32).to_le_bytes());
        h.extend((data.len() as u32).to_le_bytes());
        h.extend((name.len() as u16).to_le_bytes());
        h.extend(1u16.to_le_bytes());
        h.extend(name.as_bytes());
        h.push(0);
        zip.extend(&h);
        zip.extend(&data);
        central.extend(0x0201_4b50u32.to_le_bytes());
        central.extend(20u16.to_le_bytes());
        central.extend(20u16.to_le_bytes());
        central.extend(0u16.to_le_bytes());
        central.extend(0u16.to_le_bytes());
        central.extend([0u8; 4]);
        central.extend(crc.to_le_bytes());
        central.extend((data.len() as u32).to_le_bytes());
        central.extend((data.len() as u32).to_le_bytes());
        central.extend((name.len() as u16).to_le_bytes());
        central.extend([0u8; 12]);
        central.extend(offset.to_le_bytes());
        central.extend(name.as_bytes());
    }
    let cd = zip.len() as u32;
    zip.extend(&central);
    zip.extend(0x0605_4b50u32.to_le_bytes());
    zip.extend([0u8; 4]);
    zip.extend(2u16.to_le_bytes());
    zip.extend(2u16.to_le_bytes());
    zip.extend((central.len() as u32).to_le_bytes());
    zip.extend(cd.to_le_bytes());
    zip.extend(0u16.to_le_bytes());
    let unsigned = t.write("unsigned.apk", &zip);
    assert_fails(&verify(&unsigned), "unsigned", "Signing Block");
    // Sign it with the SDK (key as PKCS#8 DER).
    let keys = t.join("keys");
    assert!(apkpack(&["keygen", keys.to_str().unwrap()])
        .status
        .success());
    let der = t.join("key.pk8");
    openssl(&[
        "pkcs8",
        "-topk8",
        "-nocrypt",
        "-in",
        keys.join("debug-key.pem").to_str().unwrap(),
        "-outform",
        "DER",
        "-out",
        der.to_str().unwrap(),
    ]);
    let signed = t.join("signed.apk");
    let o = Command::new(bt.join("apksigner"))
        .args([
            "sign",
            "--key",
            der.to_str().unwrap(),
            "--cert",
            keys.join("debug-cert.pem").to_str().unwrap(),
            "--min-sdk-version",
            "28",
            "--alignment-preserved",
            "--out",
            signed.to_str().unwrap(),
            unsigned.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        o.status.success(),
        "apksigner sign: {}",
        String::from_utf8_lossy(&o.stderr)
    );
    assert_fails(&verify(&signed), "unaligned library", "not aligned");
}
