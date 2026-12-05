//! apkpack: builds and signs an APK for a NativeActivity app, in Rust, without the Android
//! SDK's Java tools (aapt2, zipalign and apksigner are replaced by this one program).
//!
//! ```text
//! apkpack build --manifest AndroidManifest.xml --android-jar android.jar --out app.apk
//!               [--var NAME=VALUE]...     replaces ${NAME} in the manifest
//!               [--lib PATH]...           lib/<abi>/<file name>, stored page-aligned
//!               [--abi arm64-v8a]
//!               [--asset NAME=PATH]...    assets/NAME
//!               (--key KEY.pem --cert CERT.pem | --debug-key-dir DIR)
//! apkpack verify app.apk                  checks the signatures and the alignment
//! apkpack keygen DIR                      makes DIR/debug-key.pem and debug-cert.pem
//!                                         (if missing) and prints the certificate's SHA-256
//! ```
//!
//! The APK always gets a launcher icon, drawn by this program (`@mipmap/ic_launcher`).
//!
//! Layout: AndroidManifest.xml and text assets are deflated. resources.arsc, the icon and
//! binary assets (models, images, audio) are stored 4-byte aligned so Android can map them;
//! native libraries are stored aligned to 16 KiB, so they load in place
//! (`android:extractNativeLibs="false"`) on devices with 4 KiB or 16 KiB pages.

mod axml;
mod icon;
mod key;
mod res;
mod sign;
mod zip;

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use zip::Store;

const PAGE: u32 = 16384;
/// Asset extensions stored uncompressed: already compressed, or memory-mapped by the app.
const STORED_ASSETS: &[&str] = &[
    "tflite", "onnx", "bin", "png", "jpg", "jpeg", "ogg", "mp3", "wav",
];

#[derive(Default)]
struct BuildArgs {
    manifest: Option<PathBuf>,
    android_jar: Option<PathBuf>,
    out: Option<PathBuf>,
    vars: HashMap<String, String>,
    libs: Vec<PathBuf>,
    abi: Option<String>,
    assets: Vec<(String, PathBuf)>,
    key: Option<PathBuf>,
    cert: Option<PathBuf>,
    debug_key_dir: Option<PathBuf>,
}

fn usage() -> String {
    let doc = include_str!("main.rs");
    let start = doc.find("```text\n").unwrap() + 8;
    let end = doc[start..].find("//! ```").unwrap() + start;
    doc[start..end]
        .lines()
        .map(|l| l.trim_start_matches("//! "))
        .collect::<Vec<_>>()
        .join("\n")
}

fn parse_build(args: &[String]) -> Result<BuildArgs, String> {
    let mut b = BuildArgs::default();
    let mut it = args.iter();
    while let Some(flag) = it.next() {
        let value = it.next().ok_or_else(|| format!("{flag} needs a value"))?;
        let pair = || {
            value
                .split_once('=')
                .ok_or_else(|| format!("{flag} takes NAME=VALUE, not `{value}`"))
        };
        match flag.as_str() {
            "--manifest" => b.manifest = Some(value.into()),
            "--android-jar" => b.android_jar = Some(value.into()),
            "--out" => b.out = Some(value.into()),
            "--var" => {
                let (k, v) = pair()?;
                b.vars.insert(k.to_string(), v.to_string());
            }
            "--lib" => b.libs.push(value.into()),
            "--abi" => b.abi = Some(value.clone()),
            "--asset" => {
                let (k, v) = pair()?;
                b.assets.push((k.to_string(), v.into()));
            }
            "--key" => b.key = Some(value.into()),
            "--cert" => b.cert = Some(value.into()),
            "--debug-key-dir" => b.debug_key_dir = Some(value.into()),
            _ => return Err(format!("unknown option {flag}")),
        }
    }
    Ok(b)
}

/// ABIs Android knows (`lib/<abi>/`).
const ABIS: [&str; 5] = ["arm64-v8a", "armeabi-v7a", "x86", "x86_64", "riscv64"];

/// An asset name must be a plain relative path. `--asset ../x=...` used to put an entry
/// `assets/../x` into the APK (outside assets/, where Android does not look and unzip
/// tools write outside their folder).
fn check_asset_name(name: &str) -> Result<(), String> {
    let plain = !name.is_empty()
        && !name.contains('\\')
        && !name.chars().any(char::is_control)
        && name
            .split('/')
            .all(|p| !p.is_empty() && p != "." && p != "..");
    if plain {
        Ok(())
    } else {
        Err(format!(
            "asset name `{name}`: give a relative path such as models/x.tflite (no `..`, no leading, trailing or doubled `/`)"
        ))
    }
}

fn read(path: &Path) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))
}

/// Replaces `${NAME}` with the --var values; every placeholder must have one.
fn substitute(text: &str, vars: &HashMap<String, String>) -> Result<String, String> {
    let mut out = String::new();
    let mut rest = text;
    while let Some(start) = rest.find("${") {
        out.push_str(&rest[..start]);
        let end = rest[start..]
            .find('}')
            .ok_or("unterminated ${ in the manifest")?
            + start;
        let name = &rest[start + 2..end];
        let value = vars
            .get(name)
            .ok_or_else(|| format!("no --var {name}=... for the manifest"))?;
        out.push_str(value);
        rest = &rest[end + 1..];
    }
    out.push_str(rest);
    Ok(out)
}

fn build(args: BuildArgs) -> Result<(), String> {
    let manifest_path = args.manifest.as_deref().ok_or("--manifest is required")?;
    let jar_path = args
        .android_jar
        .as_deref()
        .ok_or("--android-jar is required")?;
    let out = args.out.as_deref().ok_or("--out is required")?;
    let key = match (&args.key, &args.cert, &args.debug_key_dir) {
        (Some(k), Some(c), _) => key::SigningKey::load(k, c)?,
        (None, None, Some(dir)) => key::SigningKey::debug(dir)?,
        _ => return Err("give --key and --cert, or --debug-key-dir".into()),
    };

    let jar = read(jar_path)?;
    let entries = zip::entries(&jar).map_err(|e| format!("{}: {e}", jar_path.display()))?;
    let arsc = entries
        .iter()
        .find(|e| e.name == "resources.arsc")
        .ok_or_else(|| {
            format!(
                "{}: no resources.arsc (not a platform android.jar?)",
                jar_path.display()
            )
        })?;
    let framework = res::Framework::parse(&zip::read(&jar, arsc)?)
        .map_err(|e| format!("{}: {e}", jar_path.display()))?;

    let text = String::from_utf8(read(manifest_path)?)
        .map_err(|_| format!("{}: not UTF-8", manifest_path.display()))?;
    let xml = substitute(&text, &args.vars)?;
    let package = roxmltree::Document::parse(&xml)
        .map_err(|e| format!("{}: {e}", manifest_path.display()))?
        .root_element()
        .attribute("package")
        .ok_or("the manifest has no package attribute")?
        .to_string();

    let mut apk = zip::ZipWriter::new();
    let icon_file = "res/mipmap-xxxhdpi-v4/ic_launcher.png";
    let (table, icon_id) = res::app_table(&package, "ic_launcher", icon_file);
    let own = HashMap::from([("mipmap/ic_launcher".to_string(), icon_id)]);
    let manifest = axml::compile(&xml, &framework, &own)
        .map_err(|e| format!("{}: {e}", manifest_path.display()))?;
    apk.add("AndroidManifest.xml", &manifest, Store::Compressed)?;
    apk.add("resources.arsc", &table, Store::Aligned(4))?;
    apk.add(icon_file, &icon::png(), Store::Aligned(4))?;
    let abi = args.abi.as_deref().unwrap_or("arm64-v8a");
    if !ABIS.contains(&abi) {
        return Err(format!(
            "unknown --abi `{abi}` (one of {})",
            ABIS.join(", ")
        ));
    }
    for (name, _) in &args.assets {
        check_asset_name(name)?;
    }
    for lib in &args.libs {
        let name = lib
            .file_name()
            .and_then(|n| n.to_str())
            .ok_or("bad library path")?;
        apk.add(
            &format!("lib/{abi}/{name}"),
            &read(lib)?,
            Store::Aligned(PAGE),
        )?;
    }
    for (name, path) in &args.assets {
        let ext = Path::new(name)
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("");
        let store = if STORED_ASSETS.contains(&ext) {
            Store::Aligned(4)
        } else {
            Store::Compressed
        };
        apk.add(&format!("assets/{name}"), &read(path)?, store)?;
    }
    let signed = sign::sign(&apk.finish()?, &key)?;
    let verified = sign::verify(&signed)?;
    check_alignment(&signed)?;
    let tmp = out.with_extension("apk.tmp");
    std::fs::write(&tmp, &signed).map_err(|e| format!("{}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, out).map_err(|e| format!("{}: {e}", out.display()))?;
    eprintln!(
        "apkpack: wrote {} ({package}, {:.1} MiB, signed {} by certificate SHA-256 {})",
        out.display(),
        signed.len() as f64 / (1 << 20) as f64,
        verified.schemes.join("+"),
        verified.cert_sha256
    );
    Ok(())
}

/// zipalign -c -P 16 4: stored data 4-byte aligned, stored shared libraries on 16 KiB.
fn check_alignment(apk: &[u8]) -> Result<Vec<zip::Entry>, String> {
    let entries = zip::entries(apk)?;
    for e in &entries {
        let need = if e.name.ends_with(".so") { PAGE } else { 4 };
        if e.method == 0 && e.data_offset % need != 0 {
            return Err(format!("{} is not aligned to {need} bytes", e.name));
        }
        if e.name == "resources.arsc" && e.method != 0 {
            return Err("resources.arsc must be stored uncompressed".into());
        }
    }
    Ok(entries)
}

fn verify(path: &Path) -> Result<(), String> {
    let apk = read(path)?;
    let v = sign::verify(&apk)?;
    let entries = check_alignment(&apk)?;
    for e in &entries {
        let how = if e.method == 0 {
            "stored  "
        } else {
            "deflated"
        };
        println!("{:>10} {how} @{:<10} {}", e.size, e.data_offset, e.name);
    }
    println!("signatures: {} verified", v.schemes.join(", "));
    println!("certificate SHA-256: {}", v.cert_sha256);
    println!("alignment: ok (stored data on 4 bytes, shared libraries on {PAGE})");
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let result = match args.first().map(String::as_str) {
        Some("build") => parse_build(&args[1..]).and_then(build),
        Some("verify") if args.len() == 2 => verify(Path::new(&args[1])),
        Some("keygen") if args.len() == 2 => key::SigningKey::debug(Path::new(&args[1])).map(|k| {
            println!("certificate SHA-256: {}", sign::sha256_hex(&k.cert));
        }),
        _ => Err(format!("usage:\n{}", usage())),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("apkpack: {e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn substitutes_variables() {
        let vars = HashMap::from([("v".to_string(), "1.2".to_string())]);
        assert_eq!(substitute("a=\"${v}\" b", &vars).unwrap(), "a=\"1.2\" b");
        assert!(substitute("${w}", &vars).is_err());
    }

    #[test]
    fn usage_is_the_doc_block() {
        assert!(usage().starts_with("apkpack build"));
    }
}
