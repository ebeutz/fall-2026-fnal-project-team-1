//! Copying a file out of the APK (the detection model, the default robocar.toml) to where
//! the app reads it, kept apart from the NDK's AssetManager so it is tested on any machine.

use std::io::Read;
use std::path::Path;

/// Whether `dest` already holds exactly what `src` (`len` bytes) holds.
fn same_content(mut src: impl Read, len: u64, dest: &Path) -> bool {
    if !std::fs::metadata(dest).is_ok_and(|m| m.is_file() && m.len() == len) {
        return false;
    }
    let Ok(mut file) = std::fs::File::open(dest) else { return false };
    let (mut a, mut b) = (vec![0u8; 64 * 1024], vec![0u8; 64 * 1024]);
    loop {
        let n = match src.read(&mut a) {
            Ok(n) => n,
            Err(_) => return false,
        };
        if n == 0 {
            // The file must end here too.
            return matches!(file.read(&mut b[..1]), Ok(0));
        }
        if file.read_exact(&mut b[..n]).is_err() || a[..n] != b[..n] {
            return false;
        }
    }
}

/// Copy the asset `name` to `dest` unless `dest` already holds the same bytes. `open`
/// opens the asset (with its length), None when it is not in the APK; it is called a
/// second time for the copy. Written to a temporary name first, so a half-copied file
/// never looks complete. Ok(true) when it was copied.
///
/// The bytes are compared, not only the size: a retrained model of the same network has
/// exactly the same size, and an app update with one must not keep the old model.
pub fn install<R: Read>(mut open: impl FnMut() -> Option<(R, u64)>, name: &str, dest: &Path) -> Result<bool, String> {
    let (asset, len) = open().ok_or_else(|| format!("{name} is not in the APK"))?;
    if same_content(asset, len, dest) {
        return Ok(false);
    }
    let (mut asset, len) = open().ok_or_else(|| format!("{name} is not in the APK"))?;
    if let Some(dir) = dest.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let tmp = dest.with_extension("part");
    let mut out = std::fs::File::create(&tmp).map_err(|e| format!("{}: {e}", tmp.display()))?;
    let copied = std::io::copy(&mut asset, &mut out);
    drop(out);
    let copied = match copied {
        Ok(n) => n,
        Err(e) => {
            let _ = std::fs::remove_file(&tmp);
            return Err(format!("copying {name}: {e}"));
        }
    };
    if copied != len {
        let _ = std::fs::remove_file(&tmp);
        return Err(format!("{name}: copied {copied} of {len} bytes"));
    }
    std::fs::rename(&tmp, dest).map_err(|e| format!("{}: {e}", dest.display()))?;
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;
    use std::path::PathBuf;

    fn dir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("robocar-assets-test-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    fn asset(bytes: &[u8]) -> impl FnMut() -> Option<(Cursor<Vec<u8>>, u64)> + '_ {
        move || Some((Cursor::new(bytes.to_vec()), bytes.len() as u64))
    }

    #[test]
    fn copies_once_then_keeps_it() {
        let d = dir("once");
        let dest = d.join("models").join("m.tflite");
        let model: Vec<u8> = (0..200_000u32).map(|i| (i * 7) as u8).collect();
        assert_eq!(install(asset(&model), "m.tflite", &dest), Ok(true), "first start: copied, folder made");
        assert_eq!(std::fs::read(&dest).unwrap(), model);
        assert_eq!(install(asset(&model), "m.tflite", &dest), Ok(false), "next start: nothing to do");
        assert!(!dest.with_extension("part").exists());
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn a_new_model_of_the_same_size_replaces_the_old() {
        // Regression: only the size was compared.
        let d = dir("same-size");
        let dest = d.join("m.tflite");
        install(asset(&[1u8; 1000]), "m.tflite", &dest).unwrap();
        let mut new = vec![1u8; 1000];
        new[999] = 2;
        assert_eq!(install(asset(&new), "m.tflite", &dest), Ok(true));
        assert_eq!(std::fs::read(&dest).unwrap(), new);
        // A truncated copy (the phone died while copying, before the rename) or a longer
        // file is replaced too.
        std::fs::write(&dest, &new[..500]).unwrap();
        assert_eq!(install(asset(&new), "m.tflite", &dest), Ok(true));
        std::fs::write(&dest, [new.clone(), vec![0]].concat()).unwrap();
        assert_eq!(install(asset(&new), "m.tflite", &dest), Ok(true));
        assert_eq!(std::fs::read(&dest).unwrap(), new);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn missing_or_broken_assets() {
        let d = dir("missing");
        let dest = d.join("m.tflite");
        let none = || None::<(Cursor<Vec<u8>>, u64)>;
        assert_eq!(install(none, "m.tflite", &dest), Err("m.tflite is not in the APK".into()));
        // The asset says it is longer than what it gives: an error, and no file left.
        let short = || Some((Cursor::new(vec![5u8; 10]), 20));
        let e = install(short, "m.tflite", &dest).unwrap_err();
        assert!(e.contains("copied 10 of 20"), "{e}");
        assert!(!dest.exists() && !dest.with_extension("part").exists());
        // A read error half way.
        struct Broken(u32);
        impl Read for Broken {
            fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
                self.0 += 1;
                if self.0 > 2 {
                    return Err(std::io::Error::other("I/O error"));
                }
                buf[0] = 1;
                Ok(1)
            }
        }
        let e = install(|| Some((Broken(0), 100)), "m.tflite", &dest).unwrap_err();
        assert!(e.contains("I/O error"), "{e}");
        assert!(!dest.with_extension("part").exists());
        // The destination is a folder: an error, not a panic.
        std::fs::create_dir_all(&dest).unwrap();
        assert!(install(asset(b"x"), "m.tflite", &dest).is_err());
        // An empty asset is a valid (empty) file.
        let e2 = d.join("empty.toml");
        assert_eq!(install(asset(b""), "empty.toml", &e2), Ok(true));
        assert_eq!(install(asset(b""), "empty.toml", &e2), Ok(false));
        let _ = std::fs::remove_dir_all(&d);
    }
}
