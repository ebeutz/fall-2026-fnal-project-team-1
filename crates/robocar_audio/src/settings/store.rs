//! Writing a file so that it is either the old one or the new one, never half of each: the
//! phone can lose power (or Android kill the app) at any moment.

use std::io::Write;
use std::path::{Path, PathBuf};

/// The copy of the previous `robocar.toml` (`robocar.toml.bak`).
pub fn backup_path(path: &Path) -> PathBuf {
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(".bak");
    path.with_file_name(name)
}

/// `path` + ".part": the file being written.
fn part_path(path: &Path) -> PathBuf {
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(".part");
    path.with_file_name(name)
}

/// Write `bytes` to a temporary file next to `path`, flush it to the storage, then rename
/// it over `path` (atomic on the same file system).
pub fn write_atomic(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let part = part_path(path);
    let written = (|| {
        let mut f = std::fs::File::create(&part)?;
        f.write_all(bytes)?;
        f.sync_all()
    })();
    if let Err(e) = written.and_then(|_| std::fs::rename(&part, path)) {
        let _ = std::fs::remove_file(&part);
        return Err(e);
    }
    // The rename itself to the storage (not possible everywhere: only tried).
    if let Some(dir) = path.parent() {
        if let Ok(d) = std::fs::File::open(dir) {
            let _ = d.sync_all();
        }
    }
    Ok(())
}

/// Replace `path` with `text`, the previous file kept as `<path>.bak` (if there was one).
pub fn replace_keeping_backup(path: &Path, text: &str) -> std::io::Result<()> {
    match std::fs::read(path) {
        Ok(old) => write_atomic(&backup_path(path), &old)?,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(e),
    }
    write_atomic(path, text.as_bytes())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_old_file_is_kept_and_nothing_half_written_is_left() {
        let dir = std::env::temp_dir().join(format!("robocar-store-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let f = dir.join("robocar.toml");
        replace_keeping_backup(&f, "a = 1\n").unwrap();
        assert!(!backup_path(&f).exists(), "no previous file, no backup");
        replace_keeping_backup(&f, "a = 2\n").unwrap();
        assert_eq!(std::fs::read_to_string(&f).unwrap(), "a = 2\n");
        assert_eq!(std::fs::read_to_string(backup_path(&f)).unwrap(), "a = 1\n");
        assert!(!part_path(&f).exists());
        assert_eq!(backup_path(&f).file_name().unwrap(), "robocar.toml.bak");
        // A folder where the file should be: an error, the folder untouched.
        let g = dir.join("sub");
        std::fs::create_dir_all(g.join("x")).unwrap();
        assert!(write_atomic(&g, b"x").is_err());
        assert!(g.join("x").is_dir() && !part_path(&g).exists());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
