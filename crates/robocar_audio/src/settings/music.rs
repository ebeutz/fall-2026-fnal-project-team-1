//! The music folders managed from the website (list, upload, delete), so that adding music
//! needs no USB cable: `music/` itself and its situation folders `idle/`, `manual/`,
//! `cruise/`, `caution/`, `stopped/`, `arrived/`.
//!
//! Only audio files the player plays (`audio::AUDIO_EXTENSIONS`), at most
//! [`MAX_MUSIC_BYTES`] each; names are cleaned as route names are
//! (`route::sanitize_name`: no folders, no "..", no hidden files, Unicode kept and
//! normalised), and only a file that is listed can be deleted.

use crate::audio::AUDIO_EXTENSIONS;
use robocar_autonomy::audio_policy::Mood;
use robocar_autonomy::route;
use std::path::Path;

/// The largest music file accepted by the website, bytes (a long MP3 at 320 kbit/s).
pub const MAX_MUSIC_BYTES: u64 = 30 * 1024 * 1024;

/// The folders: "" is `music/` itself (played when a situation's folder is empty).
pub fn folders() -> Vec<&'static str> {
    std::iter::once("").chain(Mood::ALL.iter().map(|m| m.folder())).collect()
}

fn is_audio(name: &str) -> bool {
    name.rsplit_once('.').is_some_and(|(stem, ext)| !stem.is_empty() && AUDIO_EXTENSIONS.contains(&ext.to_ascii_lowercase().as_str()))
}

/// The audio files of each folder (name, bytes), sorted.
pub fn list(music_dir: &Path) -> Vec<(&'static str, Vec<(String, u64)>)> {
    folders()
        .into_iter()
        .map(|f| {
            let mut files: Vec<(String, u64)> = std::fs::read_dir(music_dir.join(f))
                .into_iter()
                .flatten()
                .flatten()
                .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
                .filter_map(|e| Some((e.file_name().into_string().ok()?, e.metadata().map_or(0, |m| m.len()))))
                .filter(|(n, _)| is_audio(n))
                .collect();
            files.sort();
            (f, files)
        })
        .collect()
}

fn folder_ok(folder: &str) -> Result<&'static str, String> {
    folders().into_iter().find(|f| *f == folder).ok_or_else(|| format!("no music folder '{folder}'"))
}

/// The name a file is stored under: `filename` without any folder, its stem cleaned like a
/// route name, its extension one the player plays (lower case).
pub fn stored_name(filename: &str) -> Result<String, String> {
    let base = filename.rsplit(['/', '\\']).next().unwrap_or("");
    let Some((stem, ext)) = base.rsplit_once('.') else {
        return Err(format!("'{base}': not an audio file (mp3, ogg, wav or flac)"));
    };
    let ext = ext.to_ascii_lowercase();
    if !AUDIO_EXTENSIONS.contains(&ext.as_str()) {
        return Err(format!("'{base}': not an audio file the car plays (mp3, ogg, wav or flac)"));
    }
    let stem = route::sanitize_name(stem).ok_or_else(|| format!("'{base}': no usable name"))?;
    Ok(format!("{stem}.{ext}"))
}

/// Store `data` as `filename` in `folder`; the name it was stored under. A file of the same
/// name (whatever the letter case or Unicode form) is replaced.
pub fn store(music_dir: &Path, folder: &str, filename: &str, data: &[u8]) -> Result<String, String> {
    let folder = folder_ok(folder)?;
    let name = stored_name(filename)?;
    if data.is_empty() {
        return Err(format!("'{name}' is empty"));
    }
    if data.len() as u64 > MAX_MUSIC_BYTES {
        return Err(format!("'{name}' is larger than {} MB", MAX_MUSIC_BYTES / (1024 * 1024)));
    }
    let dir = music_dir.join(folder);
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let (stem, ext) = name.rsplit_once('.').expect("has one");
    for (old, _) in list(music_dir).into_iter().find(|(f, _)| *f == folder).map(|(_, files)| files).unwrap_or_default() {
        if let Some((s, e)) = old.rsplit_once('.') {
            if old != name && e.eq_ignore_ascii_case(ext) && route::same_name(s, stem) {
                let _ = std::fs::remove_file(dir.join(&old));
            }
        }
    }
    super::store::write_atomic(&dir.join(&name), data).map_err(|e| format!("{name}: {e}"))?;
    Ok(name)
}

/// Delete `name` from `folder`: only a file the list shows.
pub fn delete(music_dir: &Path, folder: &str, name: &str) -> Result<(), String> {
    let folder = folder_ok(folder)?;
    let files = list(music_dir).into_iter().find(|(f, _)| *f == folder).map(|(_, files)| files).unwrap_or_default();
    let found = files.iter().find(|(n, _)| n == name).ok_or_else(|| format!("no music file '{name}' in {}/", if folder.is_empty() { "music" } else { folder }))?;
    std::fs::remove_file(music_dir.join(folder).join(&found.0)).map_err(|e| format!("{name}: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_folders_and_sizes() {
        let dir = std::env::temp_dir().join(format!("robocar-music-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(stored_name("C:\\Users\\me\\Song One.MP3").unwrap(), "Song_One.mp3");
        assert_eq!(stored_name("../../etc/passwd.ogg").unwrap(), "passwd.ogg");
        assert_eq!(stored_name("..mp3").unwrap_err(), "'..mp3': no usable name");
        assert!(stored_name("song.exe").is_err() && stored_name("song").is_err() && stored_name(".ogg").is_err());
        assert_eq!(stored_name("Cafe\u{301}.flac").unwrap(), "Café.flac");
        assert_eq!(store(&dir, "cruise", "a.mp3", b"ID3").unwrap(), "a.mp3");
        assert!(store(&dir, "../x", "a.mp3", b"ID3").is_err());
        assert!(store(&dir, "cruise", "a.mp3", b"").is_err());
        assert!(store(&dir, "", "top.wav", b"RIFF").is_ok());
        let l = list(&dir);
        assert_eq!(l[0], ("", vec![("top.wav".to_string(), 4)]));
        assert_eq!(l.iter().find(|(f, _)| *f == "cruise").unwrap().1, vec![("a.mp3".to_string(), 3)]);
        // The same name in another Unicode form replaces it.
        store(&dir, "idle", "Café.mp3", b"1").unwrap();
        store(&dir, "idle", "Cafe\u{301}.mp3", b"22").unwrap();
        assert_eq!(list(&dir).iter().find(|(f, _)| *f == "idle").unwrap().1.len(), 1);
        assert!(delete(&dir, "cruise", "../top.wav").is_err());
        assert!(delete(&dir, "cruise", "b.mp3").is_err());
        delete(&dir, "cruise", "a.mp3").unwrap();
        assert!(list(&dir).iter().all(|(f, files)| *f != "cruise" || files.is_empty()));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
