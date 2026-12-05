//! A small zip writer and reader, enough for APKs.
//!
//! The writer aligns the data of stored (uncompressed) entries the way zipalign does, with
//! the 0xd935 alignment extra field: Android maps uncompressed native libraries and assets
//! straight from the APK, so their data must start on a page (shared libraries, 16 KiB for
//! devices with 16 KiB pages) or a 4-byte boundary (everything else). Timestamps are fixed
//! so the same inputs give the same APK.

use std::io::{Read, Write};

/// zipalign's extra field: u16 alignment, then zero padding.
const ALIGN_EXTRA_ID: u16 = 0xd935;
/// 1981-01-01 00:00, the timestamp aapt2 and apksigner's tests use for reproducible zips.
const DOS_DATE: u16 = (1 << 9) | (1 << 5) | 1;

pub struct Entry {
    pub name: String,
    pub method: u16,
    pub crc: u32,
    pub compressed_size: u32,
    pub size: u32,
    pub header_offset: u32,
    /// Where the data starts in the file (reader) or was written (writer).
    pub data_offset: u32,
}

pub struct ZipWriter {
    out: Vec<u8>,
    entries: Vec<Entry>,
}

pub enum Store {
    /// Deflate.
    Compressed,
    /// Store uncompressed with the data aligned to this many bytes.
    Aligned(u32),
}

impl ZipWriter {
    pub fn new() -> ZipWriter {
        ZipWriter {
            out: Vec::new(),
            entries: Vec::new(),
        }
    }

    pub fn add(&mut self, name: &str, data: &[u8], store: Store) -> Result<(), String> {
        if self.entries.iter().any(|e| e.name == name) {
            return Err(format!("{name} is in the APK twice"));
        }
        // The name's length is a u16 in the headers: a longer one used to be cut there,
        // which broke the zip.
        if name.len() > u16::MAX as usize {
            return Err(format!(
                "{}...: entry name too long",
                name.chars().take(40).collect::<String>()
            ));
        }
        let size = u32::try_from(data.len()).map_err(|_| format!("{name} is over 4 GiB"))?;
        let crc = crc32fast::hash(data);
        let (method, payload, align) = match store {
            Store::Compressed => {
                let mut enc =
                    flate2::write::DeflateEncoder::new(Vec::new(), flate2::Compression::best());
                enc.write_all(data).map_err(|e| e.to_string())?;
                (8u16, enc.finish().map_err(|e| e.to_string())?, 1)
            }
            Store::Aligned(align) => (0u16, data.to_vec(), align.max(1)),
        };
        let header_offset = self.out.len();
        let fixed = header_offset + 30 + name.len();
        let mut extra = Vec::new();
        if align > 1 {
            // The extra field holds at least the id, length and alignment (6 bytes).
            let pad = (align as usize - (fixed + 6) % align as usize) % align as usize;
            extra.extend_from_slice(&ALIGN_EXTRA_ID.to_le_bytes());
            extra.extend_from_slice(&(2 + pad as u16).to_le_bytes());
            extra.extend_from_slice(&(align as u16).to_le_bytes());
            extra.resize(6 + pad, 0);
        }
        let o = &mut self.out;
        o.extend_from_slice(&0x04034b50u32.to_le_bytes());
        o.extend_from_slice(&20u16.to_le_bytes()); // version needed
        o.extend_from_slice(&0u16.to_le_bytes()); // flags
        o.extend_from_slice(&method.to_le_bytes());
        o.extend_from_slice(&0u16.to_le_bytes()); // time
        o.extend_from_slice(&DOS_DATE.to_le_bytes());
        o.extend_from_slice(&crc.to_le_bytes());
        o.extend_from_slice(&(payload.len() as u32).to_le_bytes());
        o.extend_from_slice(&size.to_le_bytes());
        o.extend_from_slice(&(name.len() as u16).to_le_bytes());
        o.extend_from_slice(&(extra.len() as u16).to_le_bytes());
        o.extend_from_slice(name.as_bytes());
        o.extend_from_slice(&extra);
        let data_offset = o.len();
        debug_assert_eq!(data_offset % align as usize, 0);
        o.extend_from_slice(&payload);
        self.entries.push(Entry {
            name: name.to_string(),
            method,
            crc,
            compressed_size: payload.len() as u32,
            size,
            header_offset: header_offset as u32,
            data_offset: data_offset as u32,
        });
        Ok(())
    }

    /// Writes the central directory and the end record.
    pub fn finish(mut self) -> Result<Vec<u8>, String> {
        let cd_offset = self.out.len();
        for e in &self.entries {
            let o = &mut self.out;
            o.extend_from_slice(&0x02014b50u32.to_le_bytes());
            o.extend_from_slice(&0x0314u16.to_le_bytes()); // made by: Unix, 2.0
            o.extend_from_slice(&20u16.to_le_bytes());
            o.extend_from_slice(&0u16.to_le_bytes());
            o.extend_from_slice(&e.method.to_le_bytes());
            o.extend_from_slice(&0u16.to_le_bytes());
            o.extend_from_slice(&DOS_DATE.to_le_bytes());
            o.extend_from_slice(&e.crc.to_le_bytes());
            o.extend_from_slice(&e.compressed_size.to_le_bytes());
            o.extend_from_slice(&e.size.to_le_bytes());
            o.extend_from_slice(&(e.name.len() as u16).to_le_bytes());
            o.extend_from_slice(&0u16.to_le_bytes()); // extra
            o.extend_from_slice(&0u16.to_le_bytes()); // comment
            o.extend_from_slice(&0u16.to_le_bytes()); // disk
            o.extend_from_slice(&0u16.to_le_bytes()); // internal attributes
            o.extend_from_slice(&(0o100644u32 << 16).to_le_bytes());
            o.extend_from_slice(&e.header_offset.to_le_bytes());
            o.extend_from_slice(e.name.as_bytes());
        }
        let cd_size = self.out.len() - cd_offset;
        if self.entries.len() > 0xffff || self.out.len() > u32::MAX as usize {
            return Err("the APK is too big for a zip without zip64".into());
        }
        let n = self.entries.len() as u16;
        let o = &mut self.out;
        o.extend_from_slice(&0x06054b50u32.to_le_bytes());
        o.extend_from_slice(&0u16.to_le_bytes());
        o.extend_from_slice(&0u16.to_le_bytes());
        o.extend_from_slice(&n.to_le_bytes());
        o.extend_from_slice(&n.to_le_bytes());
        o.extend_from_slice(&(cd_size as u32).to_le_bytes());
        o.extend_from_slice(&(cd_offset as u32).to_le_bytes());
        o.extend_from_slice(&0u16.to_le_bytes());
        Ok(self.out)
    }
}

fn u16_at(b: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(b.get(at..at + 2)?.try_into().ok()?))
}

fn u32_at(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?))
}

/// The end of central directory record: (its offset, central directory offset, size, count).
pub fn find_eocd(zip: &[u8]) -> Option<(usize, usize, usize, usize)> {
    let lowest = zip.len().saturating_sub(22 + 0xffff);
    let mut at = zip.len().checked_sub(22)?;
    loop {
        if u32_at(zip, at)? == 0x06054b50 && at + 22 + u16_at(zip, at + 20)? as usize == zip.len() {
            let count = u16_at(zip, at + 10)? as usize;
            let size = u32_at(zip, at + 12)? as usize;
            let offset = u32_at(zip, at + 16)? as usize;
            return Some((at, offset, size, count));
        }
        if at == lowest {
            return None;
        }
        at -= 1;
    }
}

/// The entries of a zip, from its central directory.
pub fn entries(zip: &[u8]) -> Result<Vec<Entry>, String> {
    let bad = || "not a zip file (or a zip64 one)".to_string();
    let (_, cd, _, count) = find_eocd(zip).ok_or_else(bad)?;
    let mut at = cd;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        if u32_at(zip, at).ok_or_else(bad)? != 0x02014b50 {
            return Err(bad());
        }
        let field = |off| u32_at(zip, at + off).ok_or_else(bad);
        let short = |off| u16_at(zip, at + off).map(|v| v as usize).ok_or_else(bad);
        let name_len = short(28)?;
        let header_offset = field(42)?;
        let name = zip.get(at + 46..at + 46 + name_len).ok_or_else(bad)?;
        let h = header_offset as usize;
        if u32_at(zip, h) != Some(0x04034b50) {
            return Err(bad());
        }
        let local_len = 30
            + u16_at(zip, h + 26).ok_or_else(bad)? as usize
            + u16_at(zip, h + 28).ok_or_else(bad)? as usize;
        out.push(Entry {
            name: String::from_utf8_lossy(name).into_owned(),
            method: short(10)? as u16,
            crc: field(16)?,
            compressed_size: field(20)?,
            size: field(24)?,
            header_offset,
            data_offset: (h + local_len) as u32,
        });
        at += 46 + name_len + short(30)? + short(32)?;
    }
    Ok(out)
}

/// The uncompressed contents of one entry.
pub fn read(zip: &[u8], entry: &Entry) -> Result<Vec<u8>, String> {
    let start = entry.data_offset as usize;
    let data = zip
        .get(start..start + entry.compressed_size as usize)
        .ok_or_else(|| format!("{}: truncated", entry.name))?;
    let out = match entry.method {
        0 => data.to_vec(),
        8 => {
            let mut out = Vec::with_capacity(entry.size as usize);
            flate2::read::DeflateDecoder::new(data)
                .read_to_end(&mut out)
                .map_err(|e| format!("{}: {e}", entry.name))?;
            out
        }
        m => {
            return Err(format!(
                "{}: unsupported compression method {m}",
                entry.name
            ))
        }
    };
    if crc32fast::hash(&out) != entry.crc {
        return Err(format!("{}: CRC mismatch", entry.name));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_with_alignment() {
        let mut w = ZipWriter::new();
        w.add(
            "AndroidManifest.xml",
            b"manifest manifest manifest",
            Store::Compressed,
        )
        .unwrap();
        w.add("lib/arm64-v8a/libx.so", &[7u8; 1000], Store::Aligned(16384))
            .unwrap();
        w.add("assets/a", b"abc", Store::Aligned(4)).unwrap();
        assert!(w.add("assets/a", b"abc", Store::Aligned(4)).is_err());
        let zip = w.finish().unwrap();
        let entries = entries(&zip).unwrap();
        assert_eq!(entries.len(), 3);
        assert_eq!(entries[1].data_offset % 16384, 0);
        assert_eq!(entries[2].data_offset % 4, 0);
        assert_eq!(
            read(&zip, &entries[0]).unwrap(),
            b"manifest manifest manifest"
        );
        assert_eq!(read(&zip, &entries[1]).unwrap(), vec![7u8; 1000]);
    }
}
