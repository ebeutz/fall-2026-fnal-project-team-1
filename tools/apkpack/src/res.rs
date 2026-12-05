//! Android resource tables (resources.arsc): reading the framework's from android.jar, to
//! learn the IDs, formats and enum/flag values of the `android:` attributes, and writing the
//! app's own (one launcher icon).
//!
//! Format: frameworks/base/libs/androidfw/include/androidfw/ResourceTypes.h.

use std::collections::HashMap;

pub const STRING_POOL: u16 = 0x0001;
pub const TABLE: u16 = 0x0002;
pub const TABLE_PACKAGE: u16 = 0x0200;
pub const TABLE_TYPE: u16 = 0x0201;
pub const TABLE_TYPE_SPEC: u16 = 0x0202;

/// Res_value data types.
pub const TYPE_REFERENCE: u8 = 0x01;
pub const TYPE_STRING: u8 = 0x03;
pub const TYPE_INT_DEC: u8 = 0x10;
pub const TYPE_INT_HEX: u8 = 0x11;
pub const TYPE_INT_BOOLEAN: u8 = 0x12;

/// ResTable_map::ATTR_TYPE: the key of an attribute's format bit mask.
const ATTR_TYPE: u32 = 0x0100_0000;
pub const FORMAT_REFERENCE: u32 = 1 << 0;
pub const FORMAT_STRING: u32 = 1 << 1;
pub const FORMAT_INTEGER: u32 = 1 << 2;
pub const FORMAT_BOOLEAN: u32 = 1 << 3;
pub const FORMAT_ENUM: u32 = 1 << 16;
pub const FORMAT_FLAGS: u32 = 1 << 17;

/// One `android:` attribute.
#[derive(Debug, Clone, Default)]
pub struct Attr {
    pub id: u32,
    pub format: u32,
    /// Enum or flag names and their values.
    pub symbols: Vec<(String, u32)>,
}

/// The framework's resources, by `type/name` (e.g. `style/Theme.NoTitleBar`).
#[derive(Default)]
pub struct Framework {
    pub attrs: HashMap<String, Attr>,
    pub ids: HashMap<String, u32>,
}

struct Reader<'a>(&'a [u8]);

impl Reader<'_> {
    fn u8(&self, at: usize) -> Result<u8, String> {
        self.0.get(at).copied().ok_or_else(truncated)
    }
    fn u16(&self, at: usize) -> Result<u16, String> {
        let b = self.0.get(at..at + 2).ok_or_else(truncated)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }
    fn u32(&self, at: usize) -> Result<u32, String> {
        let b = self.0.get(at..at + 4).ok_or_else(truncated)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    /// A chunk header: (type, header size, size), checked to lie inside the data.
    fn chunk(&self, at: usize) -> Result<(u16, usize, usize), String> {
        let (ty, header, size) = (
            self.u16(at)?,
            self.u16(at + 2)? as usize,
            self.u32(at + 4)? as usize,
        );
        if size < 8 || header > size || at + size > self.0.len() {
            return Err(format!("bad chunk at {at}"));
        }
        Ok((ty, header, size))
    }
}

fn truncated() -> String {
    "truncated resource table".into()
}

/// Reads a string pool chunk at `at`.
pub fn read_string_pool(data: &[u8], at: usize) -> Result<Vec<String>, String> {
    let r = Reader(data);
    let (ty, _, _) = r.chunk(at)?;
    if ty != STRING_POOL {
        return Err(format!("expected a string pool at {at}"));
    }
    let count = r.u32(at + 8)? as usize;
    let utf8 = r.u32(at + 16)? & 0x100 != 0;
    let strings_start = at + r.u32(at + 20)? as usize;
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let mut p = strings_start + r.u32(at + 28 + 4 * i)? as usize;
        if utf8 {
            // The UTF-16 length, then the UTF-8 length, each one byte or two (high bit set).
            let read_len = |p: &mut usize| -> Result<usize, String> {
                let first = r.u8(*p)? as usize;
                if first & 0x80 != 0 {
                    let second = r.u8(*p + 1)? as usize;
                    *p += 2;
                    Ok((first & 0x7f) << 8 | second)
                } else {
                    *p += 1;
                    Ok(first)
                }
            };
            read_len(&mut p)?;
            let len = read_len(&mut p)?;
            let bytes = data.get(p..p + len).ok_or_else(truncated)?;
            out.push(String::from_utf8_lossy(bytes).into_owned());
        } else {
            let mut len = r.u16(p)? as usize;
            p += 2;
            if len & 0x8000 != 0 {
                len = ((len & 0x7fff) << 16) | r.u16(p)? as usize;
                p += 2;
            }
            let units: Vec<u16> = (0..len)
                .map(|k| r.u16(p + 2 * k))
                .collect::<Result<_, _>>()?;
            out.push(String::from_utf16_lossy(&units));
        }
    }
    Ok(out)
}

impl Framework {
    /// Reads android.jar's resources.arsc.
    pub fn parse(arsc: &[u8]) -> Result<Framework, String> {
        let r = Reader(arsc);
        let (ty, header, size) = r.chunk(0)?;
        if ty != TABLE {
            return Err("not a resource table".into());
        }
        let mut fw = Framework::default();
        let mut at = header;
        while at < size {
            let (ty, _, len) = r.chunk(at)?;
            if ty == TABLE_PACKAGE && r.u32(at + 8)? == 0x01 {
                fw.read_package(arsc, at)?;
            }
            at += len;
        }
        if fw.attrs.is_empty() {
            return Err("no android package in the resource table".into());
        }
        Ok(fw)
    }

    fn read_package(&mut self, data: &[u8], pkg: usize) -> Result<(), String> {
        let r = Reader(data);
        let (_, header, size) = r.chunk(pkg)?;
        let types = read_string_pool(data, pkg + r.u32(pkg + 8 + 4 + 256)? as usize)?;
        let keys = read_string_pool(data, pkg + r.u32(pkg + 8 + 4 + 256 + 8)? as usize)?;
        // Attribute bags refer to their enum/flag names by `id` resource ID, so collect every
        // entry first and resolve the names afterwards.
        let mut names: HashMap<u32, String> = HashMap::new();
        // (attribute name, its ID, its bag as (key, value) pairs)
        type Bag = (String, u32, Vec<(u32, u32)>);
        let mut bags: Vec<Bag> = Vec::new();
        let mut at = pkg + header;
        while at < pkg + size {
            let (ty, chunk_header, len) = r.chunk(at)?;
            if ty == TABLE_TYPE {
                let type_id = r.u8(at + 8)?;
                let flags = r.u8(at + 9)?;
                let count = r.u32(at + 12)? as usize;
                let entries_start = at + r.u32(at + 16)? as usize;
                let type_name = types.get(type_id as usize - 1).ok_or("bad type id")?;
                let offsets = at + chunk_header;
                for i in 0..count {
                    // Sparse tables list (index, offset/4) pairs; others one offset per index.
                    let (index, offset) = if flags & 0x01 != 0 {
                        (
                            r.u16(offsets + 4 * i)? as usize,
                            r.u16(offsets + 4 * i + 2)? as usize * 4,
                        )
                    } else if flags & 0x02 != 0 {
                        match r.u16(offsets + 2 * i)? {
                            0xffff => continue,
                            o => (i, o as usize * 4),
                        }
                    } else {
                        match r.u32(offsets + 4 * i)? {
                            0xffff_ffff => continue,
                            o => (i, o as usize),
                        }
                    };
                    let e = entries_start + offset;
                    let entry_flags = r.u16(e + 2)?;
                    let id = 0x0100_0000 | (type_id as u32) << 16 | index as u32;
                    let key = if entry_flags & 0x0008 != 0 {
                        r.u16(e)? as u32 // compact entry: the key is in the size field
                    } else {
                        r.u32(e + 4)?
                    };
                    let Some(key) = keys.get(key as usize) else {
                        continue;
                    };
                    let full = format!("{type_name}/{key}");
                    names.entry(id).or_insert_with(|| key.clone());
                    self.ids.entry(full).or_insert(id);
                    if type_name == "attr" && entry_flags & 0x0001 != 0 {
                        let entry_size = r.u16(e)? as usize;
                        let map_count = r.u32(e + 12)? as usize;
                        let maps = (0..map_count)
                            .map(|m| {
                                let p = e + entry_size + 12 * m;
                                Ok((r.u32(p)?, r.u32(p + 8)?))
                            })
                            .collect::<Result<Vec<_>, String>>()?;
                        bags.push((key.clone(), id, maps));
                    }
                }
            }
            at += len;
        }
        for (name, id, maps) in bags {
            if self.attrs.contains_key(&name) {
                continue;
            }
            let mut attr = Attr {
                id,
                ..Attr::default()
            };
            for (key, value) in maps {
                if key == ATTR_TYPE {
                    attr.format = value;
                } else if (key >> 16) & 0xff == 0 {
                    continue; // ATTR_MIN, ATTR_MAX, ATTR_L10N and the like
                } else if let Some(symbol) = names.get(&key) {
                    attr.symbols.push((symbol.clone(), value));
                }
            }
            self.attrs.insert(name, attr);
        }
        Ok(())
    }
}

/// A string pool chunk (UTF-16 strings, no styles).
pub fn write_string_pool(strings: &[String]) -> Vec<u8> {
    let mut offsets = Vec::new();
    let mut data = Vec::new();
    for s in strings {
        offsets.push(data.len() as u32);
        let units: Vec<u16> = s.encode_utf16().collect();
        if units.len() > 0x7fff {
            data.extend_from_slice(&((units.len() >> 16) as u16 | 0x8000).to_le_bytes());
        }
        data.extend_from_slice(&(units.len() as u16).to_le_bytes());
        for u in units {
            data.extend_from_slice(&u.to_le_bytes());
        }
        data.extend_from_slice(&[0, 0]);
    }
    while data.len() % 4 != 0 {
        data.push(0);
    }
    let header = 28;
    let strings_start = header + 4 * strings.len();
    let mut out = chunk_header(
        STRING_POOL,
        header as u16,
        (strings_start + data.len()) as u32,
    );
    out.extend_from_slice(&(strings.len() as u32).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes()); // styles
    out.extend_from_slice(&0u32.to_le_bytes()); // flags: UTF-16, unsorted
    out.extend_from_slice(&(strings_start as u32).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes()); // styles start
    for o in offsets {
        out.extend_from_slice(&o.to_le_bytes());
    }
    out.extend_from_slice(&data);
    out
}

pub fn chunk_header(ty: u16, header_size: u16, size: u32) -> Vec<u8> {
    let mut out = Vec::with_capacity(size as usize);
    out.extend_from_slice(&ty.to_le_bytes());
    out.extend_from_slice(&header_size.to_le_bytes());
    out.extend_from_slice(&size.to_le_bytes());
    out
}

/// The app's resource table: one `mipmap/<name>` file at xxxhdpi (Android scales it down
/// for lower densities). Returns the table and the resource ID of the entry.
pub fn app_table(package: &str, name: &str, file: &str) -> (Vec<u8>, u32) {
    const PACKAGE_ID: u32 = 0x7f;
    let values = write_string_pool(&[file.to_string()]);
    let type_strings = write_string_pool(&["mipmap".to_string()]);
    let key_strings = write_string_pool(&[name.to_string()]);

    // ResTable_typeSpec: id 1, one entry that varies by density.
    let mut spec = chunk_header(TABLE_TYPE_SPEC, 16, 16 + 4);
    spec.extend_from_slice(&[1, 0, 0, 0]);
    spec.extend_from_slice(&1u32.to_le_bytes());
    spec.extend_from_slice(&0x0100u32.to_le_bytes()); // ACONFIGURATION_DENSITY

    // ResTable_type with a 64-byte ResTable_config: density 640 (xxxhdpi), sdkVersion 4 (the
    // implicit -v4 of density qualifiers).
    let mut config = vec![0u8; 64];
    config[0..4].copy_from_slice(&64u32.to_le_bytes());
    config[14..16].copy_from_slice(&640u16.to_le_bytes());
    config[24..26].copy_from_slice(&4u16.to_le_bytes());
    let header = 20 + config.len();
    let entries_start = header + 4;
    let mut ty = chunk_header(TABLE_TYPE, header as u16, (entries_start + 16) as u32);
    ty.extend_from_slice(&[1, 0, 0, 0]);
    ty.extend_from_slice(&1u32.to_le_bytes());
    ty.extend_from_slice(&(entries_start as u32).to_le_bytes());
    ty.extend_from_slice(&config);
    ty.extend_from_slice(&0u32.to_le_bytes()); // offset of entry 0
    ty.extend_from_slice(&8u16.to_le_bytes()); // ResTable_entry: size, flags, key 0
    ty.extend_from_slice(&0u16.to_le_bytes());
    ty.extend_from_slice(&0u32.to_le_bytes());
    ty.extend_from_slice(&8u16.to_le_bytes()); // Res_value: the file path, string 0
    ty.push(0);
    ty.push(TYPE_STRING);
    ty.extend_from_slice(&0u32.to_le_bytes());

    let pkg_header = 288;
    let pkg_size = pkg_header + type_strings.len() + key_strings.len() + spec.len() + ty.len();
    let mut pkg = chunk_header(TABLE_PACKAGE, pkg_header as u16, pkg_size as u32);
    pkg.extend_from_slice(&PACKAGE_ID.to_le_bytes());
    let mut pkg_name = [0u8; 256];
    for (i, u) in package.encode_utf16().take(127).enumerate() {
        pkg_name[2 * i..2 * i + 2].copy_from_slice(&u.to_le_bytes());
    }
    pkg.extend_from_slice(&pkg_name);
    pkg.extend_from_slice(&(pkg_header as u32).to_le_bytes()); // type strings
    pkg.extend_from_slice(&1u32.to_le_bytes()); // last public type
    pkg.extend_from_slice(&((pkg_header + type_strings.len()) as u32).to_le_bytes());
    pkg.extend_from_slice(&1u32.to_le_bytes()); // last public key
    pkg.extend_from_slice(&0u32.to_le_bytes()); // type id offset
    for part in [&type_strings, &key_strings, &spec, &ty] {
        pkg.extend_from_slice(part);
    }

    let size = 12 + values.len() + pkg.len();
    let mut table = chunk_header(TABLE, 12, size as u32);
    table.extend_from_slice(&1u32.to_le_bytes());
    table.extend_from_slice(&values);
    table.extend_from_slice(&pkg);
    (table, PACKAGE_ID << 24 | 1 << 16)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn string_pool_round_trip() {
        let strings: Vec<String> = ["", "manifest", "Grüße", "x".repeat(40000).as_str()]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert_eq!(
            read_string_pool(&write_string_pool(&strings), 0).unwrap(),
            strings
        );
    }

    #[test]
    fn utf8_pool() {
        // A hand-made UTF-8 pool: "ab" and a 200-byte string (two-byte lengths).
        let long = "y".repeat(200);
        let mut data = Vec::new();
        data.extend_from_slice(&[2, 2, b'a', b'b', 0]);
        let second = data.len() as u32;
        data.extend_from_slice(&[0x80, 200, 0x80, 200]);
        data.extend_from_slice(long.as_bytes());
        data.push(0);
        while data.len() % 4 != 0 {
            data.push(0);
        }
        let mut pool = chunk_header(STRING_POOL, 28, (28 + 8 + data.len()) as u32);
        for v in [2u32, 0, 0x100, 36, 0, 0, second] {
            pool.extend_from_slice(&v.to_le_bytes());
        }
        pool.extend_from_slice(&data);
        assert_eq!(
            read_string_pool(&pool, 0).unwrap(),
            vec!["ab".to_string(), long]
        );
    }
}
