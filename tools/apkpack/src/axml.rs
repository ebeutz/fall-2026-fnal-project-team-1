//! Compiles AndroidManifest.xml to Android's binary XML, as aapt2 does for a manifest.
//!
//! `android:` attributes are typed by their format in the framework's resource table: enum
//! names and `a|b` flags become integers, `true`/`false` booleans, numbers integers,
//! `@android:type/name` and `@type/name` references, the rest strings. The names of those
//! attributes come first in the string pool, matched one to one by the resource map, and each
//! element's attributes are sorted by resource ID (the framework binary-searches them).

use crate::res::{self, Framework};
use std::collections::HashMap;

const ANDROID_NS: &str = "http://schemas.android.com/apk/res/android";

const XML: u16 = 0x0003;
const START_NAMESPACE: u16 = 0x0100;
const END_NAMESPACE: u16 = 0x0101;
const START_ELEMENT: u16 = 0x0102;
const END_ELEMENT: u16 = 0x0103;
const RESOURCE_MAP: u16 = 0x0180;
const NO_INDEX: u32 = 0xffff_ffff;

/// The string pool under construction: resource-ID'd attribute names first (in resource map
/// order), then everything else. The two parts are kept apart so that a plain string never
/// shares an index with an attribute name (which would give it that attribute's ID).
#[derive(Default)]
struct Pool {
    attr_ids: Vec<u32>,
    attr_names: Vec<String>,
    strings: Vec<String>,
    index: HashMap<String, u32>,
}

impl Pool {
    fn attr(&self, id: u32) -> u32 {
        self.attr_ids.iter().position(|&a| a == id).unwrap() as u32
    }
    fn add(&mut self, s: &str) {
        if !self.index.contains_key(s) {
            self.index.insert(s.to_string(), self.strings.len() as u32);
            self.strings.push(s.to_string());
        }
    }
    fn get(&self, s: &str) -> u32 {
        self.attr_names.len() as u32 + self.index[s]
    }
}

struct Value {
    raw: u32,
    data_type: u8,
    data: u32,
}

struct Attribute {
    ns: u32,
    name: u32,
    /// Sort key: resource ID, or after all of them.
    id: u32,
    value: Value,
}

/// Compiles `xml`. `own` maps the app's own resources (`mipmap/icon`) to their IDs.
pub fn compile(xml: &str, fw: &Framework, own: &HashMap<String, u32>) -> Result<Vec<u8>, String> {
    let doc = roxmltree::Document::parse(xml).map_err(|e| e.to_string())?;
    let root = doc.root_element();
    let line = |node: roxmltree::Node| doc.text_pos_at(node.range().start).row;

    // First pass: every string, and the IDs of the android: attributes.
    let mut pool = Pool::default();
    let mut ids = Vec::new();
    for node in root.descendants().filter(|n| n.is_element()) {
        for attr in node.attributes() {
            if attr.namespace() == Some(ANDROID_NS) {
                let a = fw.attrs.get(attr.name()).ok_or_else(|| {
                    format!(
                        "line {}: unknown attribute android:{}",
                        line(node),
                        attr.name()
                    )
                })?;
                ids.push((a.id, attr.name().to_string()));
            }
        }
    }
    ids.sort();
    ids.dedup();
    (pool.attr_ids, pool.attr_names) = ids.into_iter().unzip();
    for ns in root.namespaces() {
        pool.add(ns.name().unwrap_or(""));
        pool.add(ns.uri());
    }
    for node in root.descendants().filter(|n| n.is_element()) {
        pool.add(node.tag_name().name());
        for attr in node.attributes() {
            if attr.namespace() != Some(ANDROID_NS) {
                pool.add(attr.name());
            }
            pool.add(attr.value());
        }
    }

    // Second pass: the nodes.
    let mut body = Vec::new();
    let namespaces: Vec<(u32, u32)> = root
        .namespaces()
        .map(|ns| (pool.get(ns.name().unwrap_or("")), pool.get(ns.uri())))
        .collect();
    for &(prefix, uri) in &namespaces {
        node(&mut body, START_NAMESPACE, line(root), &[prefix, uri]);
    }
    let ctx = Ctx {
        pool: &pool,
        fw,
        own,
        line: &line,
    };
    element(&ctx, root, &mut body)?;
    for &(prefix, uri) in namespaces.iter().rev() {
        node(&mut body, END_NAMESPACE, line(root), &[prefix, uri]);
    }

    let mut all_strings = pool.attr_names.clone();
    all_strings.extend(pool.strings.iter().cloned());
    let strings = res::write_string_pool(&all_strings);
    let mut map = res::chunk_header(RESOURCE_MAP, 8, 8 + 4 * pool.attr_ids.len() as u32);
    for id in &pool.attr_ids {
        map.extend_from_slice(&id.to_le_bytes());
    }
    let size = 8 + strings.len() + map.len() + body.len();
    let mut out = res::chunk_header(XML, 8, size as u32);
    out.extend_from_slice(&strings);
    out.extend_from_slice(&map);
    out.extend_from_slice(&body);
    Ok(out)
}

struct Ctx<'a> {
    pool: &'a Pool,
    fw: &'a Framework,
    own: &'a HashMap<String, u32>,
    line: &'a dyn Fn(roxmltree::Node) -> u32,
}

/// Writes an element, its children and its end.
fn element(ctx: &Ctx, n: roxmltree::Node, out: &mut Vec<u8>) -> Result<(), String> {
    let (pool, line) = (ctx.pool, ctx.line);
    if n.tag_name().namespace().is_some() {
        return Err(format!(
            "line {}: namespaced elements are not supported",
            line(n)
        ));
    }
    let mut attrs = Vec::new();
    for attr in n.attributes() {
        let a = if attr.namespace() == Some(ANDROID_NS) {
            let info = &ctx.fw.attrs[attr.name()];
            let value = encode(info, attr.value(), pool, ctx.fw, ctx.own)
                .map_err(|e| format!("line {}: android:{}: {e}", line(n), attr.name()))?;
            Attribute {
                ns: pool.get(ANDROID_NS),
                name: pool.attr(info.id),
                id: info.id,
                value,
            }
        } else if attr.namespace().is_some() {
            return Err(format!(
                "line {}: only android: attributes may have a namespace",
                line(n)
            ));
        } else {
            let s = pool.get(attr.value());
            Attribute {
                ns: NO_INDEX,
                name: pool.get(attr.name()),
                id: u32::MAX,
                value: Value {
                    raw: s,
                    data_type: res::TYPE_STRING,
                    data: s,
                },
            }
        };
        attrs.push(a);
    }
    attrs.sort_by_key(|a| (a.id, a.name));
    let name = pool.get(n.tag_name().name());
    let mut ext = Vec::new();
    for v in [NO_INDEX, name] {
        ext.extend_from_slice(&v.to_le_bytes());
    }
    // attributeStart, attributeSize, attributeCount, idIndex, classIndex, styleIndex
    for v in [20u16, 20, attrs.len() as u16, 0, 0, 0] {
        ext.extend_from_slice(&v.to_le_bytes());
    }
    for a in &attrs {
        for v in [a.ns, a.name, a.value.raw] {
            ext.extend_from_slice(&v.to_le_bytes());
        }
        ext.extend_from_slice(&8u16.to_le_bytes());
        ext.push(0);
        ext.push(a.value.data_type);
        ext.extend_from_slice(&a.value.data.to_le_bytes());
    }
    node_raw(out, START_ELEMENT, line(n), &ext);
    for child in n.children().filter(|c| c.is_element()) {
        element(ctx, child, out)?;
    }
    node(out, END_ELEMENT, line(n), &[NO_INDEX, name]);
    Ok(())
}

fn node(out: &mut Vec<u8>, ty: u16, line: u32, words: &[u32]) {
    let ext: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    node_raw(out, ty, line, &ext);
}

/// ResXMLTree_node: header, line number, comment (none), then the extension.
fn node_raw(out: &mut Vec<u8>, ty: u16, line: u32, ext: &[u8]) {
    out.extend_from_slice(&res::chunk_header(ty, 16, 16 + ext.len() as u32));
    out.extend_from_slice(&line.to_le_bytes());
    out.extend_from_slice(&NO_INDEX.to_le_bytes());
    out.extend_from_slice(ext);
}

fn encode(
    attr: &res::Attr,
    text: &str,
    pool: &Pool,
    fw: &Framework,
    own: &HashMap<String, u32>,
) -> Result<Value, String> {
    let typed = |data_type, data| {
        Ok(Value {
            raw: NO_INDEX,
            data_type,
            data,
        })
    };
    let format = attr.format;
    if let Some(reference) = text.strip_prefix('@') {
        if format & res::FORMAT_REFERENCE == 0 {
            return Err(format!("`{text}`: this attribute takes no references"));
        }
        let id = match reference.strip_prefix("android:") {
            Some(name) => fw.ids.get(name),
            None => own.get(reference),
        };
        return match id {
            Some(&id) => typed(res::TYPE_REFERENCE, id),
            None => Err(format!("unknown resource `{text}`")),
        };
    }
    let symbol = |name: &str| {
        attr.symbols
            .iter()
            .find(|(s, _)| s == name.trim())
            .map(|s| s.1)
    };
    if format & res::FORMAT_ENUM != 0 {
        if let Some(v) = symbol(text) {
            return typed(res::TYPE_INT_DEC, v);
        }
    }
    if format & res::FORMAT_FLAGS != 0 {
        let parts: Option<Vec<u32>> = text.split('|').map(symbol).collect();
        if let Some(parts) = parts {
            return typed(res::TYPE_INT_HEX, parts.into_iter().fold(0, |a, b| a | b));
        }
    }
    if format & res::FORMAT_BOOLEAN != 0 {
        match text {
            "true" => return typed(res::TYPE_INT_BOOLEAN, 0xffff_ffff),
            "false" => return typed(res::TYPE_INT_BOOLEAN, 0),
            _ => {}
        }
    }
    if format & res::FORMAT_INTEGER != 0 {
        if let Some(hex) = text.strip_prefix("0x") {
            if let Ok(v) = u32::from_str_radix(hex, 16) {
                return typed(res::TYPE_INT_HEX, v);
            }
        } else if let Ok(v) = text.parse::<i32>() {
            return typed(res::TYPE_INT_DEC, v as u32);
        }
    }
    if format & res::FORMAT_STRING != 0 {
        let s = pool.get(text);
        return Ok(Value {
            raw: s,
            data_type: res::TYPE_STRING,
            data: s,
        });
    }
    let names: Vec<&str> = attr.symbols.iter().map(|s| s.0.as_str()).collect();
    Err(format!(
        "cannot encode `{text}` (format 0x{format:x}; names: {})",
        names.join(", ")
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::res::Attr;

    fn framework() -> Framework {
        let mut fw = Framework::default();
        let mut add = |name: &str, id, format, symbols: &[(&str, u32)]| {
            let symbols = symbols.iter().map(|(s, v)| (s.to_string(), *v)).collect();
            fw.attrs.insert(
                name.into(),
                Attr {
                    id,
                    format,
                    symbols,
                },
            );
        };
        add("name", 0x01010003, res::FORMAT_STRING, &[]);
        add("hasCode", 0x0101000c, res::FORMAT_BOOLEAN, &[]);
        add("versionCode", 0x0101021b, res::FORMAT_INTEGER, &[]);
        add(
            "screenOrientation",
            0x0101001e,
            res::FORMAT_ENUM,
            &[("sensorLandscape", 6)],
        );
        add(
            "configChanges",
            0x0101001f,
            res::FORMAT_FLAGS,
            &[("orientation", 0x80), ("keyboard", 0x10)],
        );
        add("icon", 0x01010002, res::FORMAT_REFERENCE, &[]);
        fw
    }

    #[test]
    fn compiles_a_manifest() {
        let xml = r#"<?xml version="1.0"?>
<!-- comment -->
<manifest xmlns:android="http://schemas.android.com/apk/res/android" package="a.b"
    android:versionCode="7">
  <application android:hasCode="false" android:icon="@mipmap/icon">
    <activity android:screenOrientation="sensorLandscape" android:name="name"
        android:configChanges="orientation|keyboard"/>
  </application>
</manifest>"#;
        let own = HashMap::from([("mipmap/icon".to_string(), 0x7f010000)]);
        let out = compile(xml, &framework(), &own).unwrap();
        assert_eq!(u16::from_le_bytes([out[0], out[1]]), XML);
        assert_eq!(
            u32::from_le_bytes(out[4..8].try_into().unwrap()) as usize,
            out.len()
        );
        let strings = res::read_string_pool(&out, 8).unwrap();
        // Attribute names first, by resource ID; "name" also appears again as a value.
        assert_eq!(
            &strings[..5],
            &[
                "icon",
                "name",
                "hasCode",
                "screenOrientation",
                "configChanges"
            ]
            .map(String::from)[..]
        );
        assert!(strings[5..].contains(&"name".to_string()));
        // Chunk sequence: pool, map, ns start, 3 starts, 3 ends, ns end.
        let mut at = 8;
        let mut types = Vec::new();
        while at < out.len() {
            types.push(u16::from_le_bytes([out[at], out[at + 1]]));
            at += u32::from_le_bytes(out[at + 4..at + 8].try_into().unwrap()) as usize;
        }
        assert_eq!(
            types,
            [
                1,
                RESOURCE_MAP,
                START_NAMESPACE,
                START_ELEMENT,
                START_ELEMENT,
                START_ELEMENT,
                END_ELEMENT,
                END_ELEMENT,
                END_ELEMENT,
                END_NAMESPACE
            ]
        );
        assert_eq!(at, out.len());
    }

    #[test]
    fn rejects_bad_values() {
        let fw = framework();
        let own = HashMap::new();
        let bad = r#"<manifest xmlns:android="http://schemas.android.com/apk/res/android"><a android:screenOrientation="sideways"/></manifest>"#;
        assert!(compile(bad, &fw, &own)
            .unwrap_err()
            .contains("sensorLandscape"));
        let unknown = r#"<manifest xmlns:android="http://schemas.android.com/apk/res/android"><a android:nope="1"/></manifest>"#;
        assert!(compile(unknown, &fw, &own)
            .unwrap_err()
            .contains("android:nope"));
    }
}
