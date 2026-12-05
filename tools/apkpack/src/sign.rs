//! APK Signature Schemes v2 and v3 (https://source.android.com/docs/security/features/apksigning/v2).
//!
//! The signature covers the zip in 1 MiB chunks (entries, central directory, end record) and
//! lives in the APK Signing Block, inserted between the entries and the central directory.
//! v2 is what Android 7-8.1 checks; v3 (Android 9+) is the same with an SDK range, and the v2
//! signer says so (stripping protection) so the v3 block cannot be removed unnoticed.
//! No v1 (JAR) signature: the app needs Android 9 (API 28) or newer anyway.

use crate::key::{self, SigningKey};
use crate::zip;
use ring::digest::{Context, SHA256};

const V2_ID: u32 = 0x7109_871a;
const V3_ID: u32 = 0xf053_68c0;
const PADDING_ID: u32 = 0x4272_6577;
const STRIPPING_PROTECTION: u32 = 0xbeef_f00d;
const MAGIC: &[u8; 16] = b"APK Sig Block 42";
const CHUNK: usize = 1 << 20;
/// v3 covers Android 9 (API 28) and later.
const V3_MIN_SDK: u32 = 28;
const V3_MAX_SDK: u32 = i32::MAX as u32;

/// A u32-length-prefixed blob.
fn lp(data: &[u8]) -> Vec<u8> {
    let mut out = (data.len() as u32).to_le_bytes().to_vec();
    out.extend_from_slice(data);
    out
}

/// The chunked SHA-256 digest of the three sections.
fn content_digest(sections: [&[u8]; 3]) -> Vec<u8> {
    let count: usize = sections.iter().map(|s| s.len().div_ceil(CHUNK)).sum();
    let mut top = Context::new(&SHA256);
    top.update(&[0x5a]);
    top.update(&(count as u32).to_le_bytes());
    for section in sections {
        for chunk in section.chunks(CHUNK) {
            let mut c = Context::new(&SHA256);
            c.update(&[0xa5]);
            c.update(&(chunk.len() as u32).to_le_bytes());
            c.update(chunk);
            top.update(c.finish().as_ref());
        }
    }
    top.finish().as_ref().to_vec()
}

/// One signer: signed data, then (v3) the SDK range, the signature and the public key.
fn signer(key: &SigningKey, digest: &[u8], v3: bool) -> Result<Vec<u8>, String> {
    let alg = key.algorithm();
    let digests = lp(&[alg.to_le_bytes().to_vec(), lp(digest)].concat());
    let mut signed = lp(&digests);
    signed.extend(lp(&lp(&key.cert)));
    if v3 {
        signed.extend_from_slice(&V3_MIN_SDK.to_le_bytes());
        signed.extend_from_slice(&V3_MAX_SDK.to_le_bytes());
        signed.extend(lp(&[])); // no additional attributes
    } else {
        let attr = [STRIPPING_PROTECTION.to_le_bytes(), 3u32.to_le_bytes()].concat();
        signed.extend(lp(&lp(&attr)));
    }
    let sig = key.sign(&signed)?;
    let mut out = lp(&signed);
    if v3 {
        out.extend_from_slice(&V3_MIN_SDK.to_le_bytes());
        out.extend_from_slice(&V3_MAX_SDK.to_le_bytes());
    }
    out.extend(lp(&lp(&[alg.to_le_bytes().to_vec(), lp(&sig)].concat())));
    out.extend(lp(&key.public_key));
    Ok(lp(&lp(&out)))
}

/// Signs an unsigned zip.
pub fn sign(zip_bytes: &[u8], key: &SigningKey) -> Result<Vec<u8>, String> {
    let (eocd, cd, cd_size, _) = zip::find_eocd(zip_bytes).ok_or("not a zip file")?;
    if cd + cd_size != eocd {
        return Err("the central directory does not end at the end record".into());
    }
    let digest = content_digest([&zip_bytes[..cd], &zip_bytes[cd..eocd], &zip_bytes[eocd..]]);

    let mut pairs = Vec::new();
    for (id, value) in [
        (V2_ID, signer(key, &digest, false)?),
        (V3_ID, signer(key, &digest, true)?),
    ] {
        pairs.extend_from_slice(&((value.len() + 4) as u64).to_le_bytes());
        pairs.extend_from_slice(&id.to_le_bytes());
        pairs.extend_from_slice(&value);
    }
    // Pad the block to a multiple of 4096 bytes, as apksigner does (for fs-verity).
    let unpadded = 8 + pairs.len() + 8 + 16;
    let mut pad = (4096 - unpadded % 4096) % 4096;
    if pad != 0 && pad < 12 {
        pad += 4096;
    }
    if pad != 0 {
        pairs.extend_from_slice(&((pad - 8) as u64).to_le_bytes());
        pairs.extend_from_slice(&PADDING_ID.to_le_bytes());
        pairs.resize(pairs.len() + pad - 12, 0);
    }
    let size = (pairs.len() + 8 + 16) as u64;
    let mut block = size.to_le_bytes().to_vec();
    block.extend_from_slice(&pairs);
    block.extend_from_slice(&size.to_le_bytes());
    block.extend_from_slice(MAGIC);

    let mut out = Vec::with_capacity(zip_bytes.len() + block.len());
    out.extend_from_slice(&zip_bytes[..cd]);
    out.extend_from_slice(&block);
    out.extend_from_slice(&zip_bytes[cd..]);
    let new_cd = (cd + block.len()) as u32;
    let eocd = eocd + block.len();
    out[eocd + 16..eocd + 20].copy_from_slice(&new_cd.to_le_bytes());
    Ok(out)
}

pub fn sha256_hex(data: &[u8]) -> String {
    ring::digest::digest(&SHA256, data)
        .as_ref()
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect()
}

/// What `verify` found.
pub struct Verified {
    pub schemes: Vec<&'static str>,
    pub cert_sha256: String,
}

fn bad_block() -> String {
    "malformed APK Signing Block".to_string()
}

fn take_lp<'a>(data: &mut &'a [u8]) -> Result<&'a [u8], String> {
    let len = u32_le(data).ok_or_else(bad_block)? as usize;
    let out = data
        .get(4..)
        .and_then(|d| d.get(..len))
        .ok_or("truncated signature block")?;
    *data = &data[4 + len..];
    Ok(out)
}

fn u32_le(data: &[u8]) -> Option<u32> {
    Some(u32::from_le_bytes(data.get(..4)?.try_into().ok()?))
}

fn u64_le(data: &[u8]) -> Option<u64> {
    Some(u64::from_le_bytes(data.get(..8)?.try_into().ok()?))
}

/// Checks the v2 and v3 signatures of a signed APK: digests and signatures, that both
/// schemes are there and that they name the same certificate.
///
/// Every length and offset in the APK is checked before it is used: a damaged file is an
/// error, never a panic (it used to panic on short or out-of-range lengths in the block).
pub fn verify(apk: &[u8]) -> Result<Verified, String> {
    let (eocd, cd, _, _) = zip::find_eocd(apk).ok_or("not a zip file")?;
    if cd < 16 + 8 || cd > eocd || &apk[cd - 16..cd] != MAGIC {
        return Err("no APK Signing Block".into());
    }
    // The block: its size (u64), the pairs, its size again, the magic. The size counts
    // everything but the first size field.
    let size =
        usize::try_from(u64_le(&apk[cd - 24..]).ok_or_else(bad_block)?).map_err(|_| bad_block())?;
    if size < 24 || size > cd - 8 {
        return Err("bad signing block size".into());
    }
    let start = cd - size - 8;
    if u64_le(&apk[start..]) != Some(size as u64) {
        return Err("signing block sizes disagree".into());
    }
    let mut eocd_copy = apk[eocd..].to_vec();
    eocd_copy[16..20].copy_from_slice(&(start as u32).to_le_bytes());
    let digest = content_digest([&apk[..start], &apk[cd..eocd], &eocd_copy]);

    let mut pairs = &apk[start + 8..cd - 24];
    let mut result = Verified {
        schemes: Vec::new(),
        cert_sha256: String::new(),
    };
    while !pairs.is_empty() {
        let len = usize::try_from(u64_le(pairs).ok_or("bad pair")?).map_err(|_| "bad pair")?;
        let pair = pairs
            .get(8..)
            .and_then(|p| p.get(..len))
            .ok_or("bad pair")?;
        pairs = &pairs[8 + len..];
        let id = u32_le(pair).ok_or("bad pair")?;
        let v3 = match id {
            V2_ID => false,
            V3_ID => true,
            _ => continue,
        };
        let mut signers = &pair[4..];
        let mut signers = take_lp(&mut signers)?;
        let mut signer = take_lp(&mut signers)?;
        let signed = take_lp(&mut signer)?;
        if v3 {
            signer = signer.get(8..).ok_or_else(bad_block)?;
        }
        let mut sigs = take_lp(&mut signer)?;
        let public_key = take_lp(&mut signer)?;
        let mut sig = take_lp(&mut sigs)?;
        let alg = u32_le(sig).ok_or_else(bad_block)?;
        sig = &sig[4..];
        let sig = take_lp(&mut sig)?;
        let verifier = key::verification_algorithm(alg).ok_or("unsupported signature algorithm")?;
        let bits = key::public_key_bits(public_key).ok_or("bad public key")?;
        ring::signature::UnparsedPublicKey::new(verifier, bits)
            .verify(signed, sig)
            .map_err(|_| "signature does not verify")?;
        let mut s = signed;
        let mut digests = take_lp(&mut s)?;
        let mut d = take_lp(&mut digests)?;
        d = d.get(4..).ok_or_else(bad_block)?;
        if take_lp(&mut d)? != digest.as_slice() {
            return Err("content digest mismatch: the APK was changed after signing".into());
        }
        let mut certs = take_lp(&mut s)?;
        let cert = take_lp(&mut certs)?;
        if key::cert_public_key(cert)? != public_key {
            return Err("the certificate's key is not the signer's key".into());
        }
        let hash = sha256_hex(cert);
        if !result.cert_sha256.is_empty() && result.cert_sha256 != hash {
            return Err("v2 and v3 name different certificates".into());
        }
        result.cert_sha256 = hash;
        result.schemes.push(if v3 { "v3" } else { "v2" });
    }
    // apkpack always writes both. One missing (its pair id damaged, or the pair cut out)
    // used to pass as "v3 verified".
    for scheme in ["v2", "v3"] {
        if !result.schemes.contains(&scheme) {
            return Err(format!("no {scheme} signature"));
        }
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sign_and_verify() {
        let dir = std::env::temp_dir().join(format!("apkpack-sign-{}", std::process::id()));
        let key = SigningKey::debug(&dir).unwrap();
        let mut w = zip::ZipWriter::new();
        w.add("a", &vec![1u8; 3 << 20], zip::Store::Aligned(4))
            .unwrap();
        w.add("b", b"bbb", zip::Store::Compressed).unwrap();
        let signed = sign(&w.finish().unwrap(), &key).unwrap();
        let v = verify(&signed).unwrap();
        assert_eq!(v.schemes, ["v2", "v3"]);
        // Still a valid zip, and the block keeps 4096-byte alignment of what follows.
        let entries = zip::entries(&signed).unwrap();
        assert_eq!(zip::read(&signed, &entries[1]).unwrap(), b"bbb");
        let (_, cd, _, _) = zip::find_eocd(&signed).unwrap();
        let block_start =
            entries.last().unwrap().data_offset as usize + entries[1].compressed_size as usize;
        assert_eq!((cd - block_start) % 4096, 0);
        // Any change breaks it.
        let mut tampered = signed.clone();
        tampered[entries[0].data_offset as usize + 10] ^= 1;
        assert!(verify(&tampered).is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }
}
