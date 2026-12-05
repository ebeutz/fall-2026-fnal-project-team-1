//! The signing key and its certificate.
//!
//! A key is a PKCS#8 PEM file (ECDSA P-256 or RSA) with an X.509 certificate (PEM or DER).
//! When none is given, a debug key is generated once into a directory and reused: Android
//! only updates an installed app with an APK signed by the same key, so a new key per build
//! would force an uninstall (and lose the app's files) on every update.

use ring::rand::{SecureRandom, SystemRandom};
use ring::signature::{self, EcdsaKeyPair, KeyPair, RsaKeyPair};
use std::path::Path;

/// APK signature algorithm IDs (ApkSigningBlockUtils in apksig).
pub const RSA_PKCS1_SHA256: u32 = 0x0103;
pub const ECDSA_SHA256: u32 = 0x0201;

pub enum Private {
    Ec(EcdsaKeyPair),
    Rsa(RsaKeyPair),
}

pub struct SigningKey {
    private: Private,
    /// The certificate, DER.
    pub cert: Vec<u8>,
    /// SubjectPublicKeyInfo, DER (taken from the certificate).
    pub public_key: Vec<u8>,
}

impl SigningKey {
    pub fn algorithm(&self) -> u32 {
        match self.private {
            Private::Ec(_) => ECDSA_SHA256,
            Private::Rsa(_) => RSA_PKCS1_SHA256,
        }
    }

    pub fn sign(&self, data: &[u8]) -> Result<Vec<u8>, String> {
        let rng = SystemRandom::new();
        match &self.private {
            Private::Ec(k) => k
                .sign(&rng, data)
                .map(|s| s.as_ref().to_vec())
                .map_err(|_| "ECDSA signing failed".to_string()),
            Private::Rsa(k) => {
                let mut sig = vec![0; k.public().modulus_len()];
                k.sign(&signature::RSA_PKCS1_SHA256, &rng, data, &mut sig)
                    .map_err(|_| "RSA signing failed".to_string())?;
                Ok(sig)
            }
        }
    }

    /// Loads a key and certificate given by the user.
    pub fn load(key_path: &Path, cert_path: &Path) -> Result<SigningKey, String> {
        let key_text =
            std::fs::read(key_path).map_err(|e| format!("{}: {e}", key_path.display()))?;
        let cert_bytes =
            std::fs::read(cert_path).map_err(|e| format!("{}: {e}", cert_path.display()))?;
        let private =
            parse_private(&key_text).map_err(|e| format!("{}: {e}", key_path.display()))?;
        // PEM wherever its block starts: after `openssl pkcs12`'s "Bag Attributes" lines,
        // or a blank line and CRLFs pasted into a CI secret (these were read as DER).
        let cert = if cert_bytes.windows(11).any(|w| w == b"-----BEGIN ") {
            pem_decode(&cert_bytes, "CERTIFICATE")
                .map_err(|e| format!("{}: {e}", cert_path.display()))?
        } else {
            cert_bytes
        };
        let public_key =
            cert_public_key(&cert).map_err(|e| format!("{}: {e}", cert_path.display()))?;
        let key = SigningKey {
            private,
            cert,
            public_key,
        };
        if !key.matches_certificate() {
            return Err(format!(
                "{} is not the key of the certificate {}",
                key_path.display(),
                cert_path.display()
            ));
        }
        Ok(key)
    }

    /// Loads `debug-key.pem` and `debug-cert.pem` from `dir`, generating them the first time.
    pub fn debug(dir: &Path) -> Result<SigningKey, String> {
        let key_path = dir.join("debug-key.pem");
        let cert_path = dir.join("debug-cert.pem");
        if !key_path.exists() {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
            let (pkcs8, cert) = generate()?;
            write_private(&key_path, pem_encode(&pkcs8, "PRIVATE KEY").as_bytes())?;
            std::fs::write(&cert_path, pem_encode(&cert, "CERTIFICATE"))
                .map_err(|e| format!("{}: {e}", cert_path.display()))?;
            eprintln!(
                "apkpack: generated a debug signing key in {}",
                dir.display()
            );
        }
        SigningKey::load(&key_path, &cert_path)
    }

    fn matches_certificate(&self) -> bool {
        let Some(bits) = spki_key_bits(&self.public_key) else {
            return false;
        };
        match &self.private {
            Private::Ec(k) => bits == k.public_key().as_ref(),
            Private::Rsa(k) => bits == k.public_key().as_ref(),
        }
    }
}

fn parse_private(text: &[u8]) -> Result<Private, String> {
    let rng = SystemRandom::new();
    if let Ok(der) = pem_decode(text, "PRIVATE KEY") {
        if let Ok(k) =
            EcdsaKeyPair::from_pkcs8(&signature::ECDSA_P256_SHA256_ASN1_SIGNING, &der, &rng)
        {
            return Ok(Private::Ec(k));
        }
        return RsaKeyPair::from_pkcs8(&der).map(Private::Rsa).map_err(|e| {
            format!("unsupported PKCS#8 key ({e}): use ECDSA P-256 or RSA 2048-4096")
        });
    }
    if let Ok(der) = pem_decode(text, "RSA PRIVATE KEY") {
        return RsaKeyPair::from_der(&der)
            .map(Private::Rsa)
            .map_err(|e| format!("bad RSA key: {e}"));
    }
    Err(
        "expected a PEM `PRIVATE KEY` (PKCS#8) or `RSA PRIVATE KEY`; convert other keys with \
         `openssl pkcs8 -topk8 -nocrypt -in key.pem -out key-pkcs8.pem`"
            .into(),
    )
}

fn write_private(path: &Path, data: &[u8]) -> Result<(), String> {
    use std::io::Write;
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    let mut f = options
        .open(path)
        .map_err(|e| format!("{}: {e}", path.display()))?;
    f.write_all(data)
        .map_err(|e| format!("{}: {e}", path.display()))
}

/// A new ECDSA P-256 key (PKCS#8) and a self-signed certificate for it. The certificate's
/// dates do not matter to Android, which never checks them for APK signatures.
fn generate() -> Result<(Vec<u8>, Vec<u8>), String> {
    let rng = SystemRandom::new();
    let alg = &signature::ECDSA_P256_SHA256_ASN1_SIGNING;
    let pkcs8 = EcdsaKeyPair::generate_pkcs8(alg, &rng).map_err(|_| "key generation failed")?;
    let pair = EcdsaKeyPair::from_pkcs8(alg, pkcs8.as_ref(), &rng).map_err(|_| "bad new key")?;

    const EC_PUBLIC_KEY: &[u8] = &[0x2a, 0x86, 0x48, 0xce, 0x3d, 0x02, 0x01];
    const PRIME256V1: &[u8] = &[0x2a, 0x86, 0x48, 0xce, 0x3d, 0x03, 0x01, 0x07];
    const ECDSA_WITH_SHA256: &[u8] = &[0x2a, 0x86, 0x48, 0xce, 0x3d, 0x04, 0x03, 0x02];
    const COMMON_NAME: &[u8] = &[0x55, 0x04, 0x03];

    let mut serial = [0u8; 16];
    rng.fill(&mut serial).map_err(|_| "no randomness")?;
    serial[0] &= 0x7f; // positive
    serial[0] |= 0x40; // and minimally encoded
    let sig_alg = der(0x30, &der(0x06, ECDSA_WITH_SHA256));
    let name = der(
        0x30,
        &der(
            0x31,
            &der(
                0x30,
                &[der(0x06, COMMON_NAME), der(0x0c, b"Robocar debug")].concat(),
            ),
        ),
    );
    let validity = der(
        0x30,
        &[der(0x17, b"260101000000Z"), der(0x18, b"20751231235959Z")].concat(),
    );
    let mut bits = vec![0u8];
    bits.extend_from_slice(pair.public_key().as_ref());
    let spki = der(
        0x30,
        &[
            der(
                0x30,
                &[der(0x06, EC_PUBLIC_KEY), der(0x06, PRIME256V1)].concat(),
            ),
            der(0x03, &bits),
        ]
        .concat(),
    );
    // Version 1 (no version field, no extensions) is enough for an APK signing certificate.
    let tbs = der(
        0x30,
        &[
            der(0x02, &serial),
            sig_alg.clone(),
            name.clone(),
            validity,
            name,
            spki,
        ]
        .concat(),
    );
    let sig = pair.sign(&rng, &tbs).map_err(|_| "signing failed")?;
    let mut sig_bits = vec![0u8];
    sig_bits.extend_from_slice(sig.as_ref());
    let cert = der(0x30, &[tbs, sig_alg, der(0x03, &sig_bits)].concat());
    Ok((pkcs8.as_ref().to_vec(), cert))
}

/// One DER TLV.
fn der(tag: u8, content: &[u8]) -> Vec<u8> {
    let mut out = vec![tag];
    let n = content.len();
    if n < 0x80 {
        out.push(n as u8);
    } else {
        let bytes = n.to_be_bytes();
        let skip = bytes.iter().take_while(|&&b| b == 0).count();
        out.push(0x80 | (bytes.len() - skip) as u8);
        out.extend_from_slice(&bytes[skip..]);
    }
    out.extend_from_slice(content);
    out
}

/// One DER TLV split off the front of some data: (tag, content, the whole TLV, the rest).
type Tlv<'a> = (u8, &'a [u8], &'a [u8], &'a [u8]);

fn der_next(data: &[u8]) -> Option<Tlv<'_>> {
    let tag = *data.first()?;
    let first = *data.get(1)? as usize;
    let (len, head) = if first < 0x80 {
        (first, 2)
    } else {
        let n = first & 0x7f;
        if n == 0 || n > 4 {
            return None;
        }
        let len = data
            .get(2..2 + n)?
            .iter()
            .fold(0usize, |a, &b| a << 8 | b as usize);
        (len, 2 + n)
    };
    let end = head.checked_add(len)?;
    Some((tag, data.get(head..end)?, &data[..end], &data[end..]))
}

/// The SubjectPublicKeyInfo of a certificate.
pub fn cert_public_key(cert: &[u8]) -> Result<Vec<u8>, String> {
    let bad = || "not an X.509 certificate".to_string();
    let (_, cert, _, _) = der_next(cert).ok_or_else(bad)?;
    let (_, mut tbs, _, _) = der_next(cert).ok_or_else(bad)?;
    if tbs.first() == Some(&0xa0) {
        tbs = der_next(tbs).ok_or_else(bad)?.3; // [0] version
    }
    // serial, signature algorithm, issuer, validity, subject
    for _ in 0..5 {
        tbs = der_next(tbs).ok_or_else(bad)?.3;
    }
    Ok(der_next(tbs).ok_or_else(bad)?.2.to_vec())
}

/// The key bits of a SubjectPublicKeyInfo (EC point or RSAPublicKey DER).
fn spki_key_bits(spki: &[u8]) -> Option<&[u8]> {
    let (_, content, _, _) = der_next(spki)?;
    let (_, _, _, rest) = der_next(content)?; // algorithm
    let (tag, bits, _, _) = der_next(rest)?;
    (tag == 0x03 && bits.first() == Some(&0)).then(|| &bits[1..])
}

/// Which signature verification algorithm a SubjectPublicKeyInfo needs (for `verify`).
pub fn verification_algorithm(
    algorithm: u32,
) -> Option<&'static dyn signature::VerificationAlgorithm> {
    match algorithm {
        ECDSA_SHA256 => Some(&signature::ECDSA_P256_SHA256_ASN1),
        RSA_PKCS1_SHA256 => Some(&signature::RSA_PKCS1_2048_8192_SHA256),
        _ => None,
    }
}

pub fn public_key_bits(spki: &[u8]) -> Option<&[u8]> {
    spki_key_bits(spki)
}

const B64: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

pub fn pem_encode(der: &[u8], label: &str) -> String {
    let mut b64 = String::new();
    for chunk in der.chunks(3) {
        let n = chunk
            .iter()
            .enumerate()
            .fold(0u32, |a, (i, &b)| a | (b as u32) << (16 - 8 * i));
        for i in 0..4 {
            if i <= chunk.len() {
                b64.push(B64[(n >> (18 - 6 * i) & 63) as usize] as char);
            } else {
                b64.push('=');
            }
        }
    }
    let mut out = format!("-----BEGIN {label}-----\n");
    for line in b64.as_bytes().chunks(64) {
        out.push_str(std::str::from_utf8(line).unwrap());
        out.push('\n');
    }
    out.push_str(&format!("-----END {label}-----\n"));
    out
}

pub fn pem_decode(text: &[u8], label: &str) -> Result<Vec<u8>, String> {
    let text = String::from_utf8_lossy(text);
    let begin = format!("-----BEGIN {label}-----");
    let end = format!("-----END {label}-----");
    let start = text
        .find(&begin)
        .ok_or_else(|| format!("no `{begin}` block"))?
        + begin.len();
    let stop = start
        + text[start..]
            .find(&end)
            .ok_or_else(|| format!("no `{end}`"))?;
    let mut out = Vec::new();
    let (mut acc, mut bits) = (0u32, 0);
    for c in text[start..stop].bytes() {
        let v = match c {
            b'=' => break,
            c if c.is_ascii_whitespace() => continue,
            c => B64.iter().position(|&b| b == c).ok_or("bad base64")? as u32,
        };
        acc = acc << 6 | v;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pem_round_trip() {
        for n in 0..10 {
            let data: Vec<u8> = (0..n * 37).map(|i| (i * 7) as u8).collect();
            assert_eq!(
                pem_decode(pem_encode(&data, "X").as_bytes(), "X").unwrap(),
                data
            );
        }
    }

    #[test]
    fn generated_key_matches_its_certificate() {
        let dir = std::env::temp_dir().join(format!("apkpack-key-{}", std::process::id()));
        let key = SigningKey::debug(&dir).unwrap();
        assert_eq!(key.algorithm(), ECDSA_SHA256);
        // Reused, not regenerated.
        assert_eq!(SigningKey::debug(&dir).unwrap().cert, key.cert);
        let sig = key.sign(b"hello").unwrap();
        let public = signature::UnparsedPublicKey::new(
            verification_algorithm(ECDSA_SHA256).unwrap(),
            public_key_bits(&key.public_key).unwrap(),
        );
        public.verify(b"hello", &sig).unwrap();
        std::fs::remove_dir_all(dir).unwrap();
    }
}
