// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

const BEGIN_MARKER: &str = "// BEGIN_WIRE_SCHEMA";
const END_MARKER: &str = "// END_WIRE_SCHEMA";
const SCHEMA_DOMAIN_PREFIX: &[u8] = b"bbwire-schema-v2:";

fn crc32c_castagnoli(bytes: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0x82F6_3B78 & mask);
        }
    }
    !crc
}

fn fnv1a_64(chunks: &[&[u8]]) -> u64 {
    let mut hash: u64 = 0xCBF2_9CE4_8422_2325;
    for chunk in chunks {
        for &b in *chunk {
            hash ^= u64::from(b);
            hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
        }
    }
    if hash == 0 { 1 } else { hash }
}

fn normalize_wire_schema(lib_rs: &str) -> Vec<u8> {
    let start = lib_rs
        .find(BEGIN_MARKER)
        .expect("crates/bbwire/src/lib.rs must contain // BEGIN_WIRE_SCHEMA")
        + BEGIN_MARKER.len();
    let tail = &lib_rs[start..];
    let end = tail
        .find(END_MARKER)
        .expect("crates/bbwire/src/lib.rs must contain // END_WIRE_SCHEMA");
    let block = &tail[..end];

    let mut normalized = Vec::with_capacity(SCHEMA_DOMAIN_PREFIX.len() + block.len());
    normalized.extend_from_slice(SCHEMA_DOMAIN_PREFIX);

    let mut attr_depth = 0usize;
    for raw_line in block.lines() {
        let code_part = raw_line.split("//").next().unwrap_or("");
        let bytes = code_part.as_bytes();
        let mut idx = 0usize;
        while idx < bytes.len() {
            if attr_depth > 0 {
                match bytes[idx] {
                    b'[' => attr_depth += 1,
                    b']' => attr_depth -= 1,
                    _ => {}
                }
                idx += 1;
                continue;
            }
            if bytes[idx] == b'#' && idx + 1 < bytes.len() && bytes[idx + 1] == b'[' {
                attr_depth = 1;
                idx += 2;
                continue;
            }
            if !bytes[idx].is_ascii_whitespace() {
                normalized.push(bytes[idx]);
            }
            idx += 1;
        }
    }
    assert_eq!(
        attr_depth, 0,
        "unterminated attribute inside WIRE_SCHEMA block"
    );
    normalized
}

fn resolve_git_revision(manifest_dir: &PathBuf) -> String {
    if let Ok(override_src) = env::var("BBWIRE_BUILD_ID_SOURCE")
        && !override_src.trim().is_empty()
    {
        return override_src;
    }

    match Command::new("git")
        .args(["rev-parse", "HEAD"])
        .current_dir(manifest_dir)
        .output()
    {
        Ok(out) if out.status.success() => {
            let rev = String::from_utf8_lossy(&out.stdout).trim().to_string();
            if rev.is_empty() {
                "nogit".to_string()
            } else {
                rev
            }
        }
        _ => "nogit".to_string(),
    }
}

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-env-changed=BBWIRE_BUILD_ID_SOURCE");

    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let lib_rs_path = manifest_dir.join("src").join("lib.rs");
    let lib_rs = fs::read_to_string(&lib_rs_path).expect("read crates/bbwire/src/lib.rs");

    let normalized_schema = normalize_wire_schema(&lib_rs);
    let raw_schema_hash = crc32c_castagnoli(&normalized_schema);
    let schema_hash = if raw_schema_hash == 0 {
        1
    } else {
        raw_schema_hash
    };

    let pkg_name = env::var("CARGO_PKG_NAME").unwrap_or_else(|_| "bbwire".to_string());
    let pkg_version = env::var("CARGO_PKG_VERSION").unwrap_or_else(|_| "0.0.0".to_string());
    let git_rev = resolve_git_revision(&manifest_dir);
    let schema_le = schema_hash.to_le_bytes();
    let build_id = fnv1a_64(&[
        pkg_name.as_bytes(),
        b":",
        pkg_version.as_bytes(),
        b":",
        git_rev.as_bytes(),
        b":",
        &schema_le,
    ]);

    println!("cargo:rustc-env=BBWIRE_SCHEMA_HASH_DEC={schema_hash}");
    println!("cargo:rustc-env=BBWIRE_BUILD_ID_DEC={build_id}");
}
