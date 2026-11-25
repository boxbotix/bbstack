// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

pub const BEGIN_MARKER: &str = "// BEGIN_WIRE_SCHEMA";
pub const END_MARKER: &str = "// END_WIRE_SCHEMA";
pub const SCHEMA_DOMAIN_PREFIX: &[u8] = b"bbwire-schema-v2:";

#[must_use]
pub fn crc32c_castagnoli(bytes: &[u8]) -> u32 {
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

#[must_use]
pub fn fnv1a_64(chunks: &[&[u8]]) -> u64 {
    let mut hash: u64 = 0xCBF2_9CE4_8422_2325;
    for chunk in chunks {
        for &b in *chunk {
            hash ^= u64::from(b);
            hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
        }
    }
    if hash == 0 { 1 } else { hash }
}

fn strip_rust_comments(block: &str) -> Vec<u8> {
    let bytes = block.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut idx = 0usize;
    let mut in_line_comment = false;
    let mut block_comment_depth = 0usize;
    let mut in_string = false;

    while idx < bytes.len() {
        if in_line_comment {
            if bytes[idx] == b'\n' {
                in_line_comment = false;
                out.push(b'\n');
            }
            idx += 1;
            continue;
        }

        if block_comment_depth > 0 {
            if idx + 1 < bytes.len() && bytes[idx] == b'/' && bytes[idx + 1] == b'*' {
                block_comment_depth += 1;
                idx += 2;
                continue;
            }
            if idx + 1 < bytes.len() && bytes[idx] == b'*' && bytes[idx + 1] == b'/' {
                block_comment_depth -= 1;
                idx += 2;
                continue;
            }
            idx += 1;
            continue;
        }

        if in_string {
            out.push(bytes[idx]);
            if bytes[idx] == b'\\' {
                assert!(
                    idx + 1 < bytes.len(),
                    "unterminated string escape inside WIRE_SCHEMA block"
                );
                out.push(bytes[idx + 1]);
                idx += 2;
                continue;
            }
            if bytes[idx] == b'"' {
                in_string = false;
            }
            idx += 1;
            continue;
        }

        if idx + 1 < bytes.len() && bytes[idx] == b'/' && bytes[idx + 1] == b'/' {
            in_line_comment = true;
            idx += 2;
            continue;
        }
        if idx + 1 < bytes.len() && bytes[idx] == b'/' && bytes[idx + 1] == b'*' {
            block_comment_depth = 1;
            idx += 2;
            continue;
        }
        if bytes[idx] == b'"' {
            in_string = true;
            out.push(b'"');
            idx += 1;
            continue;
        }

        out.push(bytes[idx]);
        idx += 1;
    }

    assert_eq!(
        block_comment_depth, 0,
        "unterminated /* ... */ block comment inside WIRE_SCHEMA block"
    );
    assert!(
        !in_string,
        "unterminated string literal inside WIRE_SCHEMA block"
    );
    out
}

fn compact_non_string_whitespace(bytes: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bytes.len());
    let mut idx = 0usize;
    let mut in_string = false;
    while idx < bytes.len() {
        let b = bytes[idx];
        if in_string {
            out.push(b);
            if b == b'\\' && idx + 1 < bytes.len() {
                out.push(bytes[idx + 1]);
                idx += 2;
                continue;
            }
            if b == b'"' {
                in_string = false;
            }
            idx += 1;
            continue;
        }
        if b == b'"' {
            in_string = true;
            out.push(b);
        } else if !b.is_ascii_whitespace() {
            out.push(b);
        }
        idx += 1;
    }
    out
}

/// Returns `true` only for non-wire documentation, lint, and trait-derive attributes whose
/// presence or formatting cannot alter `postcard` / `serde` wire serialization or memory layout.
///
/// Any serialization- or layout-affecting attribute (`#[serde(...)]`, `#[repr(...)]`,
/// `#[cfg(...)]`, `#[non_exhaustive]`, etc.) returns `false` and is included verbatim in the
/// normalized schema hash input.
fn is_benign_non_wire_attr(compact_attr: &[u8]) -> bool {
    compact_attr.starts_with(b"derive(")
        || compact_attr == b"must_use"
        || compact_attr.starts_with(b"must_use=")
        || compact_attr.starts_with(b"must_use(")
        || compact_attr.starts_with(b"doc=")
        || compact_attr.starts_with(b"doc(")
        || compact_attr.starts_with(b"allow(")
        || compact_attr.starts_with(b"warn(")
        || compact_attr.starts_with(b"deny(")
        || compact_attr.starts_with(b"forbid(")
}

#[must_use]
pub fn normalize_wire_schema(lib_rs: &str) -> Vec<u8> {
    let start = lib_rs
        .find(BEGIN_MARKER)
        .expect("crates/bbwire/src/lib.rs must contain // BEGIN_WIRE_SCHEMA")
        + BEGIN_MARKER.len();
    let tail = &lib_rs[start..];
    let end = tail
        .find(END_MARKER)
        .expect("crates/bbwire/src/lib.rs must contain // END_WIRE_SCHEMA");
    let block = &tail[..end];

    let stripped = strip_rust_comments(block);
    let mut normalized = Vec::with_capacity(SCHEMA_DOMAIN_PREFIX.len() + stripped.len());
    normalized.extend_from_slice(SCHEMA_DOMAIN_PREFIX);

    let mut idx = 0usize;
    let mut in_string = false;
    while idx < stripped.len() {
        let b = stripped[idx];
        if in_string {
            normalized.push(b);
            if b == b'\\' && idx + 1 < stripped.len() {
                normalized.push(stripped[idx + 1]);
                idx += 2;
                continue;
            }
            if b == b'"' {
                in_string = false;
            }
            idx += 1;
            continue;
        }

        if b == b'"' {
            in_string = true;
            normalized.push(b'"');
            idx += 1;
            continue;
        }

        if b == b'#' {
            let mut look = idx + 1;
            while look < stripped.len() && stripped[look].is_ascii_whitespace() {
                look += 1;
            }
            let mut is_inner = false;
            if look < stripped.len() && stripped[look] == b'!' {
                is_inner = true;
                look += 1;
                while look < stripped.len() && stripped[look].is_ascii_whitespace() {
                    look += 1;
                }
            }
            if look < stripped.len() && stripped[look] == b'[' {
                let body_start = look + 1;
                let mut cursor = body_start;
                let mut depth = 1usize;
                let mut attr_in_str = false;
                while cursor < stripped.len() && depth > 0 {
                    let ch = stripped[cursor];
                    if attr_in_str {
                        if ch == b'\\' && cursor + 1 < stripped.len() {
                            cursor += 2;
                            continue;
                        }
                        if ch == b'"' {
                            attr_in_str = false;
                        }
                        cursor += 1;
                        continue;
                    }
                    match ch {
                        b'"' => attr_in_str = true,
                        b'[' => depth += 1,
                        b']' => depth -= 1,
                        _ => {}
                    }
                    cursor += 1;
                }
                assert_eq!(depth, 0, "unterminated attribute inside WIRE_SCHEMA block");
                let body_end = cursor - 1;
                let compact_attr = compact_non_string_whitespace(&stripped[body_start..body_end]);
                if is_inner || !is_benign_non_wire_attr(&compact_attr) {
                    normalized.push(b'#');
                    if is_inner {
                        normalized.push(b'!');
                    }
                    normalized.push(b'[');
                    normalized.extend_from_slice(&compact_attr);
                    normalized.push(b']');
                }
                idx = cursor;
                continue;
            }
        }

        if !b.is_ascii_whitespace() {
            normalized.push(b);
        }
        idx += 1;
    }

    normalized
}

#[must_use]
pub fn compute_wire_schema_hash(lib_rs: &str) -> u32 {
    let normalized_schema = normalize_wire_schema(lib_rs);
    let raw_schema_hash = crc32c_castagnoli(&normalized_schema);
    if raw_schema_hash == 0 {
        1
    } else {
        raw_schema_hash
    }
}

fn run_git_path_query(manifest_dir: &Path, flag: &str) -> Option<PathBuf> {
    let out = Command::new("git")
        .args(["rev-parse", flag])
        .current_dir(manifest_dir)
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let raw = String::from_utf8_lossy(&out.stdout).trim().to_string();
    if raw.is_empty() {
        return None;
    }
    let candidate = PathBuf::from(raw);
    Some(if candidate.is_absolute() {
        candidate
    } else {
        manifest_dir.join(candidate)
    })
}

fn push_unique_path(paths: &mut Vec<PathBuf>, candidate: PathBuf) {
    if !paths.contains(&candidate) {
        paths.push(candidate);
    }
}

/// Discovers the exact existing Git metadata paths (`HEAD`, resolved symbolic ref or its deepest
/// existing ancestor directory under `refs/` when packed, and `packed-refs`) across both standard
/// `.git` checkouts and linked `git worktree` (`commondir`) layouts so Cargo re-runs `build.rs`
/// whenever `HEAD` advances outside `crates/bbwire`.
#[must_use]
pub fn git_rerun_paths(manifest_dir: &Path) -> Vec<PathBuf> {
    let mut paths = Vec::new();
    let Some(git_dir) = run_git_path_query(manifest_dir, "--git-dir") else {
        return paths;
    };
    let git_common_dir =
        run_git_path_query(manifest_dir, "--git-common-dir").unwrap_or_else(|| git_dir.clone());

    let head_path = git_dir.join("HEAD");
    if head_path.exists() {
        push_unique_path(&mut paths, head_path.clone());
        if let Ok(head_contents) = fs::read_to_string(&head_path)
            && let Some(ref_rel) = head_contents.trim().strip_prefix("ref:")
        {
            let ref_rel = ref_rel.trim().trim_start_matches('/');
            if !ref_rel.is_empty() {
                let common_ref = git_common_dir.join(ref_rel);
                if common_ref.exists() {
                    push_unique_path(&mut paths, common_ref);
                } else {
                    // When a branch ref lives only in `packed-refs`, watch its deepest existing
                    // ancestor directory under `git_common_dir/refs` so `git commit` creating the
                    // loose ref triggers a rebuild without passing a nonexistent file to Cargo.
                    let refs_root = git_common_dir.join("refs");
                    let mut ancestor = common_ref.parent();
                    while let Some(dir) = ancestor {
                        if dir.exists() {
                            if dir.starts_with(&refs_root) {
                                push_unique_path(&mut paths, dir.to_path_buf());
                            }
                            break;
                        }
                        if dir == git_common_dir {
                            break;
                        }
                        ancestor = dir.parent();
                    }
                }

                if git_dir != git_common_dir {
                    let local_ref = git_dir.join(ref_rel);
                    if local_ref.exists() {
                        push_unique_path(&mut paths, local_ref);
                    }
                }
            }
        }
    }

    let packed_refs = git_common_dir.join("packed-refs");
    if packed_refs.exists() {
        push_unique_path(&mut paths, packed_refs);
    }

    paths
}

#[must_use]
pub fn resolve_git_revision_with_override(
    manifest_dir: &Path,
    build_id_source_override: Option<&str>,
) -> String {
    if let Some(override_src) = build_id_source_override
        && !override_src.trim().is_empty()
    {
        return override_src.to_string();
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

#[must_use]
pub fn resolve_git_revision(manifest_dir: &Path) -> String {
    let override_env = env::var("BBWIRE_BUILD_ID_SOURCE").ok();
    resolve_git_revision_with_override(manifest_dir, override_env.as_deref())
}
