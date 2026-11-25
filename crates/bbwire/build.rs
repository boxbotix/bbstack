// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::env;
use std::fs;
use std::path::PathBuf;

#[path = "build_support.rs"]
mod build_support;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=build_support.rs");
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-env-changed=BBWIRE_BUILD_ID_SOURCE");

    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    for git_dep in build_support::git_rerun_paths(&manifest_dir) {
        println!("cargo:rerun-if-changed={}", git_dep.display());
    }

    let lib_rs_path = manifest_dir.join("src").join("lib.rs");
    let lib_rs = fs::read_to_string(&lib_rs_path).expect("read crates/bbwire/src/lib.rs");

    let schema_hash = build_support::compute_wire_schema_hash(&lib_rs);

    let pkg_name = env::var("CARGO_PKG_NAME").unwrap_or_else(|_| "bbwire".to_string());
    let pkg_version = env::var("CARGO_PKG_VERSION").unwrap_or_else(|_| "0.0.0".to_string());
    let git_rev = build_support::resolve_git_revision(&manifest_dir);
    let schema_le = schema_hash.to_le_bytes();
    let build_id = build_support::fnv1a_64(&[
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
