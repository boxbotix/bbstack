// SPDX-License-Identifier: Apache-2.0 OR MIT

fn main() {
    println!("cargo:rerun-if-env-changed=CARGO_ENCODED_RUSTFLAGS");

    let encoded = std::env::var("CARGO_ENCODED_RUSTFLAGS").unwrap_or_default();
    let has_link_x = encoded.split('\x1f').any(|flag| flag.contains("-Tlink.x"));
    let has_defmt_x = encoded.split('\x1f').any(|flag| flag.contains("-Tdefmt.x"));

    println!("cargo:rustc-link-arg-bins=--nmagic");
    if !has_link_x {
        println!("cargo:rustc-link-arg-bins=-Tlink.x");
    }
    if !has_defmt_x {
        println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    }
}
