---
name: ekf-codegen
description: Regenerate zero-allocation #![no_std] Rust EKF2 Jacobian kernels from SymForce symbolic Python definitions.
---

# SymForce EKF2 Codegen Skill

1. Create or activate `tools/ekf_codegen/.venv` (`uv venv --python 3.11 tools/ekf_codegen/.venv && uv pip install --python tools/ekf_codegen/.venv/bin/python symforce`).
2. Run `tools/ekf_codegen/.venv/bin/python tools/ekf_codegen/generate_ekf_rust.py --out-dir crates/bbcore/src/ekf/generated`.
3. Run `cargo test -p bbcore` and `cargo check -p bbcore --target thumbv7em-none-eabihf` to verify `no_std` float intrinsics and golden-vector parity.
