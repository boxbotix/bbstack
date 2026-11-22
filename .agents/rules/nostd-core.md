---
trigger: glob
globs: "crates/bbcore/**,crates/bbwire/**,crates/bbcrsf/**"
---

# Hard Real-Time #![no_std] Constraints

1. Strictly `#![no_std]` and `#![forbid(unsafe_code)]`. Never import `std` or `alloc`.
2. Zero dynamic allocation: all matrices (`nalgebra::SMatrix`), ring buffers, and DSP filters must use compile-time static sizes.
3. Never hand-edit files inside `crates/bbcore/src/ekf/generated/`. Modify `tools/ekf_codegen/generate_ekf_rust.py` and run the `ekf-codegen` skill instead.
4. `BodyRateSetpoint` is the strict seam: PX4-derived math above body rates, QUICKSILVER-derived DSP/PID math below body rates.
