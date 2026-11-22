## 1. Governance & Gate Setup

- [x] 1.1 Proposal approved by owner (`sha256:b06f6b4a716c`) — Premise: `.agents/protocol.md:19` requires owner `Approved-by:` digest on `openspec/changes/bbwire-m1-2a/proposal.md` before implementation commits. Acceptance: `ateam state spec-check` passes with no active hold.
- [x] 1.2 Enable `fmt:check` in `Taskfile.yml:61-71` — Premise: `Taskfile.yml:64` left `fmt:check` commented out until `main` formatting drift was fixed (`8b2b50f`). Acceptance: `task verify` executes `fmt:check` and exits `0`.

## 2. `bbwire` Envelope, `postcard`+CRC32+COBS Codec & Stream Resync

- [x] 2.1 Add `WireEnvelope`, `WireFrame`, `McuTelemetry`, and `LinkStatus` schemas in `crates/bbwire/src/lib.rs:1-47` while preserving existing root exports (`VehicleDomain`, `CompanionCommand`, `CompanionMode`, `ControlAuthority`) — Premise: `crates/bbcore/src/lib.rs:6` imports root `bbwire` types directly. Acceptance: `cargo check -p bbcore -p bbwire --target thumbv7em-none-eabihf` passes.
- [x] 2.2 Add `crc` (`default-features = false`) to `Cargo.toml:22-28` and `crates/bbwire/Cargo.toml:9-13` and implement `encode_frame` / `decode_frame` + streaming `FrameDecoder<const MAX_RAW: usize>` (`postcard` `CRC_32_ISCSI` + `cobs` `0x00` framing, sticky overflow recovery, version check) — Premise: `Cargo.toml:26-27` already locks `postcard` (`use-crc`) and `cobs` (`0.3`). Acceptance: `#![no_std]` + `#![forbid(unsafe_code)]` check passes on `thumbv7em-none-eabihf` with zero heap usage.

## 3. Four-Timestamp Ping-Pong `ClockSync`

- [x] 3.1 Implement `ClockSync` (`observe`, `companion_to_mcu_us`, `offset_us`, `last_rtt_us`) in `crates/bbwire` using signed `i128`/`i64` microsecond math, `max_rtt_us` outlier rejection, negative-RTT rejection, and post-lock `max_slew_us` clamping — Premise: `crates/bbcore/src/lib.rs:8-10,39-41` enforces `200_000 us` / `300_000 us` `u64` deadlines that cannot tolerate `f32` precision loss after `2^24 us`. Acceptance: `cargo check -p bbwire --target thumbv7em-none-eabihf` passes.

## 4. Independent-Oracle Tests & Mutation Verification

- [x] 4.1 Add `// spec:`-cited unit, golden-vector, byte-chunk resync, bit-flip CRC32 rejection, overflow recovery, and multi-hour asymmetric-jitter `ClockSync` tests in `crates/bbwire` — Premise: `.agents/protocol.md:27-32` requires independent-oracle tests and `// spec:` comments above `#[test]`. Acceptance: `cargo test -p bbwire` passes (`<= 50 us` `ClockSync` offset error under asymmetric jitter; zero panics across corruption corpus).
- [x] 4.2 Run non-destructive mutation verification (`cp` + `shasum -a 256` or `cargo mutants -p bbwire`), archive `openspec/changes/bbwire-m1-2a`, and pass full `task verify` — Premise: `.agents/protocol.md:22-28`. Acceptance: Mutants in CRC/version/overflow/RTT/slew guards are killed (`detection`), tree SHA-256 matches pre-mutation state, and `task verify` exits `0`.
