## 1. Governance & Owner Approval

- [x] 1.1 Proposal approved by owner (`sha256:d742b224e482`) — Premise: `.agents/protocol.md:19` requires owner `Approved-by: <name> (<YYYY-MM-DD>) sha256:<12 hex>` on `openspec/changes/bbcrsf-m1-3a/proposal.md` and removal of this hold in the same edit before implementation commits. Acceptance: `ateam state spec-check` passes with no active hold.

## 2. `bbcrsf` Zero-Allocation 420k Parser & Telemetry Encoders

- [x] 2.1 Add `crc.workspace = true` to `crates/bbcrsf/Cargo.toml:1-7` and implement `CrsfParser`, `RC_CHANNELS_PACKED` (`0x16`, 16x 11-bit ticks + `ticks_to_bipolar` / `ticks_to_unipolar`), and `LINK_STATISTICS` (`0x14`) in `crates/bbcrsf/src/` — Premise: `Cargo.toml:28` already locks `crc` (`3.4`, `no_std`) with `CRC_8_DVB_S2` (`0xD5`) and `crates/bbcrsf/src/lib.rs:1-5` is a stub. Acceptance: `cargo check -p bbcrsf --target thumbv7em-none-eabihf` passes under `#![no_std]` and `#![forbid(unsafe_code)]`.
- [x] 2.2 Implement caller-slice CRSF return telemetry encoders (`BATTERY_SENSOR` `0x08`, `GPS` `0x02`, `FLIGHT_MODE` `0x21`) in `crates/bbcrsf/src/telemetry.rs` — Premise: `docs/ARCHITECTURE.md:28` and Issue #8 require battery, GPS, and flight-mode return packets without heap allocation. Acceptance: `cargo check -p bbcrsf --target thumbv7em-none-eabihf` passes.

## 3. `bbcore` Stateful 1 kHz `CommandMux`

- [x] 3.1 Implement stateful `CommandMux` in `crates/bbcore/src/mux.rs` (re-exported from `crates/bbcore/src/lib.rs:1-60` alongside existing `arbitrate_authority`) with pre-arm disarmed + idle-throttle (`<= 0.05`) latch, `150_000 us` CRSF override timeout, decoupled `200_000 us` companion heartbeat timeout vs `300_000 us` `TeleopVelocity` zero-velocity deadman, and transition counters — Premise: `crates/bbcore/src/lib.rs:40-53` currently masks the `300_000 us` teleop deadman behind `age_us <= 200_000`. Acceptance: `cargo check -p bbcore --target thumbv7em-none-eabihf` passes.

## 4. Independent-Oracle Golden Vectors & Mutation Verification

- [x] 4.1 Add `// spec:`-cited golden-vector tests in `crates/bbcrsf` (`172/992/1811` 11-bit bitpacking, false-sync sliding resync, bad CRC-8 rejection, `BATTERY_SENSOR`/`GPS`/`FLIGHT_MODE` wire byte literals) and `crates/bbcore` (priority matrix, pre-arm latch, and `149_999/150_000/150_001`, `199_999/200_000/200_001`, `299_999/300_000/300_001 us` boundaries) — Premise: `.agents/protocol.md:27-32` requires independent-oracle tests with `// spec:` citations. Acceptance: `cargo test --workspace` passes (`<= 1e-5` float parity).
- [x] 4.2 Run non-destructive mutation checks (`cp` + `shasum -a 256` or `cargo mutants`), archive `openspec/changes/bbcrsf-m1-3a` into `openspec/specs/crsf-mux/spec.md`, and pass `task verify` — Premise: `.agents/protocol.md:22-28`. Acceptance: Mutants on CRC-8, sliding resync, pre-arm latch, and `150/200/300 ms` boundaries are killed (`detection`) and `task verify` exits `0`.
